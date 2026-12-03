"""3D frame / truss stiffness model for the v0.2 corner post (review P-1).

Self-contained (numpy only). Each member is a 2-node 3D beam element with
axial, bending (two planes) and St-Venant torsion. Joints are modelled as
rigid (welded / bolted gusset) unless listed as pinned, and a lumped joint
compliance is added in series at the line node so the reported stiffness is
not the bare-frame (optimistic) value.

Run directly to print the v0.2 post stiffness table:

    .venv/bin/python cad/opentether_cad/post_fea.py
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------- sections
# E, G in N/mm^2 (MPa); A in mm^2; I, J in mm^4.
STEEL_E = 200e3
STEEL_G = 77e3
ALU_E = 69e3
ALU_G = 26e3


def tube_section(od, wall):
    """Round tube."""
    di = od - 2 * wall
    A = math.pi / 4 * (od**2 - di**2)
    I = math.pi / 64 * (od**4 - di**4)
    J = 2 * I
    return dict(A=A, Iy=I, Iz=I, J=J)


def ext2020_section():
    """20x20 T-slot aluminium extrusion (typical: A~160 mm^2, I~7000 mm^4,
    torsion constant far below the polar second moment because of the open
    slots; use a measured-ish J ~ 2500 mm^4)."""
    return dict(A=160.0, Iy=7000.0, Iz=7000.0, J=2500.0)


@dataclass
class Member:
    n0: int
    n1: int
    E: float
    G: float
    A: float
    Iy: float
    Iz: float
    J: float
    pinned: bool = False     # pin both ends (truss bar: axial only)


@dataclass
class Frame:
    nodes: np.ndarray                      # (n,3)
    members: list = field(default_factory=list)
    fixed: list = field(default_factory=list)   # node indices fully fixed (6 dof)

    # ---- element stiffness (local 12x12), classic 3D beam
    def _k_local(self, m: Member, L):
        E, G, A, Iy, Iz, J = m.E, m.G, m.A, m.Iy, m.Iz, m.J
        k = np.zeros((12, 12))
        if m.pinned:
            ax = E * A / L
            k[0, 0] = k[6, 6] = ax
            k[0, 6] = k[6, 0] = -ax
            return k
        ax = E * A / L
        k[0, 0] = k[6, 6] = ax
        k[0, 6] = k[6, 0] = -ax
        gj = G * J / L
        k[3, 3] = k[9, 9] = gj
        k[3, 9] = k[9, 3] = -gj
        # bending about local z (deflection in local y): dofs 1(v0),5(thz0),7(v1),11(thz1)
        ez = E * Iz
        a = 12 * ez / L**3
        b = 6 * ez / L**2
        c = 4 * ez / L
        d = 2 * ez / L
        idx = [1, 5, 7, 11]
        kb = np.array([[a, b, -a, b], [b, c, -b, d], [-a, -b, a, -b], [b, d, -b, c]])
        for i, ii in enumerate(idx):
            for j, jj in enumerate(idx):
                k[ii, jj] += kb[i, j]
        # bending about local y (deflection in local z): dofs 2(w0),4(thy0),8(w1),10(thy1)
        ey = E * Iy
        a = 12 * ey / L**3
        b = 6 * ey / L**2
        c = 4 * ey / L
        d = 2 * ey / L
        idx = [2, 4, 8, 10]
        # sign convention for w-theta coupling flips relative to the z-bending block
        kb = np.array([[a, -b, -a, -b], [-b, c, b, d], [-a, b, a, b], [-b, d, b, c]])
        for i, ii in enumerate(idx):
            for j, jj in enumerate(idx):
                k[ii, jj] += kb[i, j]
        return k

    def _transform(self, p0, p1):
        d = p1 - p0
        L = np.linalg.norm(d)
        x = d / L
        ref = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([0, 1.0, 0])
        y = np.cross(ref, x)
        y /= np.linalg.norm(y)
        z = np.cross(x, y)
        R = np.vstack([x, y, z])
        T = np.zeros((12, 12))
        for b in range(4):
            T[3 * b:3 * b + 3, 3 * b:3 * b + 3] = R
        return L, T

    pinned_supports: list = field(default_factory=list)   # nodes restrained in translation only

    def solve(self, load_node, load_vec):
        n = len(self.nodes)
        K = np.zeros((6 * n, 6 * n))
        for m in self.members:
            p0, p1 = self.nodes[m.n0], self.nodes[m.n1]
            L, T = self._transform(p0, p1)
            kl = self._k_local(m, L)
            kg = T.T @ kl @ T
            dofs = list(range(6 * m.n0, 6 * m.n0 + 6)) + list(range(6 * m.n1, 6 * m.n1 + 6))
            for i, gi in enumerate(dofs):
                for j, gj in enumerate(dofs):
                    K[gi, gj] += kg[i, j]
        free = np.ones(6 * n, bool)
        for fnode in self.fixed:
            free[6 * fnode:6 * fnode + 6] = False
        for fnode in self.pinned_supports:
            free[6 * fnode:6 * fnode + 3] = False       # lock translation, leave rotation free
        # tie rotational dofs of any node that has no bending member to ground
        diagK = np.diag(K)
        for gi in range(6 * n):
            if free[gi] and diagK[gi] < 1e-9:
                free[gi] = False
        F = np.zeros(6 * n)
        F[6 * load_node:6 * load_node + 3] = load_vec
        Kff = K[np.ix_(free, free)]
        Ff = F[free]
        u = np.zeros(6 * n)
        u[free] = np.linalg.solve(Kff, Ff)
        return u[6 * load_node:6 * load_node + 3]


# ---------------------------------------------------------------- v0.2 post
# Braced tripod: a vertical mast (25 mm steel tube) carries the line collars;
# three 2020 struts splay down to feet on the table at radius R, giving
# direction-independent lateral stiffness. Loads come in horizontally at the
# two line heights. A lumped joint compliance accounts for bolt/bracket play.
JOINT_COMPLIANCE_MM_PER_N = 1.0 / 2000.0    # lumped bolt/bracket/table-clamp give


def build_post(line_lo=78.0, line_hi=158.0, mast_top=175.0, foot_r=170.0,
               mast_od=25.0, mast_wall=2.0, strut=ext2020_section()):
    """Nodes: 0 base (z0), 1 line_lo, 2 line_hi, 3 mast top, 4..6 feet."""
    nodes = [
        [0, 0, 0.0],          # 0 mast base (on the bracket)
        [0, 0, line_lo],      # 1 lower line collar
        [0, 0, line_hi],      # 2 upper line collar
        [0, 0, mast_top],     # 3 mast top (strut apex)
    ]
    feet = []
    for k in range(3):
        a = math.radians(90 + 120 * k)
        feet.append([foot_r * math.cos(a), foot_r * math.sin(a), 0.0])
    nodes += feet
    nodes = np.array(nodes, float)
    mast = tube_section(mast_od, mast_wall)
    mem = []
    # mast segments (steel tube, rigid joints)
    for (i, j) in ((0, 1), (1, 2), (2, 3)):
        mem.append(Member(i, j, STEEL_E, STEEL_G, **mast))
    # three struts from the upper line node (2) to the feet, pinned truss bars
    for fi in (4, 5, 6):
        mem.append(Member(2, fi, ALU_E, ALU_G, pinned=True, **strut))
    # three struts from the lower line node (1) to the feet triangulate the
    # lower half, so the lower line load is also taken in strut tension
    for fi in (4, 5, 6):
        mem.append(Member(1, fi, ALU_E, ALU_G, pinned=True, **strut))
    fr = Frame(nodes=nodes, members=mem, fixed=[0, 4, 5, 6], pinned_supports=[])
    return fr


def post_parts(line_lo=78.0, line_hi=158.0, mast_top=175.0, foot_r=170.0,
               mast_od=25.0, mast_wall=2.0):
    """Mass (kg) and cut list for one post."""
    nodes = build_post(line_lo, line_hi, mast_top, foot_r, mast_od, mast_wall).nodes
    steel_rho = 7.85e-6     # kg/mm^3
    A_mast = math.pi / 4 * (mast_od**2 - (mast_od - 2 * mast_wall)**2)
    mast_len = mast_top
    mast_mass = A_mast * mast_len * steel_rho
    strut_lens = []
    for src in (1, 2):
        for fi in (4, 5, 6):
            strut_lens.append(float(np.linalg.norm(nodes[src] - nodes[fi])))
    ext_total = sum(strut_lens)
    ext_mass = ext_total / 1000.0 * 0.5     # 2020 ~0.5 kg/m
    printed = 0.25                           # 3 collars + apex/foot gussets + base bracket (est.)
    brackets = 6 * 0.03 + 3 * 0.05           # corner gussets + feet pads (metal)
    total = mast_mass + ext_mass + printed + brackets
    return dict(mast_mm=round(mast_len, 0), mast_kg=round(mast_mass, 3),
                strut_count=len(strut_lens), strut_len_each_mm=[round(x) for x in strut_lens],
                extrusion_total_mm=round(ext_total), extrusion_kg=round(ext_mass, 3),
                printed_kg=printed, metalwork_kg=round(brackets, 3), post_total_kg=round(total, 3))


def stiffness(fr, node, direction, F=160.0):
    """N/mm at `node` in a horizontal `direction` (unit), including the lumped
    joint compliance in series."""
    d = np.array(direction, float)
    d = d / np.linalg.norm(d)
    u = fr.solve(node, d * F)
    frame_disp = float(u @ d)                 # along the load
    k_frame = F / frame_disp
    k = 1.0 / (1.0 / k_frame + JOINT_COMPLIANCE_MM_PER_N)
    return k


DIRS = {"x": (1, 0, 0), "y": (0, 1, 0), "45deg": (1, 1, 0)}


def report(**kw):
    fr = build_post(**kw)
    out = {}
    for lname, node in (("lo", 1), ("hi", 2)):
        out[lname] = {d: round(stiffness(fr, node, v), 1) for d, v in DIRS.items()}
    return out


def bare_frame_stiffness(fr, node, direction, F=160.0):
    d = np.array(direction, float)
    d = d / np.linalg.norm(d)
    u = fr.solve(node, d * F)
    return F / float(u @ d)


if __name__ == "__main__":
    import json
    r = report()
    print(json.dumps(r, indent=2))
    print("\nN/mm, lumped joint compliance 1/%.0f mm/N included" % (1 / JOINT_COMPLIANCE_MM_PER_N))
    fr = build_post()
    bare = min(bare_frame_stiffness(fr, n, v) for n in (1, 2) for v in DIRS.values())
    print("bare-frame worst (no joint allowance): %.0f N/mm" % bare)
    worst = min(min(v.values()) for v in r.values())
    print("as-reported worst direction/height: %.0f N/mm  (target >= 500)" % worst)
    print("\nparts (one post):")
    print(json.dumps(post_parts(), indent=2))
