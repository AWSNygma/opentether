# OpenTether

An open-source, mostly 3D-printed, tether-driven CNC router you can put on a
shelf. A single pod carries a 65 mm trim router (or a pen or a laser), sits on
a sheet of plywood and moves itself with lines to four corner posts. It is
the GORDIX form factor built the MPCNC way: printed parts, 608 bearings,
NEMA17s, Klipper, and every file open.

![pod](docs/images/cad_pod_pro.png)

| | Lite | Pro |
|---|---|---|
| lines | 4 | 8 (two decks) |
| work area | 97 % of a 2440 x 1220 sheet (posts 250 mm out) | same |
| stiffness, median / worst (simulated) | 20 / 6 N/mm | 40 / 12 N/mm |
| leveling over edges / cut-outs | no | table reaction can shift 56-116 mm |
| contour error, simulated, centre, skids + feed-forward | 0.13 mm p95 | 0.08 mm p95 |
| calibrated shape error, simulated | 0.20 mm p95 | 0.27 mm p95 |
| parts cost without router | about $530 | about $730 |

Status: **v0.1, design and simulation only. Nothing has been built yet.** The
numbers above are simulation results with stated assumptions, see
[docs/design.md](docs/design.md) section 4 for the hardware validation plan.

## Repository map

| path | content |
|---|---|
| [docs/research.md](docs/research.md) | GORDIX, Maslow 4, Cubiio X, MPCNC, Hangprinter: how they work, with sources |
| [docs/design.md](docs/design.md) | architecture, decisions, all simulation results, validation plan |
| [docs/kinematics.md](docs/kinematics.md) | the math contract (line geometry, flex compensation, drum model, calibration model) |
| [docs/mechanical-spec.md](docs/mechanical-spec.md) | mechanical specification the CAD implements |
| [docs/operation.md](docs/operation.md) | build, install, setup on a sheet, bench tests |
| [docs/toolchain.md](docs/toolchain.md) | CAM -> post-processor -> check -> simulate -> cut |
| `config/machines/` | machine definitions (TOML, the single source of geometry) and exported machine JSON for the firmware |
| `src/opentether/` | Python core: kinematics, statics, calibration, workspace, yaw map, dynamics, G-code, post-processor, CLI |
| `cad/` | parametric CadQuery model of every part, checks (bed fit, line clearance, Z travel), renders; `cad/parts.md` |
| `firmware/klipper/` | Klipper kinematics (C + Python), `[opentether]` procedures and watchdog, board configs, macros |
| `bom/` | bill of materials (CSV + markdown, generated) |
| `sim/run_studies.py` | regenerates every number in design.md into `results/` |
| `examples/` | sample jobs and their check/post/simulate reports |

## Quick start (desktop)

```sh
uv venv .venv && uv pip install --python .venv/bin/python -e ".[dev,cad]"
.venv/bin/python -m pytest -q                      # 132 tests (~2 min)
.venv/bin/python sim/run_studies.py                # results/summary.json + plots (~2 min)
.venv/bin/python cad/build.py --variant pro        # STL/STEP/renders (~6 min)
.venv/bin/opentether check examples/calibration_square.nc --machine pro --origin 1000 600
.venv/bin/opentether simulate examples/calibration_square.nc --machine pro --origin 1000 600 --post
```

## Licences

Software and firmware: GPL-3.0-or-later. Hardware design files and BOM:
CERN-OHL-S-2.0. Documentation and images: CC BY-SA 4.0. See `LICENSE.md`.
