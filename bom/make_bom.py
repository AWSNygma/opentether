"""Generate bom/bom_pro.csv, bom/bom_lite.csv and bom/BOM.md.

Prices are rough single-unit street prices in USD (late 2026, AliExpress /
Amazon class sellers). Treat them as budget estimates and check current
listings before ordering.
"""
import csv
from pathlib import Path

HERE = Path(__file__).parent

# (group, item, spec / notes, qty_pro, qty_lite, unit_usd)
ITEMS = [
    # ------------------------------------------------------------ motion
    ("Motion", "Stepper motor NEMA17", "17HS19-2004S1 class: 59 N*cm, 2.0 A, 48 mm, 5 mm D shaft. 8/4 line drums + 1 Z", 9, 5, 11.0),
    ("Motion", "GT2 16T pulley for 9 mm belt, 5 mm bore, 2 set screws (steel/aluminium, double flanged)", "motor pulley of each line drum; with the printed GT2 96T = 6:1", 8, 4, 2.0),
    ("Motion", "GT2 closed-loop belt 9 mm, 214 mm (107T), glass-fibre reinforced", "one per line drum, centre distance 43.6 mm; tensioned on the slotted motor mount", 8, 4, 2.0),
    ("Motion", "Printed GT2 96T pulley, 9 mm belt (PETG/PA)", "on the REX shaft; printed from cad/parts.md (winch_pulley96)", 8, 4, 0.0),
    ("Motion", "608-2RS bearing", "22x8x7; 2 per drum shaft + Z screw + spares", 18, 10, 0.5),
    ("Motion", "625-2RS bearing", "16x5x5; sensor rollers, fairlead inner roller, exit pulley pins", 52, 26, 0.4),
    ("Motion", "MR63-ZZ bearing", "6x3x2.5; corner-side fairlead roller pair", 16, 8, 0.4),
    ("Motion", "8 mm REX hex shaft (7 mm A/F), ~150 mm", "self-traversing drum drive shaft, one per line (goBILDA 2106-series or equiv.)", 8, 4, 4.0),
    ("Motion", "Follower tooth, PTFE or printed", "advances the self-traversing drum; replaceable wear part", 8, 4, 1.0),
    ("Motion", "8 mm hardened rod, 200 mm", "Z rods (2)", 2, 2, 5.0),
    ("Motion", "LM8UU linear bearing", "Z carriage", 4, 4, 1.0),
    ("Motion", "T8 lead screw, lead 8, 200 mm + anti-backlash nut", "Z axis", 1, 1, 9.0),
    ("Motion", "Flexible coupler 5 x 8 mm", "Z motor to T8", 1, 1, 2.0),
    ("Motion", "M5 x 70 shoulder bolt", "fixed sensor rollers (2 per line)", 16, 8, 0.5),
    ("Motion", "M5 x 65 bolt + nyloc", "centre sensor roller (1 per line)", 8, 4, 0.4),
    ("Motion", "M5 x 30 pin / 5 mm steel pin 23 mm", "fairlead + exit-pulley axles", 16, 8, 0.4),
    ("Motion", "UHMWPE braid 1.5 mm, 12-strand (Dyneema SK78/SK99)", "8 x 3.4 m line + spare; 50 m spool, high-visibility colour", 1, 1, 18.0),
    ("Sensing", "Bar load cell 5 kg (80 x 12.7 x 12.7, M4/M5)", "one per line, three-roller tension sensor", 8, 4, 2.5),
    ("Sensing", "HX711 board (wire RATE high for 80 SPS)", "one per load cell", 8, 4, 1.2),
    ("Sensing", "Microswitch endstop", "Z top", 1, 1, 1.0),
    ("Sensing", "Touch plate (aluminium 50x50x6 + clip lead)", "Z touch-off via probe input", 1, 1, 8.0),
    ("Sensing", "Cross-line laser module 5 mW, 12 mm, 5 V", "jog to the stock origin", 1, 1, 4.0),
    # ------------------------------------------------------- electronics
    ("Electronics", "BTT Manta M8P v2.0 (STM32H723)", "Pro: 8 line drivers, CB1/CM4 socket", 1, 0, 75.0),
    ("Electronics", "BTT Manta M5P", "Lite: 4 lines + Z, CB1/CM4 socket", 0, 1, 40.0),
    ("Electronics", "TMC2209 stepper driver", "Manta stepsticks (often bundled)", 8, 5, 5.0),
    ("Electronics", "BTT CB1 (or Raspberry Pi CM4)", "runs Klipper + Moonraker + Mainsail on the board", 1, 1, 38.0),
    ("Electronics", "BTT EBB42 v1.2 CAN", "Pro: Z stepper, end stop, probe, router SSR, cross laser, ADXL345", 1, 0, 26.0),
    ("Electronics", "Raspberry Pi Pico (RP2040)", "load-cell MCU over USB", 1, 1, 4.0),
    ("Electronics", "24 V 150 W PSU (Mean Well LRS-150-24 or equivalent)", "motors + logic", 1, 1, 25.0),
    ("Electronics", "No-volt-release (NVR) switch / contactor box for the router", "external box: mains loss or E-stop needs a deliberate restart (review S-1)", 1, 1, 30.0),
    ("Electronics", "SSR or contactor for the router (motor inrush rated)", "Klipper-switched element behind the NVR (e.g. Omron G3NA-210B + heatsink)", 1, 1, 25.0),
    ("Electronics", "E-stop, latching mushroom 22 mm, 2 NC contacts", "one contact drops the NVR/contactor, one to a Klipper MCU input (M112)", 1, 1, 9.0),
    ("Electronics", "Fan 4010 24 V", "electronics bays", 2, 2, 2.5),
    ("Electronics", "GX12 aviation connector", "24 V / CAN / load-cell harness on the panel", 3, 3, 1.5),
    ("Electronics", "Wiring kit", "stepper extensions, JST-XH, CAN cable (4-wire), USB-C, IEC inlet with fuse + switch, ferrules", 1, 1, 30.0),
    # ------------------------------------------------------ mechanical
    ("Mechanical", "Heat-set inserts M3 (100) + M4 (50) + M5 (25)", "", 1, 1, 11.0),
    ("Mechanical", "Screw assortment M3/M4/M5 (socket/button head, nuts, washers, set screws)", "", 1, 1, 15.0),
    ("Mechanical", "M4 threaded rod 250 mm", "vertical tie rods through base, decks and covers", 16, 8, 1.0),
    ("Mechanical", "Feet: 25 mm ball transfer unit, M8 stud + nut (default)", "low-friction feet (foot_type = ball)", 4, 4, 3.0),
    ("Mechanical", "Feet option: UHMW tape 40 mm skid pucks", "skid feet option", 1, 1, 8.0),
    ("Mechanical", "Magnets 10 x 3 mm", "dust shoe retention", 8, 8, 0.3),
    ("Mechanical", "Brush strip 15 mm, 0.5 m", "dust shoe", 1, 1, 6.0),
    ("Mechanical", "Dust hose 38 mm (1.5\") 2-3 m", "to shop vac", 1, 1, 15.0),
    # ------------------------------------------------------- corner posts (braced truss)
    ("Posts", "25 mm steel tube, 175 mm (mast)", "4 posts", 4, 4, 5.0),
    ("Posts", "2020 aluminium extrusion strut (apex ~244, mid ~232 mm; 6 per post)", "braced-truss struts; cut per cad/build/hardware_*.json", 24, 24, 2.5),
    ("Posts", "M5 T-nut (2020) + M5 bolt", "strut joints and feet (12 per post)", 48, 48, 0.2),
    ("Posts", "M4 thumbscrew", "collars (2 per line height per post)", 16, 8, 0.3),
    ("Posts", "M6 table/spoilboard clamp screw", "2 per post base bracket", 8, 8, 0.3),
    # ------------------------------------------------------ consumables
    ("Printed", "PETG / ASA + PA filament", "about 3.5 kg Pro, 3.0 kg Lite (cad/build/manifest_*.json, incl. post kit and tools); 96T pulleys in PETG or PA", 4, 3, 18.0),
    # --------------------------------------------------- tool & modules
    ("Tool", "Makita RT0701C compact router (65 mm body, 1.8 kg)", "base router; 65 mm clamp; not counted in totals (often already owned)", 1, 1, 0.0),
    ("Tool", "Laser module 10 W optical, 40x40 mount, PWM TTL (optional)", "not counted", 0, 0, 0.0),
]


def main():
    for var, col in [("pro", 3), ("lite", 4)]:
        rows = [r for r in ITEMS if r[col] > 0]
        with open(HERE / f"bom_{var}.csv", "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["group", "item", "spec", "qty", "unit_usd", "total_usd"])
            for r in rows:
                w.writerow([r[0], r[1], r[2], r[col], f"{r[5]:.2f}", f"{r[col] * r[5]:.2f}"])
    lines = ["# OpenTether bill of materials", "",
             "Generated by `bom/make_bom.py` (edit the table there). Prices are rough",
             "single-unit street prices in USD, late 2026; check current listings.",
             "The router is not included in the totals.", "",
             "| group | item | spec | Pro | Lite | unit $ |", "|---|---|---|---|---|---|"]
    for r in ITEMS:
        lines.append(f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} | {r[5]:.2f} |")
    tot = {}
    for var, col in [("Pro", 3), ("Lite", 4)]:
        tot[var] = sum(r[col] * r[5] for r in ITEMS)
        grp = {}
        for r in ITEMS:
            grp[r[0]] = grp.get(r[0], 0) + r[col] * r[5]
        lines += ["", f"**{var} total: about ${tot[var]:.0f}** (" +
                  ", ".join(f"{g} ${v:.0f}" for g, v in grp.items() if v) + ")"]
    lines += ["", "Printed parts: see `cad/parts.md` (quantities per variant, orientation, hardware per part).", ""]
    (HERE / "BOM.md").write_text("\n".join(lines))
    print(tot)


if __name__ == "__main__":
    main()
