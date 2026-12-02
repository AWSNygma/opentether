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
    ("Motion", "Steel spur pinion M1 12T, 5 mm bore (optional upgrade)", "replaces the printed pinion; set screw", 8, 4, 2.0),
    ("Motion", "608-2RS bearing", "22x8x7; 2 per drum + spares", 18, 10, 0.5),
    ("Motion", "625-2RS bearing", "16x5x5; sensor rollers, fairlead inner roller, exit pulley pins", 72, 36, 0.4),
    ("Motion", "MR63-ZZ bearing", "6x3x2.5; corner-side fairlead roller pair", 16, 8, 0.4),
    ("Motion", "8 mm hardened rod", "drum axles 8 x 80 mm (cut) + Z rods 2 x 200 mm; buy 2 x 330 + 2 x 200", 4, 3, 5.0),
    ("Motion", "LM8UU linear bearing", "Z carriage", 4, 4, 1.0),
    ("Motion", "T8 lead screw, lead 8, 200 mm + anti-backlash nut", "Z axis", 1, 1, 9.0),
    ("Motion", "Flexible coupler 5 x 8 mm", "Z motor to T8", 1, 1, 2.0),
    ("Motion", "M5 x 30 shoulder bolt / pin", "roller and exit-pulley axles", 32, 16, 0.4),
    ("Motion", "UHMWPE braid 1.5 mm, 12-strand (Dyneema SK78/SK99)", "8 x 3.5 m line + spare; 50 m spool, high-visibility colour", 1, 1, 18.0),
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
    ("Electronics", "Router power relay, rated for motor inrush", "genuine SSR (e.g. Omron G3NA-210B) with heatsink, or a relay box with a 10 A+ AC-3 contact", 1, 1, 25.0),
    ("Electronics", "E-stop, latching mushroom, 2 NC contacts", "one contact breaks router mains directly, one to Klipper", 1, 1, 8.0),
    ("Electronics", "Fan 4010 24 V", "electronics bays", 2, 2, 2.5),
    ("Electronics", "Wiring kit", "stepper extensions, JST-XH, CAN cable (4-wire), USB, IEC inlet with fuse + switch, ferrules", 1, 1, 30.0),
    # ------------------------------------------------------ mechanical
    ("Mechanical", "Heat-set inserts M3 (100) + M4 (50)", "", 1, 1, 9.0),
    ("Mechanical", "Screw assortment M3/M4/M5 (socket head, button head, nuts, washers)", "", 1, 1, 15.0),
    ("Mechanical", "M4 threaded rod 250 mm", "vertical tie rods through base, decks and covers", 8, 8, 1.0),
    ("Mechanical", "Feet: UHMW tape 40 mm pucks (default)", "skid feet", 1, 1, 8.0),
    ("Mechanical", "Feet option: 25 mm ball transfer unit, M8 stud", "low friction (see design.md)", 4, 4, 3.0),
    ("Mechanical", "Magnets 10 x 3 mm", "dust shoe retention", 6, 6, 0.3),
    ("Mechanical", "Brush strip 15 mm, 0.5 m", "dust shoe", 1, 1, 6.0),
    ("Mechanical", "Dust hose 38 mm (1.5\") 2-3 m", "to shop vac", 1, 1, 15.0),
    # ------------------------------------------------------- corner posts
    ("Posts", "12 mm steel rod, 220 mm", "4 posts", 4, 4, 4.0),
    ("Posts", "2020 aluminium extrusion 400 mm (or 2 x 12 mm steel tube per arm)", "4 cantilever arms", 4, 4, 4.0),
    ("Posts", "M4 thumbscrews", "collars + clamps", 24, 16, 0.3),
    # ------------------------------------------------------ consumables
    ("Printed", "PETG / ASA filament", "about 3.4 kg Pro, 2.9 kg Lite (cad/build/manifest_*.json)", 4, 3, 18.0),
    # --------------------------------------------------- tool & modules
    ("Tool", "Trim router, 65 mm body (Makita RT0701C or clone)", "not counted in totals (often already owned)", 1, 1, 0.0),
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
