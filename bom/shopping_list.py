"""Generate docs/shopping-list.md: what to buy, in two phases, with the
sources and prices found on 3 Dec 2026 (see the notes column; "unverified"
means a typical price that could not be read from the store).

    .venv/bin/python bom/shopping_list.py
"""
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / "docs" / "shopping-list.md"

# (phase, group, item, qty, unit_usd, source, url, note)
# phase 1 = bench prototype of one winch module (everything is reused in the
# full build); phase 2 = the rest of the Pro.
ITEMS = [
    # ------------------------------------------------------------ phase 1
    (1, "Controller", "BTT CB1 + Manta M8P V2.0 + 8x TMC2209 bundle", 1, 188.85, "biqu.equipment",
     "https://biqu.equipment/products/manta-m4p-m8p", "pick the 'CB1+Manta M8P V2.0+8PCS TMC2209' variant; Klipper host and all 8 line drivers in one; CAN on board (no U2C needed). Choose the CB1 eMMC option if offered."),
    (1, "Controller", "Raspberry Pi Pico (RP2040)", 2, 4.00, "Adafruit 4864 / Digi-Key SC0915",
     "https://www.adafruit.com/product/4864", "load-cell MCU; buy 2 (one spare). Avoid marked-up marketplace sellers."),
    (1, "Power", "Mean Well LRS-350-24 (24 V 350 W)", 1, 34.81, "TRC Electronics",
     "https://trcelectronics.com/products/mean-well-lrs-350-24", "the Pro's final PSU; buy from a Mean Well distributor (fakes are common). Set the 115/230 V switch before power-up."),
    (1, "Motion", "STEPPERONLINE 17HS19-2004S1 NEMA17, 5-pack", 1, 55.00, "Amazon (STEPPERONLINE store)",
     "https://www.amazon.com/gp/product/B00QEYADRQ", "one pack now (bench + spares), the second in phase 2: 9 needed (8 lines + Z). Cable ends are not JST-XH: re-crimp."),
    (1, "Sensing", "5 kg bar load cell 80x12.7x12.7 + HX711 combo", 2, 6.79, "Amazon B087RB5ZLJ",
     "https://www.amazon.com/KOOKYE-Load-Cell-HX711-Combo/dp/B087RB5ZLJ", "2 now (one spare), 7 more in phase 2. Lift HX711 pin 15 (RATE) to VCC for 80 SPS. Not the 76x13.5 mm NOYITO cells."),
    (1, "Line", "Notch Acculine 1.75 mm Dyneema throw line, 180 ft, hi-vis", 1, 39.99, "Home Depot / Amazon",
     "https://www.homedepot.com/p/Notch-180-ft-Acculine-1-75-mm-Throwline-NTL175-180/302579886", "560 lb break. 1.75 mm, coated: check the drum groove on the bench (the model assumes 1.5 mm; drum scale is calibrated). Alternative: Kanirope Dyneema PRO 1.5 mm 100 m (EU, black)."),
    (1, "Motion", "608-2RS bearings, 20-pack", 1, 6.99, "Amazon B0872ZT4JY",
     "https://www.amazon.com/TIMESETL-Bearings-Miniature-Skateboards-Scooters/dp/B0872ZT4JY", ""),
    (1, "Motion", "625-2RS bearings, 10-pack", 1, 8.00, "Amazon B07KTBCP4B",
     "https://www.amazon.com/625-2RS-Bearings-5x16x5mm-Miniature-Pre-Lubricated/dp/B07KTBCP4B", "price unverified; 2RS = rubber seals (not ZZ)."),
    (1, "Motion", "MR63ZZ bearings, 20-pack", 1, 13.29, "Amazon B075CMRGY6",
     "https://www.amazon.com/uxcell-3mmx6mmx2-5mm-Shielded-Miniature-Bearing/dp/B075CMRGY6", ""),
    (1, "Motion", "GT2 16T pulley, 5 mm bore, for 9 mm belt, 5-pack", 1, 10.00, "Amazon B01CN7KE6W (BEMONOC)",
     "https://www.amazon.com/BEMONOC-Timing-Pulley-Teeth-printer/dp/B01CN7KE6W", "price unverified. Check the flange gap is 9-10 mm; many '16T' pulleys only fit 6 mm belts."),
    (1, "Motion", "GT2 9 mm closed loop belt, 214 mm (107T), glass-fibre", 2, 2.50, "Amazon (PJinloog 200-214 mm)",
     "https://www.amazon.com/PJinloog-Timing-Closed-Loop-Synchronous-200-2GT-Precise/dp/B096Q2V4QB", "price unverified. Must be glass-fibre cord (54 N effective pull at 80 N line tension)."),
    (1, "Motion", "goBILDA 8 mm REX shaft, stainless, 624 mm (2106-4008-6240)", 1, 17.99, "goBILDA",
     "https://www.gobilda.com/8mm-rex-shaft-with-e-clip-stainless-steel-624mm-length/", "cut each into 4 drum shafts. 8 mm hex bar is NOT a substitute (corners too big for 608s)."),
    (1, "Printing", "PA6-CF (or PA12) filament, 0.5 kg, for the 96T pulleys and drums", 1, 39.99, "Polymaker Fiberon PA6-CF20",
     "https://shop.polymaker.com/products/fiberon-pa6-cf20", "needs a hardened nozzle and dry storage."),
    (1, "Printing", "PETG filament 1 kg, 3-pack", 1, 34.98, "Sunlu store",
     "https://store.sunlu.com/products/over-6kg-bundle-sale-petg-3d-printer-filament-1-75mm-1kg-roll", "structure; about 3.5 kg total for the Pro."),
    (1, "Mechanical", "Heat-set insert kit (M3/M4/M5)", 1, 11.99, "Amazon B0G3W8NHS2 (or CNC Kitchen set, ~$28)",
     "https://us.amazon.com/Threaded-Printing-Components-High-Tensile-Strength/dp/B0G3W8NHS2", "match hole sizes in the CAD."),
    (1, "Mechanical", "M3/M4/M5 stainless screw + nut assortment", 1, 15.99, "Amazon B073SW4S6C",
     "https://www.amazon.com/gp/product/B073SW4S6C", "shoulder bolts, set screws and M4 threaded rod bought separately (below)."),
    (1, "Mechanical", "M5 shoulder bolts, M4 threaded rod, set screws (per bom/BOM.md)", 1, 25.00, "McMaster / Bolt Depot",
     "https://www.mcmaster.com/", "price unverified."),
    (1, "Test gear", "Hanging (crane/luggage) scale 50 kg x 10 g", 1, 8.99, "Walmart / Amazon",
     "https://business.walmart.com/ip/6727216073", "price unverified; for load-cell calibration and the line EA test."),
    (1, "Test gear", "Dial indicator 1 in + magnetic base", 1, 36.98, "Harbor Freight 63521 + 63663",
     "https://www.harborfreight.com/1-in-travel-machinists-dial-indicator-63521.html", "line stretch, drum scale, post stiffness tests."),
    # ------------------------------------------------------------ phase 2
    (2, "Motion", "STEPPERONLINE 17HS19-2004S1 NEMA17, 5-pack (second pack)", 1, 55.00, "Amazon (STEPPERONLINE store)",
     "https://www.amazon.com/gp/product/B00QEYADRQ", ""),
    (2, "Sensing", "5 kg bar load cell + HX711 combo (remaining)", 7, 6.79, "Amazon B087RB5ZLJ",
     "https://www.amazon.com/KOOKYE-Load-Cell-HX711-Combo/dp/B087RB5ZLJ", "8 in use + 1 spare in total."),
    (2, "Motion", "625-2RS bearings, 10-pack (remaining)", 5, 8.00, "Amazon B07KTBCP4B",
     "https://www.amazon.com/625-2RS-Bearings-5x16x5mm-Miniature-Pre-Lubricated/dp/B07KTBCP4B", "about 52 needed in total; price unverified."),
    (2, "Motion", "GT2 16T 9 mm pulley 5-pack (second)", 1, 10.00, "Amazon B01CN7KE6W (BEMONOC)",
     "https://www.amazon.com/BEMONOC-Timing-Pulley-Teeth-printer/dp/B01CN7KE6W", "price unverified."),
    (2, "Motion", "GT2 9 mm 214 mm glass-fibre loop (remaining)", 8, 2.50, "Amazon (PJinloog)",
     "https://www.amazon.com/PJinloog-Timing-Closed-Loop-Synchronous-200-2GT-Precise/dp/B096Q2V4QB", "8 in use + spares; price unverified."),
    (2, "Motion", "goBILDA 8 mm REX shaft 624 mm (second bar)", 1, 17.99, "goBILDA",
     "https://www.gobilda.com/8mm-rex-shaft-with-e-clip-stainless-steel-624mm-length/", ""),
    (2, "Router", "Makita RT0701C compact router", 1, 109.00, "Amazon B00E7D3V4S / Home Depot ($139)",
     "https://www.amazon.com/Makita-RT0701C-1-1-Compact-Router/dp/B00E7D3V4S", "plain RT0701C (not the CX kits, not 'R' refurbished). 1/4\" collet."),
    (2, "Controller", "BTT EBB42 CAN V1.2", 1, 24.89, "biqu.equipment",
     "https://biqu.equipment/products/bigtreetech-ebb36-42-can-bus-u2c-v2-1-klipper-board", "Z stepper, end stop, probe, router SSR and laser outputs; standard variant (no MAX31865)."),
    (2, "Safety", "Schneider TeSys LC1D09BD contactor (24 V DC coil) + LADN11 aux block", 1, 105.00, "IMC Direct",
     "https://www.imc-direct.com/products/lc1d09bd", "$82.89 verified + aux block ~$20 unverified. Genuine part: it is the independent router cut-off. Clones reuse the part number."),
    (2, "Safety", "IDEC XW1E-BV402M-R E-stop, 2 NC, 22 mm", 1, 69.00, "IDEC store",
     "https://www.idec.com/en-us/switches-indicator-lights/switches-pushbuttons/emergency-stop-switches/xw-22mm-estop/xw1e-bv402m-r", "price from a snippet; positive-opening contacts. Budget option: uxcell 2 NC (~$10), not safety rated."),
    (2, "Safety", "22 mm START (green NO) and STOP (red NC) pushbuttons + small enclosure", 1, 30.00, "any electrical supplier",
     "https://www.automationdirect.com/", "price unverified; contactor self-hold circuit per docs/wiring.md."),
    (2, "Electronics", "Omron G3NA-225B-UTU DC5-24 SSR + heatsink", 1, 55.00, "Digi-Key",
     "https://www.digikey.com/en/products/detail/omron-automation-and-safety/G3NA-225B-UTU-DC5-24/1789954", "price unverified. Avoid 'Fotek' SSRs (mostly counterfeit)."),
    (2, "Electronics", "74AHCT125 quad buffer (DIP-14)", 1, 1.50, "Adafruit 1787",
     "https://adafruit.com/product/1787", "laser TTL level shift; only needed with the laser."),
    (2, "Electronics", "Pololu D24V10F5 5 V regulator", 1, 13.95, "Pololu",
     "https://www.pololu.com/product/2831", "cross laser supply (skip if the board's 5 V header is used). Not Mini360 (23 V max)."),
    (2, "Electronics", "4010 24 V axial fan, 2-pack", 1, 11.99, "Amazon B08R9L9YR2",
     "https://www.amazon.com/WINSINN-Ender-Upgrade-Bearing-CR-10S/dp/B08R9L9YR2", ""),
    (2, "Electronics", "Wiring kit: JST-XH crimps + tool, 22/18 AWG silicone wire, IEC inlet with fuse/switch, CAN cable, ferrules", 1, 45.00, "Amazon",
     "https://www.amazon.com/", "price unverified."),
    (2, "Sensing", "Cross-line laser 650 nm 12 mm, 4-pack", 1, 12.88, "Amazon B083SH5BXV",
     "https://www.amazon.com/module-industrial-adjustable-length-cross-4pack/dp/B083SH5BXV", "check 12 mm diameter."),
    (2, "Sensing", "Z microswitch + aluminium touch plate with clip", 1, 10.00, "Amazon",
     "https://www.amazon.com/", "price unverified."),
    (2, "Z axis", "T8 lead-8 screw 200 mm + anti-backlash nut + 5x8 coupler, 2x 8x200 mm rods, 4x LM8UU", 1, 27.00, "Amazon",
     "https://www.amazon.com/", "price unverified."),
    (2, "Feet", "CY-25D ball transfer units (M8 stud), stainless, 4-pack", 1, 10.80, "Amazon B095NZFC4Z",
     "https://www.amazon.com/JUN-STORE-CMM-Caster-CY-25D-Stainless-Transfer/dp/B095NZFC4Z", "CY-25D = stud. CY-25A is the flange type."),
    (2, "Posts", "25 mm (1\") OD 304 stainless tube, 305 mm, 2-pack", 2, 16.99, "Amazon B0BGPLGX66",
     "https://www.amazon.com/Tynulox-Stainless-Thickened-Weldable-Industrial/dp/B0BGPLGX66", "4 masts; measure the real OD against the printed clamp."),
    (2, "Posts", "2020 V-slot extrusion, 250 mm", 24, 0.77, "Bulkman3D",
     "https://bulkman3d.com/product/v-slot-2020/", "struts, cut to length; plus shipping (~$15, unverified)."),
    (2, "Posts", "2020 corner brackets + M5 T-nuts + screws set (20/40/40)", 2, 14.99, "Amazon B0B12G7LMH",
     "https://www.amazon.com/Aluminum-Profile-Connector-Bracket-M4x10mm/dp/B0B12G7LMH", "6 mm slot (20-series) nuts."),
    (2, "Printing", "ASA filament 1 kg", 1, 24.99, "Polymaker",
     "https://shop.polymaker.com/products/asa", "parts near the router / outdoors."),
    (2, "Dust", "Brush strip for the dust shoe", 1, 29.99, "Amazon B07J4MHWVD",
     "https://www.amazon.com/Flexible-Cleaner-Engraving-Machine-Spindle/dp/B07J4MHWVD", "trim to 15 mm."),
    (2, "Dust", "Shop-vac hose to suit your vacuum (1-1/4\" or 1-7/8\") + printed adapter", 1, 20.00, "Home Depot",
     "https://www.homedepot.com/", "price unverified; true 1.5\" hose is uncommon."),
    (2, "Tooling", "1/4\" shank 2-flute end mills (upcut + compression), V-bit", 1, 35.00, "Amazon / Amana / Whiteside",
     "https://www.amazon.com/", "price unverified."),
]

OPTIONAL = [
    ("Cheaper phase 1", "BTT SKR Pico (RP2040, 4x TMC2209) instead of the M8P bundle, if you already have a Raspberry Pi to run Klipper", 35.99,
     "https://us.amazon.com/BIGTREETECH-SKR-Pico-V1-0-Raspberry-Pi/dp/B09MVJ5XKH", "brings phase 1 to about $420; the SKR Pico is not used in the final machine."),
    ("Laser", "LaserTree 10 W optical diode module, 24 V, TTL PWM", 126.00, "https://lasertree.com/products/10w-optical-output-power-laser-cutter-module",
     "Class 4: enclosure/shield and OD5+ 445-450 nm goggles required."),
    ("Lite instead of Pro", "BTT CB1 + Manta M5P + 5x TMC2209 (replaces the M8P bundle and the EBB42)", 146.85,
     "https://biqu.equipment/products/manta-m4p-m8p", "Lite: 4 lines + Z; 5 motors, 4 load cells, LRS-150-24 ($20.39)."),
]


def main():
    lines = ["# What to buy", "",
             "Generated by `bom/shopping_list.py`. Prices: US, checked 3 Dec 2026 where a",
             "store could be read (\"unverified\" in the notes means a typical price).",
             "Quantities are for the **Pro** (8 lines). The design has only been",
             "simulated, so buy in two phases: phase 1 builds and bench-tests one",
             "winch module and uses parts that all carry over to the full machine.", "",
             "You also need: a 3D printer that fits 220 x 220 x 250 mm (a hardened",
             "nozzle for PA-CF), soldering iron, crimp tool, multimeter, hacksaw or",
             "miter saw with a non-ferrous blade (extrusion, REX shaft), a spoilboard",
             "and a table at least 3.3 x 2.1 m of floor or bench space for a full 4x8",
             "sheet with posts 400 mm out (smaller sheets need less).", ""]
    for ph, title, intro in [
        (1, "Phase 1: bench prototype (one winch module + the controller)",
         "Goal: measure line stiffness (EA) and creep, drum winding and the traverse"
         " stroke (open issue M-1), belt tooth-jump at 80 N, load-cell linearity and"
         " the zero seat. See docs/design.md section 4 and docs/operation.md section 5."),
        (2, "Phase 2: the rest of the Pro", "Order after phase 1 confirms the winch.")]:
        rows = [r for r in ITEMS if r[0] == ph]
        tot = sum(r[3] * r[4] for r in rows)
        lines += [f"## {title}", "", intro, "",
                  "| group | item | qty | unit $ | total $ | where | notes |", "|---|---|---|---|---|---|---|"]
        for _, g, item, q, u, src, url, note in rows:
            lines.append(f"| {g} | {item} | {q} | {u:.2f} | {q * u:.2f} | [{src}]({url}) | {note} |")
        lines += ["", f"**Phase {ph} total: about ${tot:.0f}**", ""]
    grand = sum(r[3] * r[4] for r in ITEMS)
    lines += [f"**Pro, everything above: about ${grand:.0f}** including the router"
              f" (${grand - 109:.0f} without it). bom/BOM.md is the per-part bill of"
              " materials; this list is how to buy it (packs, sources).", "",
              "## Optional / alternatives", "", "| item | price $ | link | notes |", "|---|---|---|---|"]
    for g, item, p, url, note in OPTIONAL:
        lines.append(f"| {g}: {item} | {p:.2f} | [link]({url}) | {note} |")
    lines += ["", "## Pitfalls seen while sourcing", "",
              "* 17HS19-2004S1 copies from other sellers reuse the part number: buy the STEPPERONLINE-branded listing.",
              "* Unbranded TMC2209 sticks sometimes carry remarked chips; the M8P bundle avoids this.",
              "* Most HX711 boards ship at 10 SPS; the firmware needs 80 SPS (RATE pin high).",
              "* 8 mm hex bar and 5/16\" hex are not REX: their corners do not pass a 608 bore.",
              "* CY-25A ball transfers are flange-mount; the foot socket needs the M8-stud CY-25D.",
              "* Mean Well PSUs and Fotek SSRs are widely counterfeited.",
              "* \"10 W\" laser modules are often sold by electrical input power (\"80 W\"); compare optical output.",
              ""]
    OUT.write_text("\n".join(lines))
    print(f"phase1 {sum(r[3]*r[4] for r in ITEMS if r[0]==1):.0f}  phase2 {sum(r[3]*r[4] for r in ITEMS if r[0]==2):.0f}  total {grand:.0f}")


if __name__ == "__main__":
    main()
