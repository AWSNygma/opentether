# OpenTether

An open-source, mostly 3D-printed, tether-driven CNC router you can put on a
shelf. A single pod carries a 65 mm trim router (or a pen or a laser), sits on
a sheet of plywood and moves itself with lines to four corner posts. It is
the GORDIX form factor built the MPCNC way: printed parts, 608 bearings,
NEMA17s, Klipper, and every file open.

![pod](docs/images/cad_pod_pro.png)

| | Lite | Pro (recommended) |
|---|---|---|
| lines | 4 | 8 (two decks) |
| work area, full 2440 x 1220 sheet, with cutting load (ball feet) | 89 % | 97 % |
| stiffness, median (simulated) | 17 N/mm | 33 N/mm |
| square / circle size error, median / p95 (Monte Carlo with realistic errors) | 0.24 / 0.93 mm | 0.14 / 0.38 mm |
| runs with a slack line during the cut (of 576 simulated) | 76 | 6 |
| parts cost incl. Makita RT0701C ([shopping list](docs/shopping-list.md)) | about $1,250 | about $1,480 |

Status: **v0.2, design and simulation only. Nothing has been built yet.**
v0.2 follows an independent review ([review](docs/review/review-v0.1.md),
[response](docs/review/response-v0.2.md)) and a robustness campaign
([simulation.md](docs/simulation.md)). Start with the phase-1 bench
prototype in the [shopping list](docs/shopping-list.md); one open
mechanical issue (drum stroke packaging) is to be settled there
([design.md](docs/design.md) 2.1 and 5).

![setup](docs/images/scene_pro_wide.png)

## Repository map

| path | content |
|---|---|
| [docs/research.md](docs/research.md) | GORDIX, Maslow 4, Cubiio X, MPCNC, Hangprinter: how they work, with sources |
| [docs/design.md](docs/design.md) | architecture, decisions, all simulation results, validation plan |
| [docs/kinematics.md](docs/kinematics.md) | the math contract (line geometry, flex compensation, drum model, calibration model) |
| [docs/mechanical-spec.md](docs/mechanical-spec.md) | mechanical specification the CAD implements |
| [docs/operation.md](docs/operation.md) | build, install, setup on a sheet, bench tests |
| [docs/assembly.md](docs/assembly.md) | assembly order, line winding, table size |
| [docs/wiring.md](docs/wiring.md) | mains, E-stop, contactor, 24 V, boards, sensors, commissioning checklist |
| [docs/simulation.md](docs/simulation.md) | plant model, modal analysis, Monte Carlo, faults, feeds and depths |
| [docs/shopping-list.md](docs/shopping-list.md) | what to buy, phase 1 (bench) and phase 2, with sources |
| [docs/shopping-list-amazon.md](docs/shopping-list-amazon.md) | the same as an Amazon US cart (ASINs), plus what to buy elsewhere |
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
.venv/bin/python -m pytest -q                      # ~200 tests (~3-10 min)
.venv/bin/python sim/run_studies.py                # results/summary.json + plots (~2 min)
.venv/bin/python cad/build.py --variant pro        # STL/STEP/renders (~6 min)
.venv/bin/opentether check examples/calibration_square.nc --machine pro --origin 1500 900
.venv/bin/opentether simulate examples/calibration_square.nc --machine pro --origin 1500 900 --post
```

## Licences

Software and firmware: GPL-3.0-or-later. Hardware design files and BOM:
CERN-OHL-S-2.0. Documentation and images: CC BY-SA 4.0. See `LICENSE.md` and `LICENSES/`.
