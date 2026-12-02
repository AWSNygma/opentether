# Research: GORDIX, Maslow 4, Cubiio X, MPCNC, Hangprinter

Collected while scoping OpenTether. Content from the sources below was
rephrased for compliance with licensing restrictions. Statements marked
**(inference)** are my reading of the evidence, not something a manufacturer
published.

## GORDIX (Muherz / Cubiio, Kickstarter 2026)

What it is
* A 26 x 26 x 18 cm, 4.3 kg pod that holds a user-supplied 65 mm trim router
  (Makita RT0701C class) and positions itself across up to a 4 x 8 ft sheet
  with eight fiberglass belts. Swappable 10 W laser and pen-plotter modules.
  ([GizmoCrowd review](https://www.gizmocrowd.com/post/gordix-portable-cnc-review),
  [Kickstarter](https://www.kickstarter.com/projects/cubiio/gordix-large-format-desktop-cnc-without-rails))
* Stated specs: working area 106 x 228 cm, XY up to 2000 mm/min, Z travel
  30 mm at up to 500 mm/min, accuracy +-0.5 mm "under proper conditions",
  resolution non-linear and worst near the corners, belt life 2000-5000 h,
  90 W at 100-240 VAC. ([GizmoCrowd](https://www.gizmocrowd.com/post/gordix-portable-cnc-review))
* Price: about $1,850-1,990 for backers, $3,050 announced MSRP; campaign closed
  near $1.9-2.1 M from about 1,000 backers; delivery planned for September 2026.
  ([GizmoCrowd](https://www.gizmocrowd.com/post/gordix-portable-cnc-review),
  [PledgeBox tracker](https://www.pledgebox.com/projects/gordix-large-format-desktop-cnc-without-rails),
  [Core77](https://www.core77.com/posts/144332/This-Gordix-Tool-Turns-a-Trim-Router-Into-a-CNC-Mill))

How it operates
* Four corner anchors with posts are fixed at the corners of the work
  surface. The machine releases four lower and four upper belts which the user
  hooks to the posts; the belts run diagonally to the corners.
  ([heise](https://www.heise.de/news/Kickstarter-Cubiio-Gordix-mobiler-Fraesroboter-11299639.html),
  [woodworking.nl thread](https://www.woodworking.nl/threads/kickstarter-portable-cnc-laser-gordix-desktop-cnc-zonder-vaste-tafel.45784/))
* Setup: measure the distances between corner posts on all four sides plus a
  diagonal, enter them in a table configurator; the software then accepts
  non-square layouts (it draws the parallelogram you entered). Several table
  setups can be saved; the config and jobs live on a micro SD card. Nylon
  spacers on the posts set the belt height to the stock.
  ([Zelpio hands-on](https://www.zelpio.com/fr/blog/gordix-cnc-review/),
  [heise](https://www.heise.de/news/Kickstarter-Cubiio-Gordix-mobiler-Fraesroboter-11299639.html))
* The body slides on the stock. For small pieces the reviewer had to build up
  the surrounding surface with scrap of the same thickness so the pod does not
  drop off the edge. ([Zelpio](https://www.zelpio.com/fr/blog/gordix-cnc-review/))
* Results reported by the pre-production reviewer: a 31.75 mm circle came out
  at 31.7 mm, no visible steps between depth passes, multi-tool jobs
  (V-carve, laser, pen, profile) registered with no visible drift. The main
  trade-off is speed and rigidity. ([Zelpio](https://www.zelpio.com/fr/blog/gordix-cnc-review/))
* Software: standard G-code from any CAM, plus a browser tool that makes
  toolpaths from images; on-device round display with a knob.
  ([GizmoCrowd](https://www.gizmocrowd.com/post/gordix-portable-cnc-review))
* Predecessor Cubiio X used four independently driven belts whose tension the
  firmware monitors and adjusts, accounting for friction, reaction torque and
  belt elasticity. ([Cubiio X Kickstarter](https://www.kickstarter.com/projects/cubiio/cubiio-x-portable-cnc-robot-for-makers))

Community reactions
* Maslow forum: mostly "a Maslow with eight motors at four times the price";
  Bar Smith (Maslow's author) suggests the extra belts exist because the belts
  attach at the body corners rather than at the bit, so the body must be kept
  from rotating. ([Maslow forum](https://forums.maslowcnc.com/t/other-sled-cnc-gordix/25838))
* Maslow forum: the cantilevered metal anchors on the sheet corners are what
  let GORDIX use small anchor spacings; Maslow's rotating arms limit belt
  angles (no closer than 20 deg to the cardinal directions) so Maslow anchors
  must sit far out. Reported usable areas for Maslow with tight anchors are
  much smaller than the anchor rectangle. ([Maslow forum](https://forums.maslowcnc.com/t/anchor-points-like-gordix/25952))
* Concerns raised: belt stretch limiting stiffness and feed, trim-router
  bearing life under long jobs, chips under a sliding base and support lost
  over already-cut areas. ([woodworking.nl](https://www.woodworking.nl/threads/kickstarter-portable-cnc-laser-gordix-desktop-cnc-zonder-vaste-tafel.45784/))
* Glowforge forum: the attraction is full-sheet, hands-free cutting without
  giving up floor space; many users lack even a 4 x 8 floor area.
  ([Glowforge community](https://community.glowforge.com/t/gordix-portable-cnc-kickstarter/143522))

Why eight belts? (inference, supported by the OpenTether model)
1. Belts at the body corners give yaw stiffness, which a router's reaction
   torque and off-centre friction need. Corner attachment also couples yaw to
   tension balance; the redundancy keeps all belts in their tension window.
2. Two belts per corner at different heights can apply a pitch/roll moment
   while the net horizontal force stays zero. That moves the table reaction
   under the pod, so it can stay level when part of its base is over an edge
   or a cut-out. Four belts in one plane cannot do this.
3. Twice the belts is twice the stiffness for the same belt type.

## Maslow 4 (open source, Bar Smith)

* Four steel-reinforced belts, each on a spool driven by a 24 V DC gearmotor;
  the belt passes between toothed rollers, one of which carries a magnetic
  encoder that measures belt length directly. Motor current gives belt
  tension. Two Z steppers with lead screws, 50-65 mm Z. Speed up to 2500
  mm/min; stated +-0.5 mm. ESP32-S3 controller, firmware is a FluidNC fork,
  browser UI over Wi-Fi. ([maslowcnc.com](https://www.maslowcnc.com/about-maslow4),
  [Appropedia](https://www.appropedia.org/Tolocar/Maslow4_(Open_Source_CNC_router)),
  [GitHub](https://github.com/MaslowCNC/Maslow_4))
* The four arms rotate around the router so all belt lines meet at the bit.
  That simplifies the math but leaves yaw to friction and limits belt angles.
* Calibration: retract to zero, extend and hook, move through a grid of points
  while pulling the lower belts taut (current sensing), then a genetic /
  "nudge the worst anchor" search finds the anchor coordinates.
  ([Appropedia](https://www.appropedia.org/Tolocar/Maslow4_(Open_Source_CNC_router)),
  [Calibration-Simulation](https://github.com/BarbourSmith/Calibration-Simulation))
* Price about $525 on Kickstarter, about EUR 560 later.
  ([woodworking.nl](https://www.woodworking.nl/threads/kickstarter-portable-cnc-laser-gordix-desktop-cnc-zonder-vaste-tafel.45784/))

## MPCNC (V1 Engineering, Ryan Zellars)

* A gantry CNC built from 3D-printed parts, EMT conduit or stainless tube and
  608 bearings. X and Y have two NEMA17s each plus one for Z; belts for
  motion; any size within reason, smaller is stiffer. Kit with Jackpot
  (ESP32/FluidNC) board about $301, total under about $450-580 including
  plastic and a router. Same frame does router, laser, plotter, drag knife.
  ([V1E docs](https://docs.v1e.com/mpcnc/intro/))
* Licence: CC BY-NC-SA 4.0 ([GitHub](https://github.com/V1EngineeringInc/MPCNC_Primo)).
  OpenTether takes the philosophy (printed parts, 608s, NEMA17s, common
  routers, open firmware) but no MPCNC files, so it can use a licence that
  allows commercial builds.

## Cable robots: Hangprinter and Klipper winch

* Hangprinter auto-calibration solves anchor positions from relative line
  lengths sampled at unknown positions with tight lines.
  ([auto-calibration-simulation](https://github.com/tobbelobb/auto-calibration-simulation-for-hangprinter))
  OpenTether's solver uses the same idea plus tensions, drum scale, yaw and
  tape priors.
* Klipper ships `winch` kinematics for cable robots. The Hangprinter author
  developed flex compensation for it (pretension pulls a purely geometric
  model off position) and noted that pulley wrap moves the effective anchor.
  ([Klipper discourse](https://klipper.discourse.group/t/flex-compensation-for-winch-kinematics/25031))
* RepRapFirmware allows up to nine anchors in Hangprinter kinematics.
  ([RRF PR 585](https://github.com/Duet3D/RepRapFirmware/pull/585))
* Klipper now supports HX711/HX717/ADS1220 load cells natively.
  ([Klipper docs](https://www.klipper3d.org/Load_Cell.html))

## Material data used

* Gates GT3 9 mm fiberglass belt: 5.7 lbf for 0.1 % elongation, so EA is
  about 25 kN. ([Carbide3D forum](https://community.carbide3d.com/t/belt-stretch-and-stepper-holding-measured/18480?page=6))
  GT2 belts are mildly non-linear (cubic fits best) but linear at low strain.
  ([MDPI Robotics 2018](https://www.mdpi.com/2218-6581/7/4/75))
* 1.5 mm 12-strand UHMWPE braid: EA taken as 45 kN (conservative estimate
  from fibre modulus about 100 GPa and braid efficiency; **measure it** with
  the bench test in docs/operation.md before trusting the stiffness numbers).

## What OpenTether takes from each

| idea | from |
|---|---|
| compact pod on the stock, lines at body corners, two decks, posts cantilevered off the sheet corners, tape-measure setup, 65 mm router + laser + pen | GORDIX |
| open hardware/firmware, browser UI, retract-to-zero, auto-calibration from taut-line measurements | Maslow 4 |
| printed parts + 608 bearings + NEMA17 + common routers, build it yourself | MPCNC |
| relative-length calibration, flex compensation, pulley-wrap modelling, Klipper winch heritage | Hangprinter / Klipper |
