# FUCKSTICK Hardware & CAD Specification
Version: 0.1 | 2026-12-27

## Purpose
Single source of truth for CAD, printable STL generation, procurement, and mechanical integration. Do not treat planned hardware as installed. Never invent measured dimensions or mounting locations.

## Mk I: current platform
- Chassis: four-wheel-drive chassis, label/MPN 21030025; approximately 180 x 140 mm footprint (verify actual physical envelope).
- Motors: four 3–6 V TT motors, 1:120 gearing, no factory encoders.
- Computer: Raspberry Pi 5; RAM configuration unverified.
- Control: existing Hiwonder-compatible controller/expansion hardware; exact board revision and mounting geometry unverified.
- Four motor command channels (m1–m4); FCS has sonar-assisted arming and manual drive.
- Networking: Wi-Fi and Ethernet; browser-based FCS.
- Software systems: FCS, CORE, personality/roommate functionality.

## Ordered, not yet mechanically verified
- Cameras: ordered; exact part numbers, optical axes, FOV, mounting dimensions TBD.
- IMU: ordered; model and mounting dimensions TBD.
- Raspberry Pi Pico: ordered; board revision TBD.

## Proposed or future hardware (not installed)
- ReSpeaker PCB-only microphone array, preferably model verified before enclosure design.
- LiDAR; model, scan-plane height and connector clearance TBD.
- External regulated DC bench PSU; voltage, polarity, current and barrel connector TBD.
- Encoder motor retrofit; tight clearance, do not assume 32 mm free space.
- Mk II Hiwonder chassis, robot arm, wrist camera, LiPo power and docking station.
- Additional compute or other sensor modules only after part selection.

## Mechanical design rules
1. Units: millimeters. Specify X=left/right, Y=front/back, Z=up/down; define origin and orientation in each design.
2. Confirm exact chassis, mounting hole centers/diameters, PCB keep-out zones, wheel travel, connector orientation and cable bend radius before finalizing geometry.
3. Design printable components with practical tolerances: initial FDM clearance 0.3 mm per mating side; adjust based on measured printer/material. Do not assume universal fit.
4. Prefer modular, removable brackets, common M2.5/M3 fasteners where compatible, captive nuts or heat-set inserts only where material thickness allows.
5. Provide service access to USB, Ethernet, power, microSD, switches, and sensors; avoid obstructing camera FOV, sonar beam or prospective LiDAR scan plane.
6. Avoid interfering with wheels, motor wiring, cooling and chassis center of gravity. Use strain relief and rounded edges.
7. Never guess screw-hole locations. For unmeasured interfaces, output a dimensioned measurement checklist or an adjustable prototype, clearly labeled NOT FIT-VERIFIED.
8. Prefer parametric OpenSCAD or FreeCAD source plus STL; STEP when feasible. Editable source is the master, STL is the print output.
9. Before final delivery check watertight manifold mesh, correct scale, print orientation, support needs, wall thickness, overhangs and mounting accessibility.
10. Include BOM, fasteners, assembly notes, critical dimensions, and assumptions for each design.

## CAD task template
Design: [part name]
Robot version: Mk I / Mk II
Function: [what it holds or protects]
Installed mating hardware: [exact model]
Measured mounting hole coordinates: [mm or UNKNOWN]
Envelope/clearance: [mm or UNKNOWN]
Connectors/cable exit: [direction]
Printer/material/nozzle: [details]
Fasteners: [type]
Deliverables: parametric source + STL (+ STEP if feasible), preview, BOM, print notes, fit verification checklist.

## Required behavior for Sol/Codex
- Read this file before selecting parts or generating CAD.
- Separate CONFIRMED, ORDERED, PROPOSED and UNKNOWN specifications.
- Ask for only the missing measurements that block the current design.
- Produce a test-fit prototype before a final enclosure when tolerances are unknown.
- Update this specification only when the user confirms new hardware or measurements.
