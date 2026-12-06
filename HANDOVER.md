# Roadframe handover

## Project initialised

The existing, empty Git checkout at `/workspace/gta-game` is the Roadframe project root. The Cloud host has Godot 4.7.2 stable, Blender and GCC 14.2. GNU Make drives the standalone physics build. Native bindings will be built separately with SCons and a pinned official godot-cpp API. Windows export and target laptop testing remain unverified.

The first release gate is an engine-independent solver with quantified elasticity, yielding, post-yield stiffness, failure and two-way collision tests. Vehicle modelling and handling work depend on that gate.

## Standalone solver and Godot laboratory

- Implemented axial XPBD beams, oriented XPBD tetrahedra, material-specific elastic and plastic states, local fracture and support removal, swept planes/triangles, shared deformable contacts and friction.
- The ten standalone numerical tests passed. An equivalent loaded beam retained 100% of its original elastic stiffness. The bent three-bay specimen passed its stiffness envelope and settled for ten seconds.
- Added a 5–100 mph frontal specimen sweep and diagnosed high recoil. Linking tetrahedral permanent volumes to the six rest edge lengths and tuning the crumple dashpot passed this sweep. The 100 mph specimen measured about 0.373 m peak axial shortening, 11.58% maximum permanent link strain and 22.6 mph peak rebound. The specimen sweep does not require fractures in this uniform topology.
- Built the official 4.5 C++ API against installed Godot 4.7.2. The smoke test loaded the extension and verified barrier impact, pause, movement of the second deformable body and a live cantilever grab. The desktop lab ran visibly with native telemetry and slow motion.
- Added an original Meridian frame definition with differentiated front/rear structure, cabin, roof, mounting points, tunnel and powertrain. Its separate frame acceptance gate is tracked by `make frame-test`.

## Meridian physical frame

The 76-node, 290-connection frame weighs 1,420 kg with a 2.72 m wheelbase and measured centre-of-mass height of 0.535 m. Normal supported loading produced approximately 0.258% maximum elastic link strain and zero permanent set. At 5 mph measured front rest strain stayed below 0.60%, with zero fractures. At 40 and 100 mph, the front structure yielded and broke one and four links respectively, with no detected roof yield or material wall penetration. Fracture now includes an accumulated ductility limit for the thin end rails, separate from direct elastic overload. These are structural frame measurements without suspension or exterior component geometry.

The next gate is ordinary driving. A native four-wheel, force-based drivetrain prototype and first flat-track acceleration, braking, steering and motorway lane-change checks live under `vehicles/` and `tests/meridian_drive.cpp`. Complete the handling gate before modelling the finished saloon.

## Force-based driving prototype

The first repeatable handling suite now passes. It measured 0–60 mph in 8.31 s, 137.5 mph after the long acceleration run, 35.6 m emergency stopping, 13.9 mph after two seconds at full lock and a 3.33 m motorway lane change from 75 mph. The scripted drift reached 13.84° body sideslip and recovered to 0.011° with countersteering. The ride profile adds a bump, recessed channel, gravel, paved grades, a dirt ramp and wet pavement. Structural contact and tyre sampling use the same height profile. Controller action bindings are present; physical gamepad testing remains open.

## Model, runtime and release

The Blender source is `blender/meridian.blend` and the export is `assets/meridian.glb`. The modelling script generates the body panels, trims, light assemblies, wheels and cabin separately. Front, rear and cabin renders were inspected and the shoulder curves, panel apertures and glazing were revised. Godot merges the exported surfaces by material and skins them to moving frames derived from native node geometry. The structural overlay remains independent of the visible shell.

The runtime supports the intact driving modes, structural fixtures, frontal and offset/pole rigs, the two-Meridian encounter and a water basin. Take control to drive the live frame after an impact without a rebuild or repair. The headless Godot test exercises the GLB bind, the impact fixtures and shared world, the cantilever grab, driving input, post-impact takeover and basin setup. The same resources extracted from the Windows export's embedded package passed this smoke test under Linux. Actual Linux rendering and controls were exercised through the Cloud desktop.

The Windows artifact is `builds/windows/Roadframe.exe` with the companion DLL. The portable archive is `builds/Roadframe-Windows-x64.zip`. The 4.7.2 template archive was verified against the official SHA-512 list. The Windows x64 DLL exports `roadframe_init` and imports only the system C and kernel DLLs. A headless startup and loading the Windows DLL succeeded under Wine. The full Wine smoke run timed out, so interactive Windows gameplay remains unverified. Native Windows runtime and the target laptop performance budget still require validation.

Use [documentation/validation.md](documentation/validation.md) for the measured results, test scope and unfinished requirements. Active work should prioritize detached component topology and the resulting gameplay consequences, recorded audio provenance, and a full Windows and quantitative visual acceptance pass.
