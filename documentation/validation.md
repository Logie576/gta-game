# Roadframe validation

The numerical runs used GCC 14.2 on the Cloud Linux host. The application was exercised in Godot 4.7.2 stable with the official godot-cpp 4.5 API. Distances, speeds and load figures are simulation measurements.

| Test | Observed result |
| --- | --- |
| Standalone elasticity, bending, yielding, failure and contact | 10 assertions groups passed. Axial steel stiffness measured 22 MN/m in both compression and tension. A yielding beam retained 100% of its elastic stiffness. The bent three-bay frame measured 548 to 657 kN/m before and after yielding, within its configured stiffness envelope. |
| Continuous collisions | A 1,400 m/s projectile met a thin triangle within one unsubdivided tick. The fixture reported zero resolved depth after a predicted crossing of several metres. A moving kinematic triangle also transferred its motion. |
| Frontal laboratory specimens | Eight passes at 5, 10, 20, 30, 40, 60, 80 and 100 mph. At 100 mph the specimen measured 0.373 m peak axial shortening and 11.58% permanent strain. The maximum surviving link length rate after ten seconds was 1.69 mm/s. [Raw sweep](frontal-specimen.csv) |
| Meridian frame | 76 nodes, 290 connections, 1,420 kg and a 2.72 m wheelbase. The supported fixture measured 0.258% elastic strain and zero permanent set. It was also tested at all eight frontal speeds. Four links broke at 100 mph, with a peak local shortening ratio of about 0.93 and no measured yielding in the roof. |
| Offset and repeat vehicle impact | The struck Meridian reached 13.17 m/s, both frames yielded and a repeated collision increased accumulated plastic strain. Maximum signed contact depth was about 2.96 mm. |
| Other Meridian impacts | Pole, angled offset, side and rear fixtures at about 40 mph transferred energy and produced structural yielding. The current node–face method measures penetration at generated features. It has no edge–edge coverage guarantee. |
| Straight-line driving | 0–60 mph in 8.31 s, 137.52 mph at the end of the 58 s run, and 35.63 m from 60 mph to roughly 1 mph under emergency braking. |
| Steering and handling | 13.87 mph after 2 s at full steering lock. A 75 mph lane-change fixture moved 3.33 m laterally. The slalom recorded 1.65 m lateral excursion. The scripted drift peaked at 13.84° sideslip and settled to 0.011° after countersteering. |
| Ride course | Driven across the raised section, recessed channel, rough gravel, grades and ramp. All four wheels were unloaded for a total of 77 ticks. The car stayed upright. |
| Deep-water basin | Initial entry at 0.23 s, hydrolock at 0.85 s, approximately 19.5 kN peak buoyancy, eventual full flooding and a settled centre-of-mass elevation of −2.79 m. |
| Numerical solver benchmark | Two 100-node fixtures, 682 beams, 288 tetrahedra, 392 triangles and 420 ticks. Median 2.22 ms, p95 3.36 ms, peak 11.45 ms. This is solver-only timing from a shared host. |

The shell was rendered and inspected in Blender from front, rear and cabin angles. A second pass refined the panels, apertures and glazing. In Godot, the model binds to 76 physical anchors and four wheel transforms. The visual tests exercised the lab, slow motion, handling pad and the impact sequence. The Cloud rendered with Mesa llvmpipe. Target-laptop GPU frame time and the 120 FPS goal need measurement on the requested hardware.

## Remaining acceptance work

- High-severity panel distortion can still produce gaps and awkward normals. Door, lamp, bumper and glass detachment need explicit fracture topology, coherent visible fragments and dynamic component collision. Wheel alignment and engine cooling respond to damage, but detached wheel bodies and complete drivetrain failure modes are unfinished.
- More test coverage is needed for post-crash handling, rollovers, sustained repeat impacts and the complete crash severity matrix across obstacle shapes. The eight-speed frontal sweeps establish progression and contact stability for the selected fixtures.
- The environment includes an instrumented impact range, handling pad, ride profile and basin. A fuller road network, separate kerbs and manholes, moveable blocks, breakable props and a dedicated rollover rig are unfinished.
- The audio mixer awaits licensed recordings and audible validation. No substitute generated engine sound is included.
- Buoyancy, drag, flooding and hydrolock operate on the shared chassis. Individual detached component buoyancy will require independent component bodies.
- The solver reports representative structural/contact work, CPU solver time and FPS. CPU frame time is reported. GPU timing is shown when the renderer supplies it. Calibrated material stress in pascals remains unfinished.
