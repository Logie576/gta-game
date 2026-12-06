# Structural solver

## Method selection

The BeamNG JBeam introduction and sections URLs were requested directly. The Cloud proxy returned HTTP 403, so the analysis uses the public node/beam concept and accessible independent numerical references. No game source code, vehicle data or assets were used.

| Method | Assessment for Roadframe |
| --- | --- |
| Node-and-beam | Discrete, inspectable load paths and straightforward connections that can yield or fail. An unbraced collection of axial links has mechanisms in shear and torsion. |
| XPBD | Compliant constraints expose a physical stiffness parameter and a force estimate from the multiplier. Installed as a fixed 120 Hz outer step with six substeps and 14 Gauss–Seidel iterations. Large mass ratios and dense relative contacts still need convergence testing. |
| Angular/bending and tetrahedral constraints | Cross-section diagonals and signed-volume tetrahedra supplement axial links. Cantilever and twist fixtures measure their effective behaviour. Discrete shell hinges could add panel bending when shells are available. |
| Corotational elasticity | Rotation of a local strain frame can provide a more faithful continuum stress tensor than edge springs. It requires element frames, conditioned rest inverses and an inversion/fracture strategy. This prototype uses the simpler discrete formulation with measured gate tests. |
| Elastoplasticity | The edge reference length moves towards the measured loaded configuration once the strain threshold is exceeded. Its elastic slope remains intact until a separate severe-strain weakening threshold. An oriented tetrahedron derives its reference volume from its six permanent edge lengths where the metric remains valid. |
| Local shape matching / hybrid clusters | Suitable candidates for stiff assemblies where fine-grained strain is less valuable. Welded or overly rigid cluster overlap can obstruct fracture and store conflicting rest shapes. The first powertrain structure uses a compact triangulated cluster with explicit mount links. |
| Continuous collision and two-way resolution | A swept-BVH query and conservative point-to-moving-triangle distance bound generate sphere/triangle contacts. Static analytic planes use signed interval crossing. Normal projection distributes correction through inverse mass and barycentrics, followed by an inelastic normal impulse and Coulomb friction. |

The XPBD updates follow the compliance form in Macklin, Müller and Chentanez, *XPBD: Position-Based Simulation of Compliant Constrained Dynamics* (2016). Substeps are motivated by Macklin et al., *Small Steps in Physics Simulation* (2019). The public PositionBasedDynamics documentation was consulted for method trade-offs. [XPBD DOI](https://doi.org/10.1145/2994258.2994272) · [Small Steps DOI](https://doi.org/10.1145/3309486.3340247) · [PositionBasedDynamics](https://github.com/InteractiveComputerGraphics/PositionBasedDynamics) · [JBeam introduction](https://documentation.beamng.com/modding/vehicle/intro_jbeam/) · [JBeam sections](https://documentation.beamng.com/modding/vehicle/sections/)

## Implementation notes

- Solver lengths, masses, timing and forces are SI. Positions and velocities are double precision in the standalone solver. Godot converts visual positions to floats.
- Structure, volumes and contact connectivity live in contiguous C++ vectors with setup-time capacity reservation. A refittable swept BVH, same-body subtree pruning, cached adjacency, and active constraint lists reduce repeated work. Contact normals can be retained across a near-zero separation on the same feature. Disconnected links retain stable debug IDs and leave the active solve immediately.
- Tetrahedra use the signed determinant scaled to length units. The permanent geometry uses the Gram determinant computed from rest lengths; an inconsistent or nearly singular rest metric keeps the last viable oriented volume. A tetrahedron ceases to apply forces once a supporting link breaks.
- Axial force is recorded in newtons. A calibrated section-area model would be needed to report stress in pascals. The solver reports plastic reference work, spring energy, dissipation at axial dampers and friction impulses, and link failure work. Their sum does not account for all energy lost to inelastic contact and numerical position projection.
- The node/face CCD is bounded and does not guarantee edge/edge coverage. Contact pairs are built once per substep from predicted positions. This implementation does not yet have a fully converged manifold refresh, detached component self-collision, sleeping, solver parallelism or analytical buckling modes.
- Collision skins derive from physical triangles. Exterior component surfaces, mesh bindings, dynamic detached fragments and complete vehicle collision-envelope validation are later gates.

## Validation units

Tests distinguish fixture behaviour from Meridian behaviour. A straight laboratory specimen can demonstrate progressive permanent strain, bounded penetration and settling, while vehicle calibration still needs realistic rails, shell topology, suspension integration and repeatable full-body impact testing. Rear-to-front centroid distance measures specimen compression independently of specimen rotation. Axial beam length rate measures residual deformation independently of bulk translation and rotation.
