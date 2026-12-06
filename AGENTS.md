# Roadframe

Roadframe is an original Godot vehicle-physics research project. Keep the portable C++20 solver under `physics/` independent of Godot. Keep GDExtension bindings in `native/`, repeatable fixtures in `tests/` and render/input code in the Godot project.

Work in the existing checkout. Run `make test` before changing milestones. Record actual measurements, environment limits and remaining gates in HANDOVER.md after each significant milestone. Keep direct numerical checks separate from visual and gameplay acceptance. Never substitute procedural damage by vehicle speed for structural contact response. Do not commit generated binaries or third-party source trees.

The desktop entry point is `project.godot`. Run `make frame-test`, `make drive-test` and `make water-test` for the corresponding subsystems. Run the Godot smoke script after rebuilding native and importing assets. The simulation and render embedding use metres and +X forward, +Y up. Build binaries into the ignored `builds/` directory. Keep the Blender source outside the Godot import scan and retain the editable panel objects.
