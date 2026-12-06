# Roadframe

Roadframe is a Godot 4 vehicle-physics sandbox built around the fictional 1996 Kessler Meridian 2.5. It includes an original C++20 deformable solver, a steerable rear-wheel-drive saloon, a ride course, a deep-water basin and repeatable impact rigs.

The source project is `project.godot` at the repository root. The Windows x64 export is `builds/windows/Roadframe.exe`. Keep its companion `libroadframe.windows.template_release.x86_64.dll` in the same folder. The portable ZIP includes both.

## Build and run

The tested Cloud toolchain is Godot 4.7.2 stable, GCC 14.2, GNU Make, Python 3.12, SCons 4.10.1 and official godot-cpp at commit `e83fd0904c13356ed1d4c3d09f8bb9132bdc6b77` (tag `godot-4.5-stable`). Blender 4.3.2 is available for the later vehicle mesh workflow.

From the project root, run these commands with the workspace dependencies already available.

```sh
make test
make crash-sweep
make frame-test
make drive-test
make water-test
make benchmark
make native
godot --headless --editor --import --quit
godot --headless --script res://tests/godot_smoke.gd
godot --path .
```

On another machine, install SCons for Python and clone the pinned godot-cpp tag into a **separate** directory. Export `GODOT_CPP_DIR` as the checkout's absolute path. If SCons was installed with `pip install --target`, export `SCONS_PYTHONPATH` to that target. The Cloud defaults are `/workspace/roadframe-tools/godot-cpp` and `/workspace/roadframe-tools/python`. The first editor import discovers the extension. On a sandboxed terminal, direct Godot's XDG cache, config and data locations to writable directories if needed.

## Lab controls

Choose **Meridian handling pad**, **Meridian ride course** or **Deep-water basin** for driving. Use **WASD** or the controller axes to drive and **Space** for the handbrake. **G** toggles automatic shifting and **Q / E** change gear. Hold **S** at rest to reverse. For an impact, choose the rig and launch speed, then **Reset** and **Run**. **Take control** adds the driving controls to the live, potentially damaged frame in the same scene.

**P** starts or pauses and **Period** advances one 120 Hz tick. **T** toggles quarter speed. **B** toggles beams, **M** toggles bodywork, **X** toggles the collision shell, **F1** toggles telemetry and **F11** toggles fullscreen. Hold the right mouse button to orbit, scroll to zoom, and left-drag a visible structural node to apply a force during simulation. **F** switches to a free camera. **Escape** pauses and releases the mouse.

The default scene is a stationary, preloaded impact setup. The speed shown on reset is the initial condition. The car moves after unpausing.

## Assets and test documentation

- Editable master scene in [blender/meridian.blend](blender/meridian.blend). Rebuild it and the GLB by running `blender -b --factory-startup --python-exit-code 1 --python blender/generate_meridian.py -- --render`.
- Technical architecture and numerical limitations in [documentation/solver.md](documentation/solver.md).
- Measurements and coverage in [documentation/validation.md](documentation/validation.md).
- Current handover in [HANDOVER.md](HANDOVER.md).

## Windows export

Build the x86-64 Windows GDExtension with SCons and MinGW-w64.

```sh
python3 -m SCons platform=windows arch=x86_64 target=template_release use_static_cpp=yes
godot --headless --editor --import --quit
godot --headless --export-release "Windows Desktop" builds/windows/Roadframe.exe
```

Use the matching Godot export template installed in Godot's template directory. For a cross-build on Linux, supply `mingw_prefix=/absolute/toolchain/prefix` if the toolchain is outside PATH. The ZIP contains the executable, DLL, quick-start instructions and bundled engine notices.
