import os

project = Dir("#").abspath
bindings = os.environ.get("GODOT_CPP_DIR", "/workspace/roadframe-tools/godot-cpp")
if not os.path.isfile(os.path.join(bindings, "SConstruct")):
    Exit("Set GODOT_CPP_DIR to the official godot-cpp checkout described in README.md.")

ARGUMENTS.setdefault("build_profile", os.path.join(project, "native", "build_profile.json"))
env = SConscript(os.path.join(bindings, "SConstruct"))
env.Append(CPPPATH=[os.path.join(project, "physics")])
if env["platform"] == "windows" and not env.get("use_mingw", False) and os.name == "nt":
    env.Append(CXXFLAGS=["/std:c++20", "/EHsc"], CPPDEFINES=["NOMINMAX"])
else:
    env.Append(CXXFLAGS=["-std=c++20", "-fexceptions"])
sources = [
    env.SharedObject("builds/objects/water" + env["suffix"] + env["SHOBJSUFFIX"], "sandbox/water.cpp"),
    env.SharedObject("builds/objects/drivetrain" + env["suffix"] + env["SHOBJSUFFIX"], "vehicles/drivetrain.cpp"),
    env.SharedObject("builds/objects/road" + env["suffix"] + env["SHOBJSUFFIX"], "sandbox/proving_ground.cpp"),
    env.SharedObject("builds/objects/meridian" + env["suffix"] + env["SHOBJSUFFIX"], "vehicles/meridian.cpp"),
    env.SharedObject("builds/objects/world" + env["suffix"] + env["SHOBJSUFFIX"], "physics/world.cpp"),
    env.SharedObject("builds/objects/lab_bridge" + env["suffix"] + env["SHOBJSUFFIX"], "native/lab_bridge.cpp"),
]
extension = env.SharedLibrary("builds/libroadframe" + env["suffix"] + env["SHLIBSUFFIX"], sources)
Default(extension)
