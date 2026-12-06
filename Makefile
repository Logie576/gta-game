CXX ?= c++
CXXFLAGS ?= -O3 -g -std=c++20 -Wall -Wextra -Wpedantic

.PHONY: test benchmark native
test: builds/physics_tests
	./builds/physics_tests

benchmark: builds/physics_tests
	./builds/physics_tests --benchmark

native:
	PYTHONPATH="$${SCONS_PYTHONPATH:-/workspace/roadframe-tools/python}$${PYTHONPATH:+:$$PYTHONPATH}" python3 -m SCons platform=$${GODOT_PLATFORM:-linux} target=template_release -j$${BUILD_JOBS:-4}

builds/physics_tests: physics/world.cpp physics/world.hpp physics/fixtures.hpp tests/physics_tests.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) physics/world.cpp tests/physics_tests.cpp -o $@

.PHONY: crash-sweep
crash-sweep: builds/crash_sweep
	./builds/crash_sweep --strict

builds/crash_sweep: physics/world.cpp physics/world.hpp physics/fixtures.hpp tests/crash_sweep.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) physics/world.cpp tests/crash_sweep.cpp -o $@

.PHONY: frame-test
frame-test: builds/meridian_frame
	./builds/meridian_frame

builds/meridian_frame: physics/world.cpp physics/world.hpp vehicles/meridian.cpp vehicles/meridian.hpp physics/static_geometry.hpp tests/meridian_frame.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) physics/world.cpp vehicles/meridian.cpp tests/meridian_frame.cpp -o $@

.PHONY: drive-test
drive-test: builds/meridian_drive
	./builds/meridian_drive

builds/meridian_drive: physics/world.cpp physics/world.hpp vehicles/meridian.cpp vehicles/meridian.hpp vehicles/drivetrain.cpp vehicles/drivetrain.hpp sandbox/proving_ground.cpp sandbox/proving_ground.hpp tests/meridian_drive.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) physics/world.cpp vehicles/meridian.cpp vehicles/drivetrain.cpp sandbox/proving_ground.cpp tests/meridian_drive.cpp -o $@

.PHONY: water-test
water-test: builds/meridian_water
	./builds/meridian_water

builds/meridian_water: physics/world.cpp physics/world.hpp vehicles/meridian.cpp vehicles/meridian.hpp vehicles/drivetrain.cpp vehicles/drivetrain.hpp sandbox/proving_ground.hpp sandbox/water.cpp sandbox/water.hpp tests/meridian_water.cpp
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) physics/world.cpp vehicles/meridian.cpp vehicles/drivetrain.cpp sandbox/water.cpp tests/meridian_water.cpp -o $@
