#include "fixtures.hpp"
#include "static_geometry.hpp"
#include "../sandbox/water.hpp"

#include <optional>

#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/godot.hpp>

using namespace godot;
using namespace roadframe;

namespace {

constexpr double tick = 1.0 / 120;

Vector3 godot_vec(Vec p) { return {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)}; }
Vec solver_vec(Vector3 p) { return {p.x, p.y, p.z}; }

class RoadframeLab : public RefCounted {
    GDCLASS(RoadframeLab, RefCounted);

    World world;
    fixtures::Block primary{};
    std::optional<Meridian> frame, second_frame;
    std::optional<WaterState> basin;
    std::optional<MeridianDrive> driver;
    GroundQuery ground{level_ground};
    DriveInput drive_input;
    PackedVector3Array rest_frame;
    int active_scenario{};
    Index grabbed{none};
    Vec target;
    double initial_energy{};
    double peak_penetration{}, plastic_work{}, damping_work{}, friction_work{}, failure_work{};

protected:
    static void _bind_methods() {
        ClassDB::bind_method(D_METHOD("reset", "scenario", "mph"), &RoadframeLab::reset);
        ClassDB::bind_method(D_METHOD("step"), &RoadframeLab::step);
        ClassDB::bind_method(D_METHOD("positions"), &RoadframeLab::positions);
        ClassDB::bind_method(D_METHOD("structure"), &RoadframeLab::structure);
        ClassDB::bind_method(D_METHOD("surface_indices"), &RoadframeLab::surface_indices);
        ClassDB::bind_method(D_METHOD("telemetry"), &RoadframeLab::telemetry);
        ClassDB::bind_method(D_METHOD("grab", "node", "target"), &RoadframeLab::grab);
        ClassDB::bind_method(D_METHOD("release"), &RoadframeLab::release);
        ClassDB::bind_method(D_METHOD("drive", "accelerator", "brake", "steering", "handbrake", "shift", "automatic"),
                             &RoadframeLab::drive);
        ClassDB::bind_method(D_METHOD("road_profile"), &RoadframeLab::road_profile);
        ClassDB::bind_method(D_METHOD("rest_geometry"), &RoadframeLab::rest_geometry);
        ClassDB::bind_method(D_METHOD("frame_geometry"), &RoadframeLab::frame_geometry);
        ClassDB::bind_method(D_METHOD("second_geometry"), &RoadframeLab::second_geometry);
        ClassDB::bind_method(D_METHOD("take_control"), &RoadframeLab::take_control);
    }

public:
    void reset(int scenario, double mph) {
        world = World{};
        world.reserve(180, 800, 420, 380);
        frame.reset();
        second_frame.reset();
        basin.reset();
        active_scenario = scenario;
        rest_frame.clear();
        driver.reset();
        drive_input = {};
        ground = scenario == 7 ? pool_ground : (scenario == 5 ? ride_ground : level_ground);
        if (scenario == 7) add_pool_collision(world);
        else if (scenario == 5) add_ride_collision(world);
        else world.add_plane({0, 1, 0}, 0, scenario == 4 ? .56 : .025);
        grabbed = none;
        peak_penetration = plastic_work = damping_work = friction_work = failure_work = 0;
        if (scenario == 4 || scenario == 5 || scenario == 7) {
            if (scenario == 7) basin.emplace();
            create_frame({});
            driver.emplace(world, *frame);
            // Let the static wheel loads settle before releasing the controls.
            for (int i = 0; i < 96; ++i) {
                driver->apply(world, {}, tick, ground);
                world.step(tick);
            }
        } else if (scenario == 6) {
            create_frame({-7.6, 0, 0});
            second_frame = build_meridian(world, {0, 0, .40});
            world.launch(frame->body, {std::clamp(mph, 0.0, 100.0) * .44704, 0, 0});
        } else if (scenario == 8 || scenario == 9) {
            create_frame({-5.8, 0, 0});
            if (scenario == 8) add_static_box(world, {.16, .8, -.62}, {.16, .8, .16}, 0, .55);
            else add_static_box(world, {.23, .8, -.70}, {.25, .80, .75}, -.20, .65);
            world.launch(frame->body, {std::clamp(mph, 0.0, 100.0) * .44704, 0, 0});
        } else if (scenario == 3) {
            create_frame({-5.8, 0, 0});
            world.add_plane({-1, 0, 0}, 0, .65);
            world.launch(frame->body, {std::clamp(mph, 0.0, 100.0) * .44704, 0, 0});
        } else if (scenario == 2) {
            primary = fixtures::block(world, {{0, 1.0, -.45}, {3.3, .68, .9}, 8, 340,
                sheet_steel, true, true, true, .045});
        } else {
            primary = fixtures::block(world, {{-7.7, .047, -.70}, {3.5, .83, 1.4}, 9, 920,
                crumple_steel, false, true, true, .045});
            if (scenario == 0) {
                world.add_plane({-1, 0, 0}, 0, .65);
            } else {
                fixtures::block(world, {{0, .047, -.30}, {3.5, .83, 1.4}, 9, 1150,
                    crumple_steel, false, true, true, .045});
            }
            world.launch(primary.body, {std::clamp(mph, 0.0, 100.0) * .44704, 0, 0});
        }
        initial_energy = world.kinetic_energy();
    }

    void step() {
        if (grabbed != none) {
            const Node &n = world.nodes()[grabbed];
            Vec force = (target - n.position) * 170000 - n.velocity * 3300;
            const double magnitude = norm(force);
            if (magnitude > 180000) force = force * (180000 / magnitude);
            world.apply_force(grabbed, force);
        }
        if (driver) {
            if (basin) {
                basin->apply(world, *frame, tick);
                driver->submerged = basin->hydrolocked;
            }
            driver->apply(world, drive_input, tick, ground);
            drive_input.shift = 0;
        }
        world.step(tick);
        const auto &m = world.metrics;
        peak_penetration = std::max(peak_penetration, m.max_penetration);
        plastic_work += m.plastic_work;
        damping_work += m.damping_work;
        friction_work += m.friction_work;
        failure_work += m.failure_work;
    }

    PackedVector3Array positions() const {
        PackedVector3Array result;
        result.resize(world.nodes().size());
        auto *out = result.ptrw();
        for (const auto &n : world.nodes()) *out++ = godot_vec(n.position);
        return result;
    }

    // One stride-4 record per connection: start, end, axial force in N, failed.
    PackedFloat32Array structure() const {
        PackedFloat32Array result;
        result.resize(world.beams().size() * 4);
        auto *out = result.ptrw();
        for (const auto &b : world.beams()) {
            *out++ = static_cast<float>(b.a);
            *out++ = static_cast<float>(b.b);
            *out++ = static_cast<float>(b.force);
            *out++ = b.broken ? 1.f : 0.f;
        }
        return result;
    }

    PackedInt32Array surface_indices() const {
        PackedInt32Array result;
        const auto count = std::count_if(world.faces().begin(), world.faces().end(),
            [&](const Face &face) { return !driver || face.body == frame->body || (second_frame && face.body == second_frame->body); });
        result.resize(count * 3);
        auto *out = result.ptrw();
        for (const auto &face : world.faces()) {
            if (driver && face.body != frame->body && (!second_frame || face.body != second_frame->body)) continue;
            for (Index n : face.nodes) *out++ = static_cast<int32_t>(n);
        }
        return result;
    }

    Dictionary telemetry() const {
        Dictionary result;
        if (world.nodes().empty()) return result;
        const Vec velocity = frame ? meridian_velocity(world, *frame) : fixtures::velocity(world, primary);
        const Vec center = frame ? meridian_center(world, *frame) : fixtures::center(world, primary);
        result["speed_mph"] = norm(velocity) / .44704;
        result["center"] = godot_vec(center);
        result["nodes"] = static_cast<int64_t>(world.nodes().size());
        result["beams"] = static_cast<int64_t>(world.beams().size());
        result["broken"] = fixtures::broken(world);
        result["contacts"] = world.metrics.contacts;
        result["penetration_mm"] = peak_penetration * 1000;
        result["permanent_pct"] = fixtures::permanent(world) * 100;
        result["peak_force_kn"] = world.metrics.max_force / 1000;
        result["substeps"] = world.metrics.substeps;
        result["iterations"] = world.metrics.iterations;
        result["solve_ms"] = world.metrics.step_us / 1000;
        result["kinetic_kj"] = world.kinetic_energy() / 1000;
        result["initial_kj"] = initial_energy / 1000;
        result["plastic_kj"] = plastic_work / 1000;
        result["damping_kj"] = damping_work / 1000;
        result["friction_kj"] = friction_work / 1000;
        result["failure_kj"] = failure_work / 1000;
        if (driver) {
            const auto &state = driver->state;
            result["rpm"] = state.rpm;
            result["gear"] = state.reversing ? -1 : state.gear;
            result["steering_deg"] = state.steer * (180 / std::acos(-1.0));
            result["yaw_deg"] = state.yaw_rate * (180 / std::acos(-1.0));
            result["heading"] = godot_vec(state.forward);
            result["up"] = godot_vec(state.up);
            result["engine_output"] = state.engine_output;
            result["coolant_c"] = state.coolant_c;
            if (basin) {
                result["flooding"] = basin->flooded;
                result["submersion"] = basin->submersion;
                result["hydrolocked"] = basin->hydrolocked;
            }
            Array wheels;
            for (unsigned i = 0; i < state.wheels.size(); ++i) {
                const auto &wheel = state.wheels[i];
                const Vec mount = world.nodes()[frame->suspension_mounts[i]].position;
                const Vec hub = mount - state.up * (.35 - wheel.compression);
                Dictionary data;
                data["hub"] = godot_vec(hub);
                data["steer"] = wheel.steer;
                data["omega"] = wheel.omega;
                data["load_n"] = wheel.load;
                data["travel_mm"] = wheel.compression * 1000;
                data["slip_ratio"] = wheel.longitudinal_slip;
                data["slip_angle"] = wheel.lateral_slip;
                data["grounded"] = wheel.grounded;
                wheels.append(data);
            }
            result["wheels"] = wheels;
        }
        return result;
    }

    void grab(int index, Vector3 point) {
        if (index < 0 || static_cast<std::size_t>(index) >= world.nodes().size() ||
            world.nodes()[index].inverse_mass == 0) return;
        grabbed = static_cast<Index>(index);
        target = solver_vec(point);
    }

    void release() { grabbed = none; }

    void drive(double accelerator, double brake, double steering, bool handbrake, int shift, bool automatic) {
        if (!driver) return;
        driver->state.automatic = automatic;
        const double forward = driver->state.forward_speed;
        const bool reverse = brake > .15 && accelerator < .05 && forward < .38;
        if (reverse) drive_input = {brake, 0, steering, handbrake, 0, true};
        else if (forward < -.38 && accelerator > .10) drive_input = {0, accelerator, steering, handbrake, 0};
        else drive_input = {accelerator, brake, steering, handbrake, shift};
    }

    PackedVector3Array road_profile() const {
        PackedVector3Array result;
        auto copy = [&](const auto &profile) {
            for (const auto &r : profile) result.append(godot_vec({r.x, r.height, static_cast<double>(r.terrain)}));
        };
        if (active_scenario == 7) copy(pool_profile);
        else copy(ride_profile);
        return result;
    }

    bool take_control() {
        if (!frame || driver) return false;
        driver.emplace(world, *frame);
        const auto &nodes = world.nodes();
        const auto &mounts = frame->suspension_mounts;
        const Vec longitudinal = nodes[mounts[0]].position + nodes[mounts[1]].position -
            nodes[mounts[2]].position - nodes[mounts[3]].position;
        const double width = norm(longitudinal);
        if (width > .01) driver->seed_rolling(dot(meridian_velocity(world, *frame), longitudinal / width));
        return true;
    }

    PackedVector3Array rest_geometry() const { return rest_frame; }

    PackedVector3Array frame_geometry() const { return geometry(frame); }
    PackedVector3Array second_geometry() const { return geometry(second_frame); }

private:
    PackedVector3Array geometry(const std::optional<Meridian> &car) const {
        PackedVector3Array result;
        if (!car) return result;
        result.resize(car->count);
        auto *out = result.ptrw();
        for (Index i = car->first; i < car->first + car->count; ++i) *out++ = godot_vec(world.nodes()[i].position);
        return result;
    }

    void create_frame(Vec translation) {
        frame = build_meridian(world, translation);
        rest_frame.resize(frame->count);
        auto *out = rest_frame.ptrw();
        for (Index i = frame->first; i < frame->first + frame->count; ++i)
            *out++ = godot_vec(world.nodes()[i].position - translation);
    }
};

void initialise(ModuleInitializationLevel level) {
    if (level == MODULE_INITIALIZATION_LEVEL_SCENE) ClassDB::register_class<RoadframeLab>();
}

void shutdown(ModuleInitializationLevel) {}

} // namespace

extern "C" GDExtensionBool GDE_EXPORT roadframe_init(GDExtensionInterfaceGetProcAddress get,
                                                     GDExtensionClassLibraryPtr library,
                                                     GDExtensionInitialization *init) {
    GDExtensionBinding::InitObject bindings(get, library, init);
    bindings.register_initializer(initialise);
    bindings.register_terminator(shutdown);
    bindings.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
    return bindings.init();
}
