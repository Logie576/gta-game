#include "../vehicles/meridian.hpp"
#include "../physics/static_geometry.hpp"

#include <algorithm>
#include <iostream>

using namespace roadframe;

namespace {

constexpr double tick = 1.0 / 120;

World frame_world() {
    World world;
    world.reserve(200, 1100, 400, 400);
    return world;
}

bool dimensions_and_load() {
    auto world = frame_world();
    const auto car = build_meridian(world);
    double mass = 0;
    for (const auto &n : world.nodes()) mass += n.mass;
    const Vec original = meridian_center(world, car);
    const auto &nodes = world.nodes();
    const double wheelbase = nodes[car.suspension_mounts[0]].position.x -
        nodes[car.suspension_mounts[2]].position.x;
    const auto gravity = world.settings.gravity;
    for (unsigned i = 0; i < 360; ++i) {
        for (Index n : car.suspension_mounts) world.apply_force(n, -gravity * (Meridian::mass / 4));
        world.step(tick);
    }
    double strain = 0, permanent = 0;
    for (const auto &b : world.beams()) {
        strain = std::max(strain, std::abs(norm(nodes[b.a].position - nodes[b.b].position) / b.original - 1));
        permanent = std::max(permanent, std::abs(b.rest / b.original - 1));
    }
    std::cout << "frame nodes=" << car.count << " beams=" << car.beam_count << " mass_kg=" << mass
              << " wheelbase_m=" << wheelbase << " center_height_m=" << original.y
              << " ordinary_load_strain=" << strain << " plastic_strain=" << permanent << '\n';
    return mass == Meridian::mass && std::abs(wheelbase - Meridian::wheelbase) < 1e-8 &&
        original.y > .35 && original.y < .65 && std::abs(original.z) < 1e-6 &&
        strain < .013 && permanent == 0;
}

struct Crash {
    double front{}, cabin{}, penetration{}, compression{}, rebound{}, fracture{};
};

Crash impact(double mph) {
    auto world = frame_world();
    world.settings.gravity = {};
    world.add_plane({-1, 0, 0}, 0, 0);
    const auto car = build_meridian(world, {-2.61, 0, 0});
    world.launch(car.body, {mph * .44704, 0, 0});
    Crash result;
    for (unsigned i = 0; i < 360; ++i) {
        world.step(tick);
        result.rebound = std::max(result.rebound, -meridian_velocity(world, car).x / .44704);
        for (const auto &node : world.nodes()) {
            if (node.collides) result.penetration = std::max(result.penetration, node.position.x + node.radius);
        }
        for (const auto &b : world.beams()) {
            const auto &a = world.nodes()[b.a];
            const auto &z = world.nodes()[b.b];
            if (a.region < static_cast<Index>(MeridianRegion::front_mounts) ||
                z.region < static_cast<Index>(MeridianRegion::front_mounts)) continue;
            result.compression = std::max(result.compression, 1 - norm(z.position - a.position) / b.original);
        }
    }
    for (const auto &b : world.beams()) {
        auto &a = world.nodes()[b.a];
        auto &z = world.nodes()[b.b];
        const double plastic = std::abs(b.rest / b.original - 1);
        if (a.region >= static_cast<Index>(MeridianRegion::front_mounts) &&
            a.region <= static_cast<Index>(MeridianRegion::front_bumper) &&
            z.region >= static_cast<Index>(MeridianRegion::front_mounts) &&
            z.region <= static_cast<Index>(MeridianRegion::front_bumper)) {
            result.front = std::max(result.front, plastic);
        }
        if (a.region == static_cast<Index>(MeridianRegion::roof) &&
            z.region == static_cast<Index>(MeridianRegion::roof)) result.cabin = std::max(result.cabin, plastic);
        if (b.broken) ++result.fracture;
    }
    std::cout << "frontal " << mph << " mph: front_plastic=" << result.front << " roof_plastic=" << result.cabin
              << " max_depth_m=" << result.penetration << " peak_local_compression=" << result.compression
              << " rebound_mph=" << result.rebound << " broken=" << result.fracture << '\n';
    return result;
}

bool off_axis() {
    bool success = true;
    for (unsigned test = 0; test < 4; ++test) {
        auto world = frame_world();
        world.settings.gravity = {};
        double yaw = 0, z = 0, x = -3.2;
        if (test == 0) add_static_box(world, {.16, .8, -.62}, {.16, .8, .16});
        if (test == 1) add_static_box(world, {.23, .8, -.7}, {.25, .8, .75}, -.20);
        if (test == 2) {
            world.add_plane({-1, 0, 0}, 0, 0);
            yaw = std::acos(-1.0) * .5;
            x = -1.3;
        }
        if (test == 3) {
            world.add_plane({-1, 0, 0}, 0, 0);
            yaw = std::acos(-1.0);
        }
        const auto car = build_meridian(world, {x, 0, z}, yaw);
        world.launch(car.body, {17.88, 0, 0});
        const double initial = world.kinetic_energy();
        double depth = 0, energy_gain = 0, damage = 0;
        for (unsigned i = 0; i < 220; ++i) {
            world.step(tick);
            depth = std::max(depth, world.metrics.max_penetration);
            energy_gain = std::max(energy_gain, world.kinetic_energy() + world.elastic_energy() - initial);
        }
        for (const auto &beam : world.beams()) damage = std::max(damage, beam.plastic_path);
        std::cout << std::array{"pole", "angled offset", "side barrier", "rear barrier"}[test]
                  << " depth_m=" << depth << " peak_extra_j=" << energy_gain << " plastic_path=" << damage << '\n';
        success = success && depth < .055 && energy_gain < initial * .025 && damage > .01;
    }
    return success;
}

bool shared_meridian_impact() {
    auto world = frame_world();
    world.settings.gravity = {};
    const auto a = build_meridian(world, {-5.2, 0, 0});
    const auto b = build_meridian(world, {0, 0, .40});
    world.launch(a.body, {29, 0, 0});
    const auto initial = world.momentum();
    double max_depth = 0;
    for (unsigned i = 0; i < 260; ++i) {
        world.step(tick);
        max_depth = std::max(max_depth, world.metrics.max_penetration);
    }
    const double drift = norm(world.momentum() - initial) / norm(initial);
    const double target_speed = meridian_velocity(world, b).x;
    auto damage = [&](Meridian frame) {
        double value = 0;
        for (Index i = frame.first_beam; i < frame.first_beam + frame.beam_count; ++i)
            value = std::max(value, world.beams()[i].plastic_path);
        return value;
    };
    const auto damage_a = damage(a), damage_b = damage(b);
    // Launch the faster body back toward the other from their actual post-impact state.
    const Vec direction = meridian_center(world, b) - meridian_center(world, a);
    const double distance = norm(direction);
    if (distance > 1e-6) world.launch(a.body, meridian_velocity(world, b) + direction * (34 / distance));
    const auto after_launch = world.momentum();
    for (unsigned i = 0; i < 360; ++i) {
        world.step(tick);
        max_depth = std::max(max_depth, world.metrics.max_penetration);
    }
    const double repeat_error = norm(world.momentum() - after_launch) / norm(after_launch);
    const double extra = std::max(damage(a) - damage_a, damage(b) - damage_b);
    std::cout << "offset two frames: target_m_s=" << target_speed << " first_damage="
              << damage_a << '/' << damage_b << " repeat_extra=" << extra << " max_depth_m="
              << max_depth << " relative_momentum_errors=" << drift << '/' << repeat_error << '\n';
    return target_speed > 3 && damage_a > .003 && damage_b > .003 && extra > .005 &&
        drift < .002 && repeat_error < .002 && max_depth < .055;
}

} // namespace

int main() {
    const bool ordinary = dimensions_and_load();
    std::array<Crash, 8> results{};
    const std::array speeds{5, 10, 20, 30, 40, 60, 80, 100};
    for (unsigned i = 0; i < speeds.size(); ++i) results[i] = impact(speeds[i]);
    const auto &minor = results[0], &severe = results[4], &extreme = results[7];
    const bool crash = minor.front < .025 && minor.fracture == 0 && severe.front > .015 &&
        severe.front > severe.cabin && extreme.front > severe.front && extreme.fracture > 0 &&
        std::max({minor.penetration, severe.penetration, extreme.penetration}) < .025;
    const bool shared = shared_meridian_impact();
    const bool off = off_axis();
    if (!ordinary || !crash || !shared || !off) std::cerr << "Meridian frame gate failed: " << (ordinary ? "" : "ordinary load ")
                                      << (crash ? "" : "crash calibration ") << (shared ? "" : "shared / repeat impact ") << (off ? "" : "off-axis") << '\n';
    return ordinary && crash && shared && off ? 0 : 1;
}
