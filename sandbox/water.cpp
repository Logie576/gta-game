#include "water.hpp"

#include <algorithm>

namespace roadframe {

GroundHit pool_ground(Vec mount, void *) {
    const auto next = std::upper_bound(pool_profile.begin(), pool_profile.end(), mount.x,
        [](double x, const RoadStation &s) { return x < s.x; });
    if (next == pool_profile.begin() || next == pool_profile.end() || std::abs(mount.z) > 16)
        return {{mount.x, 0, mount.z}, {0, 1, 0}, Terrain::asphalt, false};
    const auto &a = *(next - 1), &b = *next;
    const double gradient = (b.height - a.height) / (b.x - a.x);
    const Vec normal{-gradient, 1, 0};
    return {{mount.x, a.height + (mount.x - a.x) * gradient, mount.z}, normal / norm(normal), Terrain::wet};
}

void add_pool_collision(World &world) {
    const Index basin = world.add_body();
    for (const auto &s : pool_profile) {
        const Index left = world.add_node(basin, {s.x, s.height, -16}, 0, 0);
        const Index right = world.add_node(basin, {s.x, s.height, 16}, 0, 0);
        if (s.x == pool_profile.front().x) continue;
        world.add_face({left - 2, right - 2, left}, .46);
        world.add_face({left, right - 2, right}, .46);
    }
}

void WaterState::apply(World &world, const Meridian &car, double dt) {
    constexpr double displaced_volume = 2.65;
    constexpr double density = 996;
    const auto &nodes = world.nodes();
    auto depth = [&](Vec point) {
        return point.x > water_start && point.x < water_end && std::abs(point.z) < 16
            ? water_level - point.y : -2.0;
    };
    submersion = 0;
    double buoyancy = 0;
    double cabin_depth = 0;
    for (Index i = car.first; i < car.first + car.count; ++i) {
        const auto &n = nodes[i];
        const auto region = static_cast<MeridianRegion>(n.region);
        const double d = depth(n.position);
        const double wet = std::clamp((d + .13) / .46, 0.0, 1.0);
        const double portion = n.mass / Meridian::mass;
        submersion += wet * portion;
        if (region == MeridianRegion::floor || region == MeridianRegion::front_bulkhead)
            cabin_depth = std::max(cabin_depth, d);
        if (wet <= 0) continue;
        const double volume = displaced_volume * portion * (1 - .81 * flooded);
        const double force = density * 9.81 * volume * wet;
        buoyancy += force;
        const double speed = norm(n.velocity);
        const double resistance = wet * portion * (650 + 530 * speed);
        world.apply_force(i, Vec{0, force, 0} - n.velocity * resistance);
    }
    const auto &intake = nodes[car.radiator_anchors[3]];
    if (depth(intake.position) > .10) intake_exposure += dt;
    else intake_exposure = std::max(0.0, intake_exposure - dt * .5);
    if (intake_exposure > .43) hydrolocked = true;
    if (cabin_depth > .025 && submersion > .26)
        flooded += (1 - flooded) * std::clamp(cabin_depth * 1.45, .045, .7) * dt;
    peak_buoyancy = std::max(peak_buoyancy, buoyancy);
}

} // namespace roadframe
