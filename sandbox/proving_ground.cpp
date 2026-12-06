#include "proving_ground.hpp"

#include <algorithm>

namespace roadframe {

GroundHit ride_ground(Vec mount, void *) {
    const auto next = std::upper_bound(ride_profile.begin(), ride_profile.end(), mount.x,
        [](double x, const RoadStation &s) { return x < s.x; });
    if (next == ride_profile.begin() || next == ride_profile.end() || std::abs(mount.z) > 16)
        return {{mount.x, 0, mount.z}, {0, 1, 0}, Terrain::asphalt, false};
    const auto &a = *(next - 1), &b = *next;
    const double gradient = (b.height - a.height) / (b.x - a.x);
    const double height = a.height + (mount.x - a.x) * gradient;
    const Vec normal{-gradient, 1, 0};
    return {{mount.x, height, mount.z}, normal / norm(normal), a.terrain};
}

void add_ride_collision(World &world) {
    const Index road = world.add_body();
    for (const auto &s : ride_profile) {
        const Index left = world.add_node(road, {s.x, s.height, -16}, 0, 0);
        const Index right = world.add_node(road, {s.x, s.height, 16}, 0, 0);
        if (s.x == ride_profile.front().x) continue;
        world.add_face({left - 2, right - 2, left}, .63);
        world.add_face({left, right - 2, right}, .63);
    }
}

} // namespace roadframe
