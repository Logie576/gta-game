#include "meridian.hpp"

#include <algorithm>
#include <map>
#include <utility>

namespace roadframe {
namespace {

using Section = std::array<Index, 4>;

struct Station {
    double x, bottom, top, lower_width, upper_width, mass;
    MeridianRegion region;
};

class FrameBuilder {
public:
    FrameBuilder(World &w, Vec translation, Meridian &vehicle, double angle)
        : world(w), origin(translation), car(vehicle), c(std::cos(angle)), s(std::sin(angle)) {}

    Section section(Station s, bool collidable = true) {
        Section p{};
        for (unsigned i = 0; i < p.size(); ++i) {
            const bool upper = (i & 1u) != 0;
            const double sign = (i & 2u) ? 1 : -1;
            const double width = upper ? s.upper_width : s.lower_width;
            const double z = sign * width;
            const Vec location{c * s.x - this->s * z, upper ? s.top : s.bottom, this->s * s.x + c * z};
            p[i] = world.add_node(car.body, origin + location,
                                  s.mass / p.size(), collidable ? .035 : 0.0, static_cast<Index>(s.region));
        }
        return p;
    }

    void beam(Index a, Index b, Material material) {
        edge(a, b, material);
    }

    void cell(const Section &from, const Section &to, Material material, bool outer_surface = false) {
        constexpr std::array cells{
            std::array{0u, 1u, 3u, 7u}, std::array{0u, 1u, 5u, 7u}, std::array{0u, 2u, 3u, 7u},
            std::array{0u, 2u, 6u, 7u}, std::array{0u, 4u, 5u, 7u}, std::array{0u, 4u, 6u, 7u}};
        constexpr std::array sides{std::array{0u, 1u, 2u}, std::array{0u, 1u, 3u},
                                   std::array{0u, 2u, 3u}, std::array{1u, 2u, 3u}};
        auto corner = [&](unsigned v) { return (v & 1u) ? to[v >> 1u] : from[v >> 1u]; };
        for (const auto &members : cells) {
            const std::array n{corner(members[0]), corner(members[1]), corner(members[2]), corner(members[3])};
            std::array<Index, 6> support{};
            for (unsigned k = 0; k < support.size(); ++k)
                support[k] = edge(n[tet_edges[k][0]], n[tet_edges[k][1]], material);
            world.add_tetrahedron(n, support, material);
            if (outer_surface) {
                for (const auto &side : sides) {
                    std::array face{n[side[0]], n[side[1]], n[side[2]]};
                    std::sort(face.begin(), face.end());
                    ++skin[face];
                }
            }
        }
    }

    void finish() {
        for (const auto &[face, count] : skin)
            if (count == 1) world.add_face(face, .55);
    }

private:
    World &world;
    Vec origin;
    Meridian &car;
    double c, s;
    std::map<std::pair<Index, Index>, Index> beams;
    std::map<std::array<Index, 3>, unsigned> skin;

    Index edge(Index a, Index b, Material material) {
        auto [it, inserted] = beams.try_emplace(std::minmax(a, b), none);
        if (inserted) it->second = world.add_beam(a, b, material);
        return it->second;
    }
};

} // namespace

Meridian build_meridian(World &world, Vec origin, double yaw) {
    Meridian car;
    car.body = world.add_body();
    car.first = static_cast<Index>(world.nodes().size());
    car.first_beam = static_cast<Index>(world.beams().size());
    FrameBuilder frame(world, origin, car, yaw);
    // Positive X points forward. The lower widths follow the rails and the upper widths the sills.
    constexpr std::array<Station, 10> stations{{
        {-2.275, .27, .50, .68, .76, 22, MeridianRegion::rear_bumper},
        {-1.94,  .22, .60, .60, .78, 56, MeridianRegion::rear_crumple},
        {-1.36,  .22, .55, .62, .79, 111, MeridianRegion::rear_mounts},
        {-1.05,  .21, .66, .74, .84, 124, MeridianRegion::rear_bulkhead},
        {-.08,   .20, .56, .77, .88, 220, MeridianRegion::floor},
        { .82,   .21, .63, .74, .84, 142, MeridianRegion::front_bulkhead},
        { 1.36,  .23, .57, .61, .79, 123, MeridianRegion::front_mounts},
        { 1.78,  .25, .54, .53, .70, 56, MeridianRegion::front_crumple},
        { 2.05,  .27, .70, .58, .75, 42, MeridianRegion::radiator_support},
        { 2.275, .30, .54, .68, .78, 26, MeridianRegion::front_bumper}
    }};
    std::array<Section, stations.size()> floor{};
    for (unsigned i = 0; i < floor.size(); ++i) floor[i] = frame.section(stations[i]);
    constexpr Material end_rail{4.5e6, 10000, .024, 85, .55, .4, .58, .43};
    for (unsigned i = 1; i < floor.size(); ++i) {
        const bool end = i < 3 || i > 6;
        frame.cell(floor[i - 1], floor[i], end ? end_rail : reinforced_steel, true);
    }

    const Section c = frame.section({-1.01, .98, 1.30, .67, .57, 48, MeridianRegion::roof});
    const Section b = frame.section({-.13, 1.08, 1.40, .69, .61, 87, MeridianRegion::roof});
    const Section a = frame.section({.64, 1.01, 1.31, .66, .57, 51, MeridianRegion::roof});
    frame.cell(c, b, reinforced_steel, true);
    frame.cell(b, a, reinforced_steel, true);
    auto pillars = [&](const Section &low, const Section &high) {
        for (unsigned i : {0u, 2u}) {
            frame.beam(low[i], high[i], reinforced_steel);
            frame.beam(low[i + 1], high[i + 1], reinforced_steel);
            frame.beam(low[i], high[i + 1], reinforced_steel);
            frame.beam(low[i + 1], high[i], reinforced_steel);
        }
        frame.beam(low[1], high[2], reinforced_steel);
        frame.beam(low[3], high[0], reinforced_steel);
    };
    pillars(floor[3], c);
    pillars(floor[4], b);
    pillars(floor[5], a);
    for (unsigned i : {0u, 2u}) {
        frame.beam(c[i], floor[4][i + 1], reinforced_steel);
        frame.beam(b[i], floor[3][i + 1], reinforced_steel);
        frame.beam(b[i], floor[5][i + 1], reinforced_steel);
        frame.beam(a[i], floor[4][i + 1], reinforced_steel);
        frame.beam(floor[3][i + 1], floor[5][i + 1], reinforced_steel);
    }

    const Section tunnel_rear = frame.section({-.92, .33, .48, .16, .12, 27, MeridianRegion::tunnel}, false);
    const Section tunnel_front = frame.section({.75, .32, .53, .22, .17, 31, MeridianRegion::tunnel}, false);
    frame.cell(tunnel_rear, tunnel_front, reinforced_steel);
    for (unsigned i = 0; i < 4; ++i) {
        frame.beam(tunnel_rear[i], floor[3][i], reinforced_steel);
        frame.beam(tunnel_front[i], floor[5][i], reinforced_steel);
        frame.beam(tunnel_front[i], floor[4][i], reinforced_steel);
    }

    // Concentrated powertrain masses are triangulated clusters carried by mount links.
    const Section motor_rear = frame.section({1.04, .37, .81, .25, .20, 97, MeridianRegion::engine}, false);
    const Section motor_front = frame.section({1.60, .37, .81, .25, .20, 97, MeridianRegion::engine}, false);
    const Section gearbox = frame.section({.37, .29, .49, .17, .13, 42, MeridianRegion::transmission}, false);
    frame.cell(motor_rear, motor_front, reinforced_steel);
    frame.cell(gearbox, motor_rear, reinforced_steel);
    for (unsigned i = 0; i < 4; ++i) {
        frame.beam(motor_rear[i], floor[5][i], plastic);
        frame.beam(motor_front[i], floor[6][i], plastic);
        frame.beam(gearbox[i], tunnel_front[i], plastic);
    }

    const Section cooling_frame = frame.section({1.99, .31, .67, .57, .55, 18, MeridianRegion::radiator_core}, false);
    for (unsigned i = 0; i < 4; ++i) {
        frame.beam(cooling_frame[i], floor[8][i], radiator);
        frame.beam(cooling_frame[i], floor[7][i], radiator);
    }
    frame.beam(cooling_frame[0], cooling_frame[3], radiator);
    frame.beam(cooling_frame[1], cooling_frame[2], radiator);
    frame.finish();

    car.suspension_mounts = {floor[6][1], floor[6][3], floor[2][1], floor[2][3]};
    car.lower_mounts = {floor[6][0], floor[6][2], floor[2][0], floor[2][2]};
    car.sill_anchors = {floor[5][0], floor[5][2], floor[3][0], floor[3][2]};
    car.radiator_anchors = cooling_frame;
    car.count = static_cast<Index>(world.nodes().size()) - car.first;
    car.beam_count = static_cast<Index>(world.beams().size()) - car.first_beam;
    return car;
}

Vec meridian_center(const World &world, const Meridian &car) {
    Vec weighted;
    for (Index i = car.first; i < car.first + car.count; ++i)
        weighted += world.nodes()[i].position * world.nodes()[i].mass;
    return weighted / Meridian::mass;
}

Vec meridian_velocity(const World &world, const Meridian &car) {
    Vec weighted;
    for (Index i = car.first; i < car.first + car.count; ++i)
        weighted += world.nodes()[i].velocity * world.nodes()[i].mass;
    return weighted / Meridian::mass;
}

} // namespace roadframe
