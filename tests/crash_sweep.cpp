#include "../physics/fixtures.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>

using namespace roadframe;
using namespace roadframe::fixtures;

namespace {

Vec section_center(const World &world, Index first) {
    Vec sum;
    for (Index i = first; i < first + 4; ++i) sum += world.nodes()[i].position;
    return sum / 4;
}

constexpr double tick = 1.0 / 120;
constexpr double mph_to_mps = .44704;
constexpr unsigned settle_ticks = 1200;

struct Summary {
    double requested{}, impact{}, final{}, peak_depth{}, compression{}, permanent{};
    double speed_away{}, energy0{}, final_energy{}, plastic{}, damping{}, friction{}, fracture{};
    double peak_us{}, residual{}, net_energy_change{}, max_energy_gain{};
    unsigned failures{}, contacts{};
};

Summary frontal(double mph) {
    World world;
    world.reserve(80, 360, 180, 170);
    world.settings.gravity = {};
    const auto sled = block(world, {{-3.82, 0, 0}, {3.5, .83, 1.4}, 9, 920, crumple_steel,
                                    false, true, true, .045});
    world.add_plane({-1, 0, 0}, 0, 0);
    world.launch(sled.body, {mph * mph_to_mps, 0, 0});
    Summary r;
    r.requested = mph;
    r.energy0 = world.kinetic_energy();
    unsigned hit_frame = 0;
    double peak_energy = r.energy0;
    for (unsigned n = 1; n <= settle_ticks + 120; ++n) {
        const double speed_before = velocity(world, sled).x;
        world.step(tick);
        const Metrics &m = world.metrics;
        const double speed_after = velocity(world, sled).x;
        if (m.contacts > 0 && hit_frame == 0) {
            hit_frame = n;
            r.impact = speed_before / mph_to_mps;
        }
        for (const auto &node : world.nodes())
            r.peak_depth = std::max({r.peak_depth, m.max_penetration, node.position.x + node.radius});
        const Vec axis = section_center(world, sled.first + sled.count - 4) - section_center(world, sled.first);
        r.compression = std::max(r.compression, 3.5 - norm(axis));
        r.speed_away = std::max(r.speed_away, -speed_after / mph_to_mps);
        r.peak_us = std::max(r.peak_us, m.step_us);
        r.plastic += m.plastic_work;
        r.damping += m.damping_work;
        r.friction += m.friction_work;
        r.fracture += m.failure_work;
        r.contacts = std::max(r.contacts, m.contacts);
        peak_energy = std::max(peak_energy, world.kinetic_energy() + world.elastic_energy());
        if (hit_frame && n - hit_frame >= settle_ticks) break;
    }
    r.final = velocity(world, sled).x / mph_to_mps;
    // Local length rate excludes rigid translation and rotation.
    for (const auto &beam : world.beams()) {
        if (beam.broken) continue;
        const auto &a = world.nodes()[beam.a];
        const auto &b = world.nodes()[beam.b];
        const Vec delta = b.position - a.position;
        if (norm(delta) > 1e-8)
            r.residual = std::max(r.residual, std::abs(dot(b.velocity - a.velocity, delta / norm(delta))));
    }
    r.permanent = permanent(world);
    r.failures = broken(world);
    r.final_energy = world.kinetic_energy() + world.elastic_energy();
    r.net_energy_change = r.final_energy - r.energy0;
    r.max_energy_gain = peak_energy - r.energy0;
    return r;
}

} // namespace

int main(int argc, char **argv) {
    const bool strict = argc == 2 && std::string_view(argv[1]) == "--strict";
    constexpr std::array speeds{5, 10, 20, 30, 40, 60, 80, 100};
    std::cout << "requested_mph,impact_mph,final_axial_mph,max_depth_m,max_axial_compression_m,"
                 "max_permanent_strain,broken_beams,peak_rebound_mph,initial_j,final_j,plastic_j,damping_j,"
                 "friction_j,failure_j,net_mechanical_change_j,peak_mechanical_gain_j,settled_beam_length_rate_m_s,peak_tick_us\n";
    std::cout << std::setprecision(9);
    double previous_damage = 0;
    bool accepted = true;
    for (int speed : speeds) {
        const Summary r = frontal(speed);
        std::cout << r.requested << ',' << r.impact << ',' << r.final << ',' << r.peak_depth << ','
                  << r.compression << ',' << r.permanent << ',' << r.failures << ',' << r.speed_away << ','
                  << r.energy0 << ',' << r.final_energy << ',' << r.plastic << ',' << r.damping << ','
                  << r.friction << ',' << r.fracture << ',' << r.net_energy_change << ',' << r.max_energy_gain
                  << ',' << r.residual << ',' << r.peak_us << '\n';
        const bool essentials = std::abs(r.impact - speed) < .1 && r.peak_depth < .025 &&
            r.max_energy_gain < r.energy0 * .01 && r.residual < .025;
        const bool calibration = !(speed <= 10 && (r.failures || r.permanent > .035)) &&
            !(speed == 100 && (r.compression < .16 || r.permanent < .075)) &&
            !(speed >= 20 && r.speed_away > .45 * speed) && r.permanent + .01 >= previous_damage;
        if (!essentials || !calibration) {
            std::cerr << speed << " mph: " << (essentials ? "contact and settling pass" : "contact or settling failed")
                      << "; " << (calibration ? "calibration passes" : "calibration failed") << '\n';
            accepted = false;
        }
        previous_damage = r.permanent;
    }
    if (accepted) std::cerr << "Frontal specimen sweep passed at all eight speeds\n";
    return strict && !accepted ? 1 : 0;
}
