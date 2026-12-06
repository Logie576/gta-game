#include "../physics/fixtures.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace roadframe;
using namespace roadframe::fixtures;

namespace {

constexpr double tick = 1.0 / 120;
unsigned failed = 0;
unsigned passed = 0;

void check(bool result, std::string_view assertion) {
    if (!result) throw std::runtime_error(std::string(assertion));
}

template <typename Test>
void run(std::string_view label, Test test) {
    try {
        test();
        std::cout << "PASS " << label << '\n';
        ++passed;
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << label << " (" << e.what() << ")\n";
        ++failed;
    }
}

World zero_gravity() {
    World world;
    world.settings.gravity = {};
    world.reserve(180, 1000, 500, 400);
    return world;
}

void advance(World &world, unsigned frames) {
    for (unsigned i = 0; i < frames; ++i) world.step(tick);
}

double loaded_beam(World &world, Index end, double force, unsigned frames = 120) {
    for (unsigned i = 0; i < frames; ++i) {
        world.apply_force(end, {force, 0, 0});
        world.step(tick);
    }
    return world.nodes()[end].position.x;
}

void axial(double sign) {
    auto world = zero_gravity();
    const Index body = world.add_body();
    const Index root = world.add_node(body, {}, 0);
    const Index end = world.add_node(body, {1, 0, 0}, 30);
    world.add_beam(root, end, reinforced_steel);
    const double force = sign * 110000;
    const double shift = loaded_beam(world, end, force) - 1;
    const double stiffness = force / shift;
    advance(world, 120);
    std::cout << "  displacement " << shift << " m, stiffness " << stiffness << " N/m\n";
    check(std::abs(stiffness / reinforced_steel.stiffness - 1) < .025, "incorrect axial stiffness");
    check(std::abs(world.nodes()[end].position.x - 1) < 1e-5, "elastic return");
    check(permanent(world) == 0, "elastic load changed reference");
}

void metal() {
    auto world = zero_gravity();
    const Index body = world.add_body();
    const Index root = world.add_node(body, {}, 0);
    const Index end = world.add_node(body, {1, 0, 0}, 30);
    world.add_beam(root, end, sheet_steel);
    const double force = -28000;
    const double before = force / (loaded_beam(world, end, force) - 1);
    advance(world, 60);
    const double yielded = loaded_beam(world, end, -210000, 36);
    advance(world, 1200);
    const double settled = world.nodes()[end].position.x;
    const double after = force / (loaded_beam(world, end, force) - settled);
    advance(world, 120);
    const double residual = norm(world.nodes()[end].velocity);
    std::cout << "  loaded " << yielded << " m, permanent " << 1 - settled
              << " m, stiffness retained " << after / before * 100 << "%, residual " << residual << " m/s\n";
    check(settled < .97 && settled > .50, "no controlled permanent shortening");
    check(std::abs(settled - world.beams()[0].rest) < 1e-5, "survivor did not settle at plastic rest");
    check(after / before > .96 && after / before < 1.04, "normal yield changed elastic stiffness");
    check(residual < .0005, "post-yield oscillation");
}

void weakened_and_failed() {
    auto world = zero_gravity();
    const Index body = world.add_body();
    const Index a = world.add_node(body, {}, 0);
    const Index b = world.add_node(body, {1, 0, 0}, 10);
    constexpr Material test_metal{1.0e6, 2000, .04, 0, .60, 4.0, .75};
    world.add_beam(a, b, test_metal);
    loaded_beam(world, b, 420000, 24);
    const double weakened = world.beams()[0].weakening;
    check(weakened > .01 && weakened <= .25 && !world.beams()[0].broken, "weakening stage was not independent");
    loaded_beam(world, b, 1e6, 12);
    check(world.beams()[0].broken && world.beams()[0].force == 0, "failed member still carries force");
    world.launch(body, {2, 0, 0});
    const double before = world.nodes()[b].position.x;
    advance(world, 120);
    check(std::abs(world.nodes()[b].position.x - before - 2) < 1e-5, "broken beam still transmitting force");
    std::cout << "  stiffness loss before fracture " << weakened * 100 << "%\n";
}

void bending_twist() {
    auto world = zero_gravity();
    const auto b = block(world, {{}, {2, .30, .45}, 4, 130, reinforced_steel, true, false});
    const Index tip = b.first + b.count - 4;
    constexpr double edge_load = 2000;
    for (unsigned i = 0; i < 240; ++i) {
        for (unsigned j = 0; j < 4; ++j) world.apply_force(tip + j, {0, -edge_load, 0});
        world.step(tick);
    }
    const double bend = -world.nodes()[tip].position.y;
    advance(world, 240);
    const double returned = std::abs(world.nodes()[tip].position.y);
    double twist = 0;
    for (unsigned i = 0; i < 240; ++i) {
        for (unsigned j = 0; j < 4; ++j)
            world.apply_force(tip + j, {0, (j & 2u) ? edge_load : -edge_load, 0});
        world.step(tick);
    }
    const Vec end = world.nodes()[tip + 2].position - world.nodes()[tip].position;
    twist = std::abs(std::atan2(end.y, end.z));
    std::cout << "  bend " << bend << " m, torsional angle " << twist * 180 / std::acos(-1) << " deg\n";
    check(bend > .001 && bend < .06 && returned < .001, "cantilever response outside envelope");
    check(twist > .0001 && twist < .035, "torsional stiffness outside envelope");
    check(permanent(world) == 0 && broken(world) == 0, "ordinary stress permanently damaged frame");
    check(world.volumes().size() == 24, "volumetric reinforcement missing");
}

void truss_and_box() {
    auto world = zero_gravity();
    auto wire = block(world, {{}, {1.8, .65, .8}, 3, 240, reinforced_steel, true, false, false});
    auto box = block(world, {{0, 2, 0}, {1.8, .65, .8}, 3, 240, reinforced_steel, true, false, true});
    for (unsigned k = 0; k < 240; ++k) {
        for (unsigned j = 1; j <= 4; ++j) {
            world.apply_force(wire.first + wire.count - j, {-30000, 8000, 0});
            world.apply_force(box.first + box.count - j, {-30000, 8000, 0});
        }
        world.step(tick);
    }
    const double a = 1.8 - world.nodes()[wire.first + wire.count - 1].position.x;
    const double b = 1.8 - world.nodes()[box.first + box.count - 1].position.x;
    check(a > .0001 && a < .025 && b > .0001 && b < a, "reinforcement did not improve loaded stiffness");
    check(permanent(world) == 0, "low-load truss or box yielded");
    std::cout << "  truss compression " << a << " m, reinforced " << b << " m\n";
}

void deformable_bend() {
    auto world = zero_gravity();
    const auto b = block(world, {{}, {1.5, .40, .40}, 3, 160, sheet_steel, true, false});
    const Index tip = b.first + b.count - 4;
    auto measure_loaded = [&](double load, unsigned frames) {
        for (unsigned i = 0; i < frames; ++i) {
            for (unsigned j = 0; j < 4; ++j) world.apply_force(tip + j, {0, -load / 4, 0});
            world.step(tick);
        }
        return world.nodes()[tip].position.y;
    };
    const double before = -12500 / measure_loaded(12500, 240);
    advance(world, 240);
    measure_loaded(185000, 36);
    advance(world, 1200);
    const double settled = world.nodes()[tip].position.y;
    double oscillation = 0;
    for (unsigned i = 0; i < 120; ++i) {
        world.step(tick);
        oscillation = std::max(oscillation, std::abs(world.nodes()[tip].position.y - settled));
    }
    const double after = -12500 / (measure_loaded(12500, 240) - settled);
    std::cout << "  permanent tip displacement " << settled << " m, local stiffness " << before << " → "
              << after << " N/m, post-settle excursion " << oscillation << " m\n";
    check(settled < -.015 && settled > -.8 && permanent(world) > .005, "bending did not set permanently");
    check(after / before > .65 && after / before < 1.4, "bent structure lost its reference stiffness");
    check(oscillation < .001 && broken(world) == 0, "surviving structure vibrates or failed");
}

void swept_plane_and_triangle() {
    auto world = zero_gravity();
    world.settings.substeps = 1;
    const auto fixed = world.add_body();
    const auto a = world.add_node(fixed, {0, -3, -3}, 0, 0);
    const auto b = world.add_node(fixed, {0, 3, -3}, 0, 0);
    const auto c = world.add_node(fixed, {0, 0, 3}, 0, 0);
    world.add_face({a, b, c}, .9);
    world.add_plane({0, 1, 0}, -4);
    const auto body = world.add_body();
    const auto projectile = world.add_node(body, {-2, .2, 0}, 32, .10);
    world.launch(body, {1400, 200, 0});
    world.step(tick);
    check(world.nodes()[projectile].position.x < -.0999, "passed completely through thin triangle");
    check(std::abs(world.nodes()[projectile].velocity.x) < .0001, "normal velocity survived CCD");
    check(norm(world.nodes()[projectile].velocity) < 1, "friction did not stop tangential slip");
    check(world.metrics.max_predicted_penetration > 8 && world.metrics.max_penetration < 1e-5, "penetration telemetry");

    const auto faller = world.add_body();
    const auto dropped = world.add_node(faller, {2, 5, 0}, 12, .1);
    world.launch(faller, {0, -1600, 0});
    world.step(tick);
    check(world.nodes()[dropped].position.y >= -3.900001, "fast plane crossing");
    std::cout << "  swept predicted depth " << world.metrics.max_predicted_penetration
              << " m, resolved depth " << world.metrics.max_penetration << " m\n";
}

void moving_surface() {
    auto world = zero_gravity();
    const auto fixed = world.add_body();
    const auto a = world.add_node(fixed, {-1, -2, -2}, 0, 0);
    const auto b = world.add_node(fixed, {-1, 2, -2}, 0, 0);
    const auto c = world.add_node(fixed, {-1, 0, 2}, 0, 0);
    world.add_face({a, b, c}, 0);
    const auto target = world.add_node(world.add_body(), {0, 0, 0}, 4, .075);
    world.kinematic_target(a, {1, -2, -2});
    world.kinematic_target(b, {1, 2, -2});
    world.kinematic_target(c, {1, 0, 2});
    world.step(tick);
    check(world.nodes()[target].position.x >= 1.0749 && world.nodes()[target].velocity.x >= 239,
          "moving face failed to sweep and push");
    check(world.metrics.max_penetration < .0001, "moving face penetration");
}

void two_deformables() {
    auto world = zero_gravity();
    const auto a = block(world, {{-2.80, 0, 0}, {1.5, .92, 1.28}, 4, 420, crumple_steel});
    const auto b = block(world, {{0, 0, .27}, {1.5, .92, 1.28}, 4, 560, crumple_steel});
    const std::size_t split = (world.beams().size()) / 2;
    world.launch(a.body, {27, 0, 0});
    const Vec expected = world.momentum();
    const double initial = world.kinetic_energy();
    double peak_energy = initial, penetration = 0, peak_solve = 0;
    for (unsigned k = 0; k < 240; ++k) {
        world.step(tick);
        peak_energy = std::max(peak_energy, world.kinetic_energy());
        penetration = std::max(penetration, world.metrics.max_penetration);
        peak_solve = std::max(peak_solve, world.metrics.step_us);
    }
    const double velocity_a = velocity(world, a).x, velocity_b = velocity(world, b).x;
    const double error = norm(world.momentum() - expected) / norm(expected);
    auto set = [&](std::size_t begin, std::size_t end) {
        double value = 0;
        for (std::size_t i = begin; i < end; ++i) {
            const auto &beam = world.beams()[i];
            value = std::max(value, std::abs(beam.rest / beam.original - 1));
        }
        return value;
    };
    const double yield_a = set(0, split), yield_b = set(split, world.beams().size());
    const Vec axis = world.nodes()[b.first + b.count - 4].position - world.nodes()[b.first].position;
    std::cout << "  final axial speeds " << velocity_a << " / " << velocity_b << " m/s, rest strain "
              << yield_a << " / " << yield_b << ", max depth " << penetration << " m, momentum error "
              << error << ", peak step " << peak_solve << " us\n";
    check(velocity_b > 4 && velocity_a < 20 && std::abs(axis.z) > .05, "missing two-way linear/angular response");
    check(error < .002, "momentum conservation");
    check(penetration < .035, "shared contact gross penetration");
    check(yield_a > .001 && yield_b > .001, "both deformables should yield");
    check(peak_energy < initial * 1.005 && world.kinetic_energy() < initial * .85, "numerical energy growth");
}

void benchmark() {
    auto world = zero_gravity();
    const auto a = block(world, {{-3, 0, 0}, {2.2, .9, 1.45}, 24, 1420, crumple_steel});
    block(world, {{0, 0, .19}, {2.2, .9, 1.45}, 24, 1420, crumple_steel});
    world.launch(a.body, {27, 0, 0});
    std::vector<double> timings;
    double broad = 0, narrow = 0, solve = 0;
    for (unsigned i = 0; i < 420; ++i) {
        world.step(tick);
        timings.push_back(world.metrics.step_us);
        broad += world.metrics.broadphase_us;
        narrow += world.metrics.narrowphase_us;
        solve += world.metrics.solve_us;
    }
    std::sort(timings.begin(), timings.end());
    std::cout << "nodes=" << world.nodes().size() << " beams=" << world.beams().size()
              << " tetrahedra=" << world.volumes().size() << " faces=" << world.faces().size()
              << " ticks=" << timings.size() << " median_us=" << timings[timings.size() / 2]
              << " p95_us=" << timings[static_cast<std::size_t>(timings.size() * .95)]
              << " peak_us=" << timings.back() << " avg_broad_us=" << broad / timings.size()
              << " avg_narrow_us=" << narrow / timings.size() << " avg_solve_us=" << solve / timings.size() << '\n';
}

} // namespace

int main(int argc, char **argv) {
    std::cout << std::setprecision(6);
    if (argc == 2 && std::string_view(argv[1]) == "--benchmark") {
        benchmark();
        return 0;
    }
    run("beam compression and elastic return", [] { axial(-1); });
    run("beam tension and elastic return", [] { axial(1); });
    run("plastic shortening and stiffness retention", metal);
    run("structural weakening and complete force release", weakened_and_failed);
    run("cantilever bending and structural twisting", bending_twist);
    run("triangulated truss and reinforced box", truss_and_box);
    run("permanent structural bending and post-yield rigidity", deformable_bend);
    run("continuous plane/triangle contacts and friction", swept_plane_and_triangle);
    run("moving kinematic triangle", moving_surface);
    run("two-way deformable impact and energy envelope", two_deformables);
    std::cout << passed << " passed, " << failed << " failed\n";
    return failed ? 1 : 0;
}
