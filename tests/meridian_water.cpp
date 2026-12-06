#include "../sandbox/water.hpp"

#include <cmath>
#include <iostream>

using namespace roadframe;

int main() {
    constexpr double step = 1.0 / 120;
    World world;
    world.reserve(160, 420, 180, 170);
    add_pool_collision(world);
    const auto car = build_meridian(world, {9.5, .16, 0});
    MeridianDrive drive(world, car);
    WaterState water;
    world.launch(car.body, {10, 0, 0});
    drive.seed_rolling(10);
    double first_lock = -1, initially_wet = -1, first_flood = 0, peak_up = 0;
    for (unsigned i = 0; i < 120 * 24; ++i) {
        water.apply(world, car, step);
        if (water.submersion > .03 && initially_wet < 0) initially_wet = i * step;
        if (water.hydrolocked && first_lock < 0) {
            first_lock = i * step;
            first_flood = water.flooded;
        }
        drive.submerged = water.hydrolocked;
        drive.apply(world, {}, step, pool_ground);
        world.step(step);
        peak_up = std::max(peak_up, meridian_velocity(world, car).y);
    }
    const Vec position = meridian_center(world, car);
    const double final_speed = norm(meridian_velocity(world, car));
    std::cout << "entry_s=" << initially_wet << " hydrolock_s=" << first_lock
              << " hydrolock_flood=" << first_flood << " final_flood=" << water.flooded
              << " peak_buoyancy_n=" << water.peak_buoyancy << " upward_response_m_s=" << peak_up
              << " final_center_y_m=" << position.y << " final_speed_m_s=" << final_speed
              << " engine_power_factor=" << drive.state.engine_output << '\n';
    const bool pass = initially_wet >= 0 && first_lock > initially_wet + .4 && first_flood < .80 &&
        water.flooded > .95 && water.peak_buoyancy > 11000 && peak_up > .15 &&
        position.y < -1.9 && position.y > -3.2 && final_speed < .2 && drive.state.engine_output == 0;
    if (!pass) std::cerr << "Basin buoyancy, flooding or sink gate failed\n";
    return pass ? 0 : 1;
}
