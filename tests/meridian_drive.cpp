#include "../vehicles/drivetrain.hpp"
#include "../sandbox/proving_ground.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

using namespace roadframe;

namespace {

constexpr double dt = 1.0 / 120;
constexpr double mps_per_mph = .44704;

struct Track {
    World world;
    GroundQuery ground;
    Meridian chassis;
    MeridianDrive drive;

    explicit Track(GroundQuery terrain = level_ground) : ground(terrain), chassis(build()), drive(world, chassis) {
        for (int i = 0; i < 240; ++i) step({});
    }

    Meridian build() {
        world.reserve(100, 420, 180, 160);
        if (ground == ride_ground) add_ride_collision(world);
        else world.add_plane({0, 1, 0}, 0, .56);
        return build_meridian(world);
    }

    void step(DriveInput input) {
        drive.apply(world, input, dt, ground);
        world.step(dt);
    }

    double speed() const { return norm(meridian_velocity(world, chassis)); }

    void rolling(double mph) {
        world.launch(chassis.body, {mph * mps_per_mph, 0, 0});
        drive.seed_rolling(mph * mps_per_mph);
    }
};

bool acceleration_braking() {
    Track track;
    double sprint = 0;
    for (int i = 1; i <= 120 * 58; ++i) {
        track.step({1, 0, 0});
        if (sprint == 0 && track.speed() >= 60 * mps_per_mph) sprint = i * dt;
    }
    const double terminal = track.speed() / mps_per_mph;
    const auto terminal_rpm = track.drive.state.rpm;
    const auto terminal_gear = track.drive.state.gear;
    const auto terminal_slip = track.drive.state.wheels[2].longitudinal_slip;
    track.rolling(60);
    const Vec start = meridian_center(track.world, track.chassis);
    unsigned wheels = 0;
    for (int i = 0; i < 120 * 5; ++i) {
        track.step({0, 1, 0});
        wheels = std::max(wheels, static_cast<unsigned>(std::count_if(track.drive.state.wheels.begin(),
            track.drive.state.wheels.end(), [](const WheelState &w) { return w.grounded; })));
        if (track.speed() < .5) break;
    }
    const double distance = norm(meridian_center(track.world, track.chassis) - start);
    std::cout << "0–60 s=" << sprint << " terminal_mph=" << terminal << " brake_m=" << distance
              << " terminal_rpm=" << terminal_rpm << " terminal_gear=" << terminal_gear
              << " terminal_slip=" << terminal_slip << " stopped_mph=" << track.speed() / mps_per_mph << " grounded=" << wheels << '\n';
    return sprint > 6.1 && sprint < 9.9 && terminal > 132 && terminal < 148 &&
        distance > 28 && distance < 51 && track.speed() < 2 && wheels == 4;
}

bool handling() {
    Track tight;
    for (int i = 0; i < 240; ++i) tight.step({1, 0, 1});
    const double lock_speed = tight.speed() / mps_per_mph;
    const double upright = tight.drive.state.up.y;
    Track lane;
    lane.rolling(75);
    const Vec origin = meridian_center(lane.world, lane.chassis);
    double peak_yaw = 0, min_up = 1;
    for (unsigned i = 0; i < 420; ++i) {
        const double steer = i < 92 ? .20 : (i < 184 ? -.20 : 0);
        lane.step({.25, 0, steer});
        peak_yaw = std::max(peak_yaw, std::abs(lane.drive.state.yaw_rate));
        min_up = std::min(min_up, lane.drive.state.up.y);
    }
    const Vec offset = meridian_center(lane.world, lane.chassis) - origin;
    const double exit = lane.speed() / mps_per_mph;
    std::cout << "full_lock_2s_mph=" << lock_speed << " full_lock_up_y=" << upright
              << " lane_change_m=" << offset.z << " lane_exit_mph=" << exit
              << " lane_peak_yaw_rad_s=" << peak_yaw << " lane_min_up_y=" << min_up << '\n';
    return lock_speed > 13 && upright > .90 && offset.z > .8 && offset.z < 5.5 &&
        exit > 67 && peak_yaw < .55 && min_up > .94;
}

bool corner_and_ride() {
    Track circle;
    circle.rolling(25);
    double max_slip = 0;
    for (int i = 0; i < 120 * 3; ++i) {
        circle.step({.16, 0, .65});
        for (const auto &wheel : circle.drive.state.wheels)
            max_slip = std::max(max_slip, std::abs(wheel.lateral_slip));
    }
    const double angle = std::atan2(circle.drive.state.forward.z, circle.drive.state.forward.x) * 180 / std::acos(-1.0);

    Track ride(ride_ground);
    ride.rolling(26);
    unsigned airborne = 0, rough_wheels = 0;
    unsigned largest_unloaded = 0;
    double min_up = 1, max_compression = 0;
    for (unsigned i = 0; i < 120 * 13; ++i) {
        ride.step({.28, 0, 0});
        const double x = meridian_center(ride.world, ride.chassis).x;
        unsigned unloaded = 0;
        for (const auto &wheel : ride.drive.state.wheels) {
            if (!wheel.grounded) ++unloaded;
            max_compression = std::max(max_compression, wheel.compression);
        }
        if (x > 6 && x < 36) {
            rough_wheels = std::max(rough_wheels, unloaded);
        }
        if (unloaded == 4) ++airborne;
        largest_unloaded = std::max(largest_unloaded, unloaded);
        min_up = std::min(min_up, ride.drive.state.up.y);
    }
    const Vec finish = meridian_center(ride.world, ride.chassis);
    const double settled_speed = ride.speed() / mps_per_mph;
    std::cout << "corner_angle_deg=" << angle << " peak_tyre_slip_rad=" << max_slip
              << " ride_finish_x=" << finish.x << " ride_finish_mph=" << settled_speed
              << " unloaded_in_rough_section=" << rough_wheels << " airborne_ticks=" << airborne
              << " max_unloaded=" << largest_unloaded << " max_compression_m=" << max_compression
              << " ride_min_up_y=" << min_up << '\n';
    return angle > 55 && angle < 130 && max_slip < .25 &&
        finish.x > 110 && airborne > 0 && max_compression >= .185 && min_up > .86;
}

bool slalom_and_drift() {
    Track slalom;
    slalom.rolling(45);
    double high = 0, low = 0, yaw = 0, uplift = 1;
    const Vec start = meridian_center(slalom.world, slalom.chassis);
    for (unsigned i = 0; i < 720; ++i) {
        const double steer = .37 * std::cos(i * dt * 2 * std::acos(-1.0) / 2.0);
        slalom.step({.25, 0, steer});
        const double lateral = meridian_center(slalom.world, slalom.chassis).z - start.z;
        high = std::max(high, lateral);
        low = std::min(low, lateral);
        yaw = std::max(yaw, std::abs(slalom.drive.state.yaw_rate));
        uplift = std::min(uplift, slalom.drive.state.up.y);
    }

    auto sideslip = [](const Track &track) {
        const Vec velocity = meridian_velocity(track.world, track.chassis);
        const Vec forward = track.drive.state.forward;
        return std::atan2(dot(velocity, cross(forward, Vec{0, 1, 0})),
                          std::max(1.0, dot(velocity, forward)));
    };
    Track drift;
    drift.rolling(38);
    double slip = 0, end = 0;
    for (unsigned i = 0; i < 435; ++i) {
        const double measured = sideslip(drift);
        if (i < 42) drift.step({.23, 0, .84});
        else if (i < 66) drift.step({.40, 0, .72, true});
        else {
            const double counter = std::clamp(measured * 5.0 - drift.drive.state.yaw_rate * .36, -.65, .65);
            drift.step({.30, 0, counter});
        }
        slip = std::max(slip, std::abs(sideslip(drift)));
    }
    end = std::abs(sideslip(drift));
    std::cout << "slalom_lateral_range_m=" << high - low << " peak_yaw_rad_s=" << yaw
              << " slalom_min_up_y=" << uplift << " drift_peak_sideslip_deg=" << slip * 180 / std::acos(-1.0)
              << " drift_settled_sideslip_deg=" << end * 180 / std::acos(-1.0) << '\n';
    return high - low > .75 && high - low < 14 && yaw > .08 && yaw < .72 && uplift > .92 &&
        slip > .16 && slip < .75 && end < .10;
}

} // namespace

int main() {
    const bool straight = acceleration_braking();
    const bool steering = handling();
    const bool ride = corner_and_ride();
    const bool drift = slalom_and_drift();
    if (!straight || !steering || !ride || !drift) std::cerr << "Meridian driving gate failed: "
        << (straight ? "" : "acceleration/braking ") << (steering ? "" : "steering ") << (ride ? "" : "corner/ride ") << (drift ? "" : "slalom/drift") << '\n';
    return straight && steering && ride && drift ? 0 : 1;
}
