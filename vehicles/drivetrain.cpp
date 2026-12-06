#include "drivetrain.hpp"

#include <algorithm>

namespace roadframe {
namespace {

constexpr std::array ratios{3.72, 2.03, 1.45, 1.06, .82};
constexpr double final_drive = 3.54;
constexpr double efficiency = .885;
constexpr double rolling_inertia = 1.65;
constexpr double rest_length = .35;
constexpr double maximum_compression = .245;
constexpr double rad_per_second_to_rpm = 60 / (2 * std::acos(-1.0));

Vec normalized(Vec vector, Vec fallback) {
    const double length = norm(vector);
    return length > 1e-9 ? vector / length : fallback;
}

Vec midpoint(Vec a, Vec b) { return (a + b) * .5; }

double grip(Terrain terrain) {
    switch (terrain) {
        case Terrain::asphalt: return 1.14;
        case Terrain::wet: return .65;
        case Terrain::gravel: return .55;
        case Terrain::dirt: return .68;
    }
    return 1;
}

double motor_torque(double rpm) {
    constexpr std::array points{
        std::array{825.0, 135.0}, std::array{1800.0, 194.0}, std::array{2800.0, 230.0},
        std::array{3900.0, 245.0}, std::array{4900.0, 239.0}, std::array{6100.0, 220.6},
        std::array{6500.0, 194.0}, std::array{6780.0, 0.0}
    };
    for (unsigned i = 1; i < points.size(); ++i) {
        if (rpm <= points[i][0]) {
            const auto &a = points[i - 1], &b = points[i];
            return std::lerp(a[1], b[1], std::clamp((rpm - a[0]) / (b[0] - a[0]), 0.0, 1.0));
        }
    }
    return 0;
}

double wheel_steering(double center, unsigned i) {
    if (i >= 2 || std::abs(center) < 1e-7) return 0;
    const double turning_radius = Meridian::wheelbase / std::tan(std::abs(center));
    const bool inside = (center > 0 && i == 1) || (center < 0 && i == 0);
    const double wheel_path = turning_radius + (inside ? -.79 : .79);
    return std::copysign(std::atan(Meridian::wheelbase / wheel_path), center);
}

struct WheelSample {
    GroundHit hit;
    Vec velocity;
    double compression{}, normal_load{};
    bool grounded{};
};

} // namespace

GroundHit level_ground(Vec mount, void *) { return {{mount.x, 0, mount.z}}; }

MeridianDrive::MeridianDrive(const World &world, Meridian car) : car_(car) {
    for (unsigned i = 0; i < mount_span_.size(); ++i) {
        const Index lower = car.lower_mounts[i], upper = car.suspension_mounts[i];
        const auto &beams = world.beams();
        auto original = std::find_if(beams.begin() + car.first_beam, beams.begin() + car.first_beam + car.beam_count,
            [&](const Beam &b) { return (b.a == lower && b.b == upper) || (b.a == upper && b.b == lower); });
        mount_span_[i] = original != beams.begin() + car.first_beam + car.beam_count ? original->original :
            norm(world.nodes()[lower].position - world.nodes()[upper].position);
    }
    for (Index i = car.first_beam; i < car.first_beam + car.beam_count; ++i) {
        const auto &b = world.beams()[i];
        const auto a = static_cast<MeridianRegion>(world.nodes()[b.a].region);
        const auto z = static_cast<MeridianRegion>(world.nodes()[b.b].region);
        if ((a == MeridianRegion::engine) != (z == MeridianRegion::engine)) engine_mount_links_.push_back(i);
        if ((a == MeridianRegion::radiator_core) != (z == MeridianRegion::radiator_core)) cooling_links_.push_back(i);
    }
}

void MeridianDrive::seed_rolling(double speed) {
    for (auto &wheel : state.wheels) wheel.omega = speed / wheel_radius;
    state.gear = speed > 52 ? 5 : (speed > 35 ? 4 : (speed > 23 ? 3 : (speed > 12 ? 2 : 1)));
}

void MeridianDrive::apply(World &world, DriveInput input, double dt, GroundQuery ground, void *context) {
    const auto &nodes = world.nodes();
    const auto &mount = car_.suspension_mounts;
    const Vec front = midpoint(nodes[mount[0]].position, nodes[mount[1]].position);
    const Vec rear = midpoint(nodes[mount[2]].position, nodes[mount[3]].position);
    const Vec right = midpoint(nodes[mount[1]].position, nodes[mount[3]].position) -
                      midpoint(nodes[mount[0]].position, nodes[mount[2]].position);
    const Vec previous = state.forward;
    state.forward = normalized(front - rear, {1, 0, 0});
    state.up = normalized(cross(right, state.forward), {0, 1, 0});
    state.yaw_rate = dot(cross(state.forward, previous), state.up) / dt;
    const Vec center_velocity = meridian_velocity(world, car_);
    state.forward_speed = dot(center_velocity, state.forward);
    const double speed = std::abs(state.forward_speed);
    const double limit = .069 + .455 / (1 + (speed / 12.5) * (speed / 12.5));
    const double command = std::clamp(input.steering, -1.0, 1.0) * limit;
    state.steer += (command - state.steer) * -std::expm1(-dt * 12);

    std::array<WheelSample, 4> samples{};
    for (unsigned i = 0; i < samples.size(); ++i) {
        auto &sample = samples[i];
        const auto &top = nodes[mount[i]];
        const auto &lower = nodes[car_.lower_mounts[i]];
        sample.hit = ground(top.position, context);
        sample.velocity = top.velocity;
        const double spacing = dot(top.position - sample.hit.point, sample.hit.normal);
        sample.compression = rest_length + wheel_radius - spacing;
        const bool aligned = std::abs(norm(top.position - lower.position) - mount_span_[i]) < .135;
        sample.grounded = sample.hit.found && dot(state.up, sample.hit.normal) > .22 &&
            sample.compression > 0 && spacing > 0 && aligned;
        if (!sample.grounded) continue;
        const double approach = -dot(sample.velocity, sample.hit.normal);
        const double spring = (i < 2 ? 29500 : 27500) * sample.compression;
        const double damper = approach * (approach >= 0 ? 2400 : 3550);
        const double bump = std::max(0.0, sample.compression - maximum_compression);
        sample.normal_load = std::clamp(spring + damper + 4.4e6 * bump * bump, 0.0, 63000.0);
    }
    for (unsigned i : {0u, 2u}) {
        if (!(samples[i].grounded && samples[i + 1].grounded)) continue;
        const double roll = (samples[i].compression - samples[i + 1].compression) * (i == 0 ? 7900 : 5600);
        samples[i].normal_load = std::max(0.0, samples[i].normal_load + roll);
        samples[i + 1].normal_load = std::max(0.0, samples[i + 1].normal_load - roll);
    }

    auto integrity = [&](const std::vector<Index> &links) {
        double result = 0;
        for (Index i : links) {
            const auto &b = world.beams()[i];
            if (!b.broken) result += std::clamp(1 - 3.5 * b.plastic_path, 0.0, 1.0);
        }
        return links.empty() ? 1.0 : result / links.size();
    };
    const double throttle = std::clamp(input.accelerator, 0.0, 1.0);
    const double mount_integrity = integrity(engine_mount_links_);
    state.cooling = integrity(cooling_links_);
    state.coolant_c += dt * ((2.03 * throttle + .18) -
        (state.coolant_c - 72) * (.039 + .0011 * speed) * state.cooling);
    state.coolant_c = std::clamp(state.coolant_c, 72.0, 138.0);
    const double thermal = std::clamp(1 - (state.coolant_c - 108) / 24, 0.0, 1.0);
    state.engine_output = submerged ? 0 : std::clamp((mount_integrity - .24) / .70, 0.0, 1.0) * thermal;
    const double brake = std::clamp(input.brake, 0.0, 1.0);
    const double rear_rpm = std::abs((state.wheels[2].omega + state.wheels[3].omega) * .5) *
        final_drive * rad_per_second_to_rpm;
    shift_timer_ = std::max(0.0, shift_timer_ - dt);
    int shift = input.shift;
    if (state.automatic && shift_timer_ == 0 && shift == 0) {
        const double coupled = rear_rpm * ratios[state.gear - 1];
        if (state.gear < 5 && coupled > (throttle > .7 ? 6280 : 4070)) shift = 1;
        else if (state.gear > 1 && rear_rpm * ratios[state.gear - 2] < (throttle > .55 ? 4960 : 2830)) shift = -1;
    }
    if (shift != 0) {
        const int desired = std::clamp(state.gear + shift, 1, 5);
        if (desired != state.gear) {
            state.gear = desired;
            shift_timer_ = .18;
        }
    }

    state.reversing = input.reverse;
    const double ratio = (state.reversing ? 3.44 : ratios[state.gear - 1]) * final_drive;
    const double launch_rpm = 825 + 2450 * throttle * (1 - std::clamp(speed / 11, 0.0, 1.0));
    const double rpm_target = std::clamp(std::max(launch_rpm, rear_rpm * (state.reversing ? 3.44 : ratios[state.gear - 1])), 825.0, 6780.0);
    state.rpm += ((submerged ? 0.0 : rpm_target) - state.rpm) * -std::expm1(-dt * 16);
    const double engaged = std::clamp(1 - shift_timer_ / .18, 0.0, 1.0);
    const double engine_drag = std::clamp(speed / 6, 0.0, 1.0) * (13 + .005 * state.rpm);
    const double axle = (motor_torque(state.rpm) * throttle * state.engine_output - engine_drag * (1 - throttle)) *
        ratio * efficiency * engaged * (state.reversing ? -1 : 1);

    for (unsigned i = 0; i < samples.size(); ++i) {
        auto &wheel = state.wheels[i];
        const auto &sample = samples[i];
        wheel.contact_point = sample.hit.point;
        wheel.grounded = sample.grounded;
        wheel.compression = std::clamp(sample.compression, 0.0, maximum_compression);
        wheel.load = sample.normal_load;
        wheel.steer = wheel_steering(state.steer, i);
        wheel.longitudinal_slip = wheel.lateral_slip = 0;

        double torque = i >= 2 ? axle * .5 : 0;
        const double brake_torque = brake * (i < 2 ? 2000 : 1230) +
            (i >= 2 && input.handbrake ? 2100 : 0);
        if (sample.grounded && wheel.load > 0) {
            const Vec normal = sample.hit.normal;
            const Vec straight = normalized(state.forward - normal * dot(state.forward, normal), {1, 0, 0});
            const Vec across = normalized(cross(straight, normal), {0, 0, 1});
            const Vec forward = straight * std::cos(wheel.steer) + across * std::sin(wheel.steer);
            const Vec lateral = cross(forward, normal);
            const double along = dot(sample.velocity, forward);
            const double across_speed = dot(sample.velocity, lateral);
            const double contact_speed = wheel.omega * wheel_radius;
            wheel.longitudinal_slip = (contact_speed - along) / std::max({7.5, std::abs(along), std::abs(contact_speed)});
            wheel.lateral_slip = std::atan2(across_speed, std::max(2.3, std::abs(along)));
            const double load_factor = std::pow(wheel.load / 3500, .89);
            const double friction_limit = 3500 * grip(sample.hit.terrain) * load_factor;
            double fx = wheel.longitudinal_slip * 20900 * load_factor;
            double fy = -wheel.lateral_slip * (i < 2 ? 38200 : 44100) * load_factor;
            const double demand = std::hypot(fx, fy) / std::max(1.0, friction_limit);
            // Smooth saturation with a modest drop after the tyre exceeds peak slip.
            const double saturation = 1.0 / std::pow(1 + std::pow(demand, 4), .25);
            const double sliding = 1 - .13 * std::clamp((demand - 1.8) / 4, 0.0, 1.0);
            fx *= saturation * sliding;
            fy *= saturation * sliding;
            const double rolling = -.011 * wheel.load * std::clamp(along / 1.5, -1.0, 1.0);
            const Vec tangent = forward * (fx + rolling) + lateral * fy;
            world.apply_force(mount[i], normal * wheel.load);
            // Apply the tangential load at the virtual patch by extrapolating the mount pair.
            const double height = std::max(.12, dot(nodes[mount[i]].position -
                nodes[car_.lower_mounts[i]].position, normal));
            const double lever = std::clamp(dot(nodes[mount[i]].position - sample.hit.point, normal) / height, 0.0, 2.9);
            world.apply_force(mount[i], tangent * (1 - lever));
            world.apply_force(car_.lower_mounts[i], tangent * lever);
            torque -= fx * wheel_radius;
        }
        const double unbraked = wheel.omega + torque / rolling_inertia * dt;
        const double brake_delta = brake_torque / rolling_inertia * dt;
        wheel.omega = std::copysign(std::max(0.0, std::abs(unbraked) - brake_delta), unbraked);
    }

    const Vec drag = center_velocity * (-.375 * norm(center_velocity) / Meridian::mass);
    for (Index i = car_.first; i < car_.first + car_.count; ++i) world.apply_force(i, drag * nodes[i].mass);
}

} // namespace roadframe
