#pragma once

#include "meridian.hpp"

namespace roadframe {

enum class Terrain { asphalt, wet, gravel, dirt };

struct GroundHit {
    Vec point;
    Vec normal{0, 1, 0};
    Terrain terrain{Terrain::asphalt};
    bool found{true};
};

using GroundQuery = GroundHit (*)(Vec suspension_mount, void *context);

struct DriveInput {
    double accelerator{}, brake{}, steering{};
    bool handbrake{};
    int shift{};
    bool reverse{};
};

struct WheelState {
    Vec contact_point;
    double load{}, compression{}, omega{}, longitudinal_slip{}, lateral_slip{}, steer{};
    bool grounded{};
};

struct DriveState {
    std::array<WheelState, 4> wheels{};
    Vec forward{1, 0, 0}, up{0, 1, 0};
    double steer{}, rpm{825}, forward_speed{}, yaw_rate{};
    double engine_output{1}, cooling{1}, coolant_c{88};
    int gear{1};
    bool automatic{true}, reversing{};
};

class MeridianDrive {
public:
    static constexpr double wheel_radius = .318;
    MeridianDrive(const World &world, Meridian car);
    void apply(World &world, DriveInput input, double dt, GroundQuery ground, void *context = nullptr);
    void seed_rolling(double speed);
    DriveState state;
    bool submerged{};

private:
    Meridian car_;
    std::array<double, 4> mount_span_{};
    double shift_timer_{};
    std::vector<Index> engine_mount_links_, cooling_links_;
};

GroundHit level_ground(Vec mount, void *context);

} // namespace roadframe
