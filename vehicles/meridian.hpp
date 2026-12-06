#pragma once

#include "../physics/world.hpp"

#include <array>
#include <string_view>

namespace roadframe {

enum class MeridianRegion : Index {
    rear_bumper, rear_crumple, rear_mounts, rear_bulkhead, floor, front_bulkhead,
    front_mounts, front_crumple, radiator_support, front_bumper, tunnel, roof,
    engine, transmission, radiator_core
};

struct Meridian {
    static constexpr std::string_view name = "1996 Kessler Meridian 2.5";
    static constexpr double length = 4.55, width = 1.76, height = 1.40, wheelbase = 2.72, mass = 1420;
    static constexpr double power_kw = 140.94, torque_nm = 245;

    Index body{}, first{}, count{};
    std::array<Index, 4> suspension_mounts{};
    std::array<Index, 4> lower_mounts{};
    std::array<Index, 4> sill_anchors{};
    std::array<Index, 4> radiator_anchors{};
    Index first_beam{}, beam_count{};
};

Meridian build_meridian(World &world, Vec origin = {}, double yaw = 0);
Vec meridian_center(const World &world, const Meridian &car);
Vec meridian_velocity(const World &world, const Meridian &car);

} // namespace roadframe
