#pragma once

#include "proving_ground.hpp"

namespace roadframe {

inline constexpr double water_level = .03;
inline constexpr double water_start = 8;
inline constexpr double water_end = 28;

inline constexpr std::array pool_profile{
    RoadStation{-120, 0, Terrain::asphalt}, RoadStation{8, 0, Terrain::wet},
    RoadStation{15, -3.35, Terrain::wet}, RoadStation{25, -3.35, Terrain::wet},
    RoadStation{28, 0, Terrain::asphalt}, RoadStation{46, 0, Terrain::asphalt}
};

GroundHit pool_ground(Vec mount, void *context);
void add_pool_collision(World &world);

struct WaterState {
    double flooded{}, submersion{}, peak_buoyancy{}, intake_exposure{};
    bool hydrolocked{};

    void apply(World &world, const Meridian &car, double dt);
};

} // namespace roadframe
