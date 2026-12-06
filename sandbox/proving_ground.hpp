#pragma once

#include "../vehicles/drivetrain.hpp"

namespace roadframe {

struct RoadStation {
    double x, height;
    Terrain terrain;
};

inline constexpr std::array ride_profile{
    RoadStation{-120, 0, Terrain::asphalt}, RoadStation{7, 0, Terrain::asphalt},
    RoadStation{7.7, .11, Terrain::asphalt}, RoadStation{8.3, .11, Terrain::asphalt},
    RoadStation{9.0, 0, Terrain::asphalt}, RoadStation{14.4, 0, Terrain::asphalt},
    RoadStation{14.85, -.115, Terrain::asphalt}, RoadStation{15.45, -.115, Terrain::asphalt},
    RoadStation{15.95, 0, Terrain::asphalt}, RoadStation{22, 0, Terrain::gravel},
    RoadStation{22.9, .035, Terrain::gravel}, RoadStation{24, -.025, Terrain::gravel},
    RoadStation{25, .042, Terrain::gravel}, RoadStation{26, -.035, Terrain::gravel},
    RoadStation{28, .034, Terrain::gravel}, RoadStation{30, 0, Terrain::asphalt},
    RoadStation{38, 0, Terrain::asphalt}, RoadStation{50, 1.35, Terrain::asphalt},
    RoadStation{61, 1.35, Terrain::asphalt}, RoadStation{73, 0, Terrain::asphalt},
    RoadStation{84, 0, Terrain::dirt}, RoadStation{90, 1.25, Terrain::dirt},
    RoadStation{94, 0, Terrain::dirt}, RoadStation{110, 0, Terrain::wet},
    RoadStation{170, 0, Terrain::asphalt}, RoadStation{6200, 0, Terrain::asphalt}
};

GroundHit ride_ground(Vec mount, void *context);
void add_ride_collision(World &world);

} // namespace roadframe
