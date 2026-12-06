#pragma once

#include "world.hpp"

namespace roadframe {

inline void add_static_box(World &world, Vec center, Vec half, double angle = 0, double friction = .65) {
    const Index body = world.add_body();
    std::array<Index, 8> p{};
    const double c = std::cos(angle), s = std::sin(angle);
    for (unsigned i = 0; i < p.size(); ++i) {
        const Vec corner{(i & 1u) ? half.x : -half.x, (i & 2u) ? half.y : -half.y,
                         (i & 4u) ? half.z : -half.z};
        p[i] = world.add_node(body, center + Vec{c * corner.x - s * corner.z, corner.y,
                                                 s * corner.x + c * corner.z}, 0, 0);
    }
    constexpr std::array triangles{
        std::array{0u, 2u, 4u}, std::array{4u, 2u, 6u}, std::array{1u, 5u, 3u}, std::array{5u, 7u, 3u},
        std::array{0u, 1u, 2u}, std::array{1u, 3u, 2u}, std::array{4u, 6u, 5u}, std::array{5u, 6u, 7u},
        std::array{0u, 4u, 1u}, std::array{4u, 5u, 1u}, std::array{2u, 3u, 6u}, std::array{3u, 7u, 6u}
    };
    for (const auto &tri : triangles) world.add_face({p[tri[0]], p[tri[1]], p[tri[2]]}, friction);
}

} // namespace roadframe
