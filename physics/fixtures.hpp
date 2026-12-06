#pragma once

#include "world.hpp"

#include <algorithm>
#include <map>
#include <utility>

namespace roadframe::fixtures {

struct Block {
    Index body, first, count;
};

struct BlockSpec {
    Vec origin;
    Vec size;
    unsigned bays;
    double mass;
    Material material;
    bool fixed_end{false};
    bool faces{true};
    bool tets{true};
    double radius{.04};
};

// Straight, triangulated laboratory specimen. An automotive frame uses different sections.
inline Block block(World &world, const BlockSpec &spec) {
    const Index body = world.add_body();
    const Index first = static_cast<Index>(world.nodes().size());
    const Index count = (spec.bays + 1) * 4;
    for (unsigned section = 0; section <= spec.bays; ++section) {
        for (unsigned corner = 0; corner < 4; ++corner) {
            const Vec offset{spec.size.x * section / spec.bays,
                             (corner & 1u) ? spec.size.y : 0.0,
                             (corner & 2u) ? spec.size.z : 0.0};
            const double mass = section == 0 && spec.fixed_end ? 0 : spec.mass / count;
            world.add_node(body, spec.origin + offset, mass, spec.radius, section);
        }
    }

    constexpr std::array<std::array<unsigned, 4>, 6> cells{{
        {0, 1, 3, 7}, {0, 1, 5, 7}, {0, 2, 3, 7}, {0, 2, 6, 7}, {0, 4, 5, 7}, {0, 4, 6, 7}
    }};
    constexpr std::array<std::array<unsigned, 3>, 4> sides{{{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}}};
    std::map<std::pair<Index, Index>, Index> edges;
    std::map<std::array<Index, 3>, unsigned> triangles;
    for (unsigned section = 0; section < spec.bays; ++section) {
        auto node = [first, section](unsigned v) { return first + section * 4 + (v & 1u) * 4 + (v >> 1); };
        for (const auto &cell : cells) {
            const std::array n{node(cell[0]), node(cell[1]), node(cell[2]), node(cell[3])};
            std::array<Index, 6> support{};
            for (unsigned k = 0; k < tet_edges.size(); ++k) {
                const auto e = tet_edges[k];
                auto key = std::minmax(n[e[0]], n[e[1]]);
                auto [it, inserted] = edges.try_emplace(key, none);
                if (inserted) it->second = world.add_beam(key.first, key.second, spec.material);
                support[k] = it->second;
            }
            if (spec.tets) world.add_tetrahedron(n, support, spec.material);
            if (spec.faces) {
                for (const auto &side : sides) {
                    std::array triangle{n[side[0]], n[side[1]], n[side[2]]};
                    std::sort(triangle.begin(), triangle.end());
                    ++triangles[triangle];
                }
            }
        }
    }
    for (const auto &[face, uses] : triangles) if (uses == 1) world.add_face(face);
    return {body, first, count};
}

inline Vec center(const World &world, Block b) {
    Vec sum;
    for (Index i = b.first; i < b.first + b.count; ++i) sum += world.nodes()[i].position;
    return sum / b.count;
}

inline Vec velocity(const World &world, Block b) {
    Vec sum;
    for (Index i = b.first; i < b.first + b.count; ++i) sum += world.nodes()[i].velocity;
    return sum / b.count;
}

inline unsigned broken(const World &world) {
    return static_cast<unsigned>(std::count_if(world.beams().begin(), world.beams().end(),
                                               [](const Beam &b) { return b.broken; }));
}

inline double permanent(const World &world) {
    double deformation = 0;
    for (const auto &beam : world.beams())
        deformation = std::max(deformation, std::abs(beam.rest / beam.original - 1));
    return deformation;
}

} // namespace roadframe::fixtures
