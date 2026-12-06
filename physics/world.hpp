#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace roadframe {

struct Vec {
    double x{}, y{}, z{};
    Vec &operator+=(Vec b) { x += b.x; y += b.y; z += b.z; return *this; }
    Vec &operator-=(Vec b) { return *this += -b; }
    Vec operator-() const { return {-x, -y, -z}; }
};

inline Vec operator+(Vec a, Vec b) { return a += b; }
inline Vec operator-(Vec a, Vec b) { return a -= b; }
inline Vec operator*(Vec a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec operator/(Vec a, double s) { return a * (1.0 / s); }
inline double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec cross(Vec a, Vec b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(Vec a) { return std::sqrt(dot(a, a)); }

inline constexpr std::array<std::array<unsigned, 2>, 6> tet_edges{{
    {0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}
}};

using Index = std::uint32_t;
constexpr Index none = std::numeric_limits<Index>::max();

// Linear strain is dimensionless, stiffness is N/m, damping is kg/s.
// Fatigue is a rate driven by severe excess strain, separate from normal plastic flow.
struct Material {
    double stiffness, damping, yield, flow, failure, fatigue, min_stiffness;
    double ductility{std::numeric_limits<double>::infinity()};
};

inline constexpr Material reinforced_steel{2.2e7, 2700, .034, 12, .62, .15, .8};
inline constexpr Material sheet_steel{7.0e6, 1500, .022, 26, .55, .35, .65};
inline constexpr Material crumple_steel{4.5e6, 10000, .024, 85, .72, .4, .58};
inline constexpr Material plastic{7.0e5, 450, .080, 15, .45, .6, .6};
inline constexpr Material glass{1.4e7, 850, .012, 0, .025, 0, 1};
inline constexpr Material radiator{2.1e6, 1200, .028, 31, .45, .35, .60};

struct Node {
    Vec position, previous, velocity, force;
    double mass{}, inverse_mass{}, radius{};
    Index body{}, region{};
    bool collides{true};
};

struct Beam {
    Index a{}, b{};
    double original{}, rest{}, multiplier{}, force{}, weakening{}, inverse_effective_mass{};
    double plastic_path{};
    Material material{};
    bool broken{}, reference_changed{};
};

struct Tetrahedron {
    std::array<Index, 4> nodes{};
    std::array<Index, 6> support{};
    double original{}, rest{}, stiffness{}, scale{}, multiplier{};
    double yield{}, flow{};
    bool active{true};
};

struct Face {
    std::array<Index, 3> nodes{};
    Index body{};
    double friction{};
};

struct Plane {
    Vec normal;
    double offset{};
    double friction{};
};

struct Metrics {
    double max_penetration{}, max_predicted_penetration{}, max_strain{}, max_force{};
    double plastic_work{}, damping_work{}, friction_work{}, failure_work{};
    double broadphase_us{}, narrowphase_us{}, solve_us{}, step_us{};
    unsigned contacts{}, sweeps{}, iterations{}, substeps{};
};

struct Settings {
    unsigned substeps{6}, iterations{14};
    Vec gravity{0, -9.81, 0};
    double contact_skin{.001};
};

class World {
public:
    Settings settings;
    Metrics metrics;

    void reserve(std::size_t nodes, std::size_t beams, std::size_t volumes, std::size_t faces);
    Index add_body(bool self_collision = false);
    Index add_node(Index body, Vec position, double mass, double radius = .05, Index region = 0);
    Index add_beam(Index a, Index b, Material material);
    Index add_tetrahedron(std::array<Index, 4> nodes, std::array<Index, 6> support, Material material);
    void add_face(std::array<Index, 3> nodes, double friction = .50);
    void add_plane(Vec normal, double offset, double friction = .65);
    void kinematic_target(Index i, Vec position);
    void apply_force(Index i, Vec force);
    void launch(Index body, Vec velocity);
    void step(double dt);
    double kinetic_energy() const;
    double elastic_energy() const;
    Vec momentum() const;

    const std::vector<Node> &nodes() const { return nodes_; }
    const std::vector<Beam> &beams() const { return beams_; }
    const std::vector<Tetrahedron> &volumes() const { return volumes_; }
    const std::vector<Face> &faces() const { return faces_; }

private:
    struct Aabb {
        Vec lo, hi;
        bool overlaps(const Aabb &other) const;
    };
    struct TreeNode {
        Aabb box;
        Index left{none}, right{none}, face{none}, body{none};
    };
    struct Contact {
        Index node{}, surface{};
        std::array<double, 3> bary{};
        Vec normal;
        double offset{}, friction{}, multiplier{};
        bool plane{};
    };

    std::vector<Node> nodes_;
    std::vector<Beam> beams_;
    std::vector<Tetrahedron> volumes_;
    std::vector<Face> faces_;
    std::vector<Plane> planes_;
    std::vector<bool> self_collision_;
    std::vector<Vec> targets_;
    std::vector<Aabb> face_boxes_;
    std::vector<std::vector<Index>> neighbors_;
    std::vector<Index> active_beams_, active_volumes_;
    bool connectivity_dirty_{true};
    std::vector<Index> face_order_, query_stack_, candidates_;
    std::vector<TreeNode> tree_;
    std::vector<Contact> contacts_, persistent_;
    bool tree_dirty_{true};

    void refresh_connectivity();
    void predict(double h, unsigned remaining);
    Index build_tree(Index first, Index last);
    void refit_tree();
    void generate_contacts();
    bool sweep_face(Index node, Index face, Contact &out);
    bool adjacent(Index node, const Face &face) const;
    void solve_beam(Beam &beam, double h);
    void solve_volume(Tetrahedron &tet, double h);
    void solve_contact(Contact &contact);
    void update_material(double h);
    void finish_velocities(double h);
    Vec contact_point(const Contact &contact, bool previous) const;
    double contact_mass(const Contact &contact) const;
    void contact_impulse(const Contact &contact, Vec impulse);
};

} // namespace roadframe
