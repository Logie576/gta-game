#include "world.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <tuple>

namespace roadframe {
namespace {

using Time = std::chrono::steady_clock;
constexpr double epsilon = 1e-10;

double micros(Time::time_point start) {
    return std::chrono::duration<double, std::micro>(Time::now() - start).count();
}

Vec minimum(Vec a, Vec b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}

Vec maximum(Vec a, Vec b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}

double volume6(Vec a, Vec b, Vec c, Vec d) {
    return dot(b - a, cross(c - a, d - a));
}

// The Gram determinant gives the signed six-times-volume magnitude of a tetrahedron
// from its six rest lengths. This couples plastic volume to the beam reference metric.
double metric_volume6(const std::array<double, 6> &lengths) {
    std::array<double, 6> sq{};
    for (unsigned i = 0; i < lengths.size(); ++i) sq[i] = lengths[i] * lengths[i];
    const double ab_ac = (sq[0] + sq[1] - sq[3]) * .5;
    const double ab_ad = (sq[0] + sq[2] - sq[4]) * .5;
    const double ac_ad = (sq[1] + sq[2] - sq[5]) * .5;
    const double determinant = sq[0] * (sq[1] * sq[2] - ac_ad * ac_ad) -
        ab_ac * (ab_ac * sq[2] - ab_ad * ac_ad) + ab_ad * (ab_ac * ac_ad - sq[1] * ab_ad);
    return std::sqrt(std::max(0.0, determinant));
}

Vec lerp(Vec a, Vec b, double t) { return a + (b - a) * t; }

double axis(Vec p, unsigned k) {
    if (k == 0) return p.x;
    if (k == 1) return p.y;
    return p.z;
}

struct Closest {
    Vec point;
    std::array<double, 3> weights;
};

Closest closest_segment(Vec p, Vec a, Vec b, unsigned i, unsigned j) {
    const Vec edge = b - a;
    const double t = std::clamp(dot(p - a, edge) / std::max(epsilon, dot(edge, edge)), 0.0, 1.0);
    Closest q{a + edge * t, {}};
    q.weights[i] = 1 - t;
    q.weights[j] = t;
    return q;
}

// Interior projection followed by clamped edge tests also handles collapsed triangles.
Closest closest_triangle(Vec p, Vec a, Vec b, Vec c) {
    const Vec ab = b - a, ac = c - a, normal = cross(ab, ac);
    const double area_squared = dot(normal, normal);
    if (area_squared > epsilon) {
        const double v = dot(cross(p - a, ac), normal) / area_squared;
        const double w = dot(cross(ab, p - a), normal) / area_squared;
        if (v >= 0 && w >= 0 && v + w <= 1) return {a + ab * v + ac * w, {1 - v - w, v, w}};
    }
    const std::array edges{closest_segment(p, a, b, 0, 1), closest_segment(p, b, c, 1, 2),
                           closest_segment(p, c, a, 2, 0)};
    return *std::min_element(edges.begin(), edges.end(), [p](const auto &l, const auto &r) {
        return dot(l.point - p, l.point - p) < dot(r.point - p, r.point - p);
    });
}

} // namespace

void World::reserve(std::size_t n, std::size_t b, std::size_t v, std::size_t f) {
    nodes_.reserve(n);
    targets_.reserve(n);
    beams_.reserve(b);
    active_beams_.reserve(b);
    active_volumes_.reserve(v);
    neighbors_.reserve(n);
    volumes_.reserve(v);
    faces_.reserve(f);
    face_boxes_.reserve(f);
    face_order_.reserve(f);
    tree_.reserve(f * 2);
    candidates_.reserve(f);
    query_stack_.reserve(f);
    contacts_.reserve(n * 4);
    persistent_.reserve(n * 4);
}

Index World::add_body(bool self_collision) {
    self_collision_.push_back(self_collision);
    return static_cast<Index>(self_collision_.size() - 1);
}

Index World::add_node(Index body, Vec position, double mass, double radius, Index region) {
    if (body >= self_collision_.size() || mass < 0 || radius < 0)
        throw std::invalid_argument("invalid node body, mass or radius");
    nodes_.push_back({position, position, {}, {}, mass, mass > 0 ? 1 / mass : 0, radius, body, region, radius > 0});
    targets_.push_back(position);
    connectivity_dirty_ = true;
    return static_cast<Index>(nodes_.size() - 1);
}

Index World::add_beam(Index a, Index b, Material material) {
    const double length = norm(nodes_.at(b).position - nodes_.at(a).position);
    if (length < epsilon || material.stiffness <= 0) throw std::invalid_argument("degenerate beam");
    const double w = nodes_[a].inverse_mass + nodes_[b].inverse_mass;
    beams_.push_back({a, b, length, length, 0, 0, 0, w, 0, material, false});
    const Index index = static_cast<Index>(beams_.size() - 1);
    active_beams_.push_back(index);
    connectivity_dirty_ = true;
    return index;
}

Index World::add_tetrahedron(std::array<Index, 4> n, std::array<Index, 6> support, Material material) {
    const double ref = volume6(nodes_.at(n[0]).position, nodes_.at(n[1]).position,
                               nodes_.at(n[2]).position, nodes_.at(n[3]).position);
    if (std::abs(ref) < epsilon || material.stiffness <= 0) throw std::invalid_argument("degenerate tetrahedron");
    for (unsigned k = 0; k < support.size(); ++k) {
        if (support[k] == none) continue;
        const auto &b = beams_.at(support[k]);
        const auto a = n[tet_edges[k][0]], z = n[tet_edges[k][1]];
        if (!((b.a == a && b.b == z) || (b.a == z && b.b == a)))
            throw std::invalid_argument("tetrahedron edge does not match support topology");
    }
    const double scale = std::pow(std::abs(ref), -2.0 / 3.0);
    volumes_.push_back({n, support, ref, ref, material.stiffness, scale, 0, material.yield, material.flow});
    const Index index = static_cast<Index>(volumes_.size() - 1);
    active_volumes_.push_back(index);
    return index;
}

void World::add_face(std::array<Index, 3> n, double friction) {
    const auto body = nodes_.at(n[0]).body;
    if (nodes_.at(n[1]).body != body || nodes_.at(n[2]).body != body || friction < 0)
        throw std::invalid_argument("invalid contact face");
    faces_.push_back({n, body, friction});
    tree_dirty_ = true;
}

void World::add_plane(Vec normal, double offset, double friction) {
    const double length = norm(normal);
    if (length < epsilon || friction < 0) throw std::invalid_argument("invalid contact plane");
    planes_.push_back({normal / length, offset / length, friction});
}

void World::kinematic_target(Index i, Vec position) {
    if (nodes_.at(i).inverse_mass != 0) throw std::invalid_argument("node is dynamic");
    targets_[i] = position;
}

void World::apply_force(Index i, Vec force) { nodes_.at(i).force += force; }

void World::launch(Index body, Vec velocity) {
    for (auto &node : nodes_) if (node.body == body && node.inverse_mass > 0) node.velocity = velocity;
}

void World::refresh_connectivity() {
    if (!connectivity_dirty_) return;
    neighbors_.clear();
    if (std::find(self_collision_.begin(), self_collision_.end(), true) != self_collision_.end()) {
        neighbors_.resize(nodes_.size());
        for (const auto &b : beams_) {
            neighbors_[b.a].push_back(b.b);
            neighbors_[b.b].push_back(b.a);
        }
        for (auto &neighbors : neighbors_) std::sort(neighbors.begin(), neighbors.end());
    }
    connectivity_dirty_ = false;
}

void World::predict(double h, unsigned remaining) {
    for (Index i = 0; i < nodes_.size(); ++i) {
        auto &n = nodes_[i];
        n.previous = n.position;
        if (n.inverse_mass > 0) {
            n.velocity += (settings.gravity + n.force * n.inverse_mass) * h;
            n.position += n.velocity * h;
        } else {
            n.position += (targets_[i] - n.position) / remaining;
        }
    }
    for (Index i : active_beams_) beams_[i].multiplier = 0;
    for (Index i : active_volumes_) volumes_[i].multiplier = 0;
}

bool World::Aabb::overlaps(const Aabb &b) const {
    return lo.x <= b.hi.x && hi.x >= b.lo.x && lo.y <= b.hi.y && hi.y >= b.lo.y &&
           lo.z <= b.hi.z && hi.z >= b.lo.z;
}

Index World::build_tree(Index first, Index last) {
    const Index i = static_cast<Index>(tree_.size());
    tree_.emplace_back();
    if (last - first == 1) {
        tree_[i].face = face_order_[first];
        tree_[i].body = faces_[tree_[i].face].body;
        return i;
    }
    Aabb box = face_boxes_[face_order_[first]];
    for (Index k = first + 1; k < last; ++k) {
        const auto &b = face_boxes_[face_order_[k]];
        box = {minimum(box.lo, b.lo), maximum(box.hi, b.hi)};
    }
    const Vec span = box.hi - box.lo;
    const unsigned axis_index = span.x >= std::max(span.y, span.z) ? 0 : (span.y >= span.z ? 1 : 2);
    const Index mid = first + (last - first) / 2;
    auto center = [&](Index k) { return axis(face_boxes_[k].lo + face_boxes_[k].hi, axis_index); };
    std::nth_element(face_order_.begin() + first, face_order_.begin() + mid, face_order_.begin() + last,
                     [&](Index a, Index b) { return std::pair(center(a), a) < std::pair(center(b), b); });
    const Index left = build_tree(first, mid);
    const Index right = build_tree(mid, last);
    tree_[i].left = left;
    tree_[i].right = right;
    if (tree_[left].body == tree_[right].body) tree_[i].body = tree_[left].body;
    return i;
}

void World::refit_tree() {
    face_boxes_.resize(faces_.size());
    for (Index i = 0; i < faces_.size(); ++i) {
        const auto &ids = faces_[i].nodes;
        Aabb box{nodes_[ids[0]].previous, nodes_[ids[0]].previous};
        for (Index j : ids) {
            box.lo = minimum(minimum(box.lo, nodes_[j].previous), nodes_[j].position);
            box.hi = maximum(maximum(box.hi, nodes_[j].previous), nodes_[j].position);
        }
        face_boxes_[i] = box;
    }
    if (tree_dirty_) {
        tree_.clear();
        face_order_.resize(faces_.size());
        for (Index i = 0; i < faces_.size(); ++i) face_order_[i] = i;
        if (!faces_.empty()) build_tree(0, static_cast<Index>(faces_.size()));
        tree_dirty_ = false;
    }
    for (std::size_t i = tree_.size(); i-- > 0;) {
        auto &t = tree_[i];
        if (t.face != none) {
            t.box = face_boxes_[t.face];
        } else {
            const auto &l = tree_[t.left].box;
            const auto &r = tree_[t.right].box;
            t.box = {minimum(l.lo, r.lo), maximum(l.hi, r.hi)};
        }
    }
}

bool World::adjacent(Index id, const Face &face) const {
    const auto &n = nodes_[id];
    if (face.body != n.body) return false;
    if (!self_collision_[n.body]) return true;
    for (Index j : face.nodes) if (j == id) return true;
    const auto &neighbors = neighbors_[id];
    return std::any_of(face.nodes.begin(), face.nodes.end(), [&](Index j) {
        return std::binary_search(neighbors.begin(), neighbors.end(), j);
    });
}

bool World::sweep_face(Index index, Index face_index, Contact &out) {
    const Node &node = nodes_[index];
    const auto &face = faces_[face_index];
    const Node &a = nodes_[face.nodes[0]], &b = nodes_[face.nodes[1]], &c = nodes_[face.nodes[2]];
    const Vec motion = node.position - node.previous;
    const Vec va = motion - (a.position - a.previous), vb = motion - (b.position - b.previous);
    const Vec vc = motion - (c.position - c.previous);
    // Relative speed of any barycentric point is bounded by the largest vertex speed.
    const double speed = std::max({norm(va), norm(vb), norm(vc)});
    constexpr double tolerance = 1e-5;
    double t = 0;
    for (int iteration = 0; iteration < 64; ++iteration) {
        const Vec p = lerp(node.previous, node.position, t);
        const Vec at = lerp(a.previous, a.position, t), bt = lerp(b.previous, b.position, t);
        const Vec ct = lerp(c.previous, c.position, t);
        const auto q = closest_triangle(p, at, bt, ct);
        const Vec separation = p - q.point;
        const double d = norm(separation);
        const double gap = d - node.radius - settings.contact_skin;
        if (gap <= tolerance) {
            Vec normal = separation;
            if (d <= tolerance) {
                const auto key = std::pair(index, face_index);
                auto old = std::lower_bound(persistent_.begin(), persistent_.end(), key,
                    [](const Contact &hit, auto k) { return std::pair(hit.node, hit.surface) < k; });
                if (old != persistent_.end() && !old->plane && std::pair(old->node, old->surface) == key) {
                    normal = old->normal;
                } else {
                    normal = cross(bt - at, ct - at);
                    if (dot(normal, va * q.weights[0] + vb * q.weights[1] + vc * q.weights[2]) > 0)
                        normal = -normal;
                }
            }
            const double normal_length = norm(normal);
            if (normal_length <= epsilon) return false;
            out = {index, face_index, q.weights, normal / normal_length, node.radius, face.friction, 0, false};
            return true;
        }
        if (speed <= epsilon || gap > (1 - t) * speed + tolerance) return false;
        t = std::min(1.0, t + gap / speed);
    }
    return false;
}

void World::generate_contacts() {
    contacts_.clear();
    auto start = Time::now();
    refit_tree();
    metrics.broadphase_us += micros(start);

    for (Index i = 0; i < nodes_.size(); ++i) {
        const auto &n = nodes_[i];
        if (!n.collides) continue;
        if (n.inverse_mass > 0) {
            for (Index p = 0; p < planes_.size(); ++p) {
                const auto &plane = planes_[p];
                const double offset = plane.offset + n.radius;
                if (std::min(dot(n.previous, plane.normal), dot(n.position, plane.normal)) <=
                    offset + settings.contact_skin)
                    contacts_.push_back({i, p, {}, plane.normal, offset, plane.friction, 0, true});
            }
        }
        if (tree_.empty()) continue;
        start = Time::now();
        const double r = n.radius + settings.contact_skin + 1e-5;
        const Vec radius{r, r, r};
        const Aabb swept{minimum(n.previous, n.position) - radius, maximum(n.previous, n.position) + radius};
        query_stack_.clear();
        candidates_.clear();
        query_stack_.push_back(0);
        while (!query_stack_.empty()) {
            const auto &tree = tree_[query_stack_.back()];
            query_stack_.pop_back();
            if (tree.body == n.body && !self_collision_[n.body]) continue;
            if (!swept.overlaps(tree.box)) continue;
            if (tree.face == none) {
                query_stack_.push_back(tree.left);
                query_stack_.push_back(tree.right);
            } else if (!adjacent(i, faces_[tree.face])) {
                candidates_.push_back(tree.face);
            }
        }
        std::sort(candidates_.begin(), candidates_.end());
        metrics.broadphase_us += micros(start);
        start = Time::now();
        const std::size_t from = contacts_.size();
        for (Index candidate : candidates_) {
            Contact contact;
            ++metrics.sweeps;
            if (!sweep_face(i, candidate, contact) || contact_mass(contact) <= epsilon) continue;
            // Adjacent coplanar faces should not apply two responses to the same feature.
            const bool duplicate = std::any_of(contacts_.begin() + from, contacts_.end(), [&](const Contact &old) {
                return faces_[candidate].body == faces_[old.surface].body &&
                       dot(old.normal, contact.normal) > .985 &&
                       norm(contact_point(old, false) - contact_point(contact, false)) <= n.radius;
            });
            if (!duplicate) contacts_.push_back(contact);
        }
        metrics.narrowphase_us += micros(start);
    }
    for (const auto &c : contacts_) {
        const double depth = c.offset - dot(nodes_[c.node].position - contact_point(c, false), c.normal);
        metrics.max_predicted_penetration = std::max(metrics.max_predicted_penetration, depth);
    }
    metrics.contacts = std::max(metrics.contacts, static_cast<unsigned>(contacts_.size()));
}

void World::solve_beam(Beam &b, double h) {
    auto &a = nodes_[b.a];
    auto &z = nodes_[b.b];
    const Vec d = z.position - a.position;
    const double length = norm(d), w = b.inverse_effective_mass;
    if (length < epsilon || w < epsilon) return;
    const double compliance = 1 / (b.material.stiffness * (1 - b.weakening) * h * h);
    const double delta = -(length - b.rest + compliance * b.multiplier) / (w + compliance);
    b.multiplier += delta;
    const Vec change = d * (delta / length);
    a.position -= change * a.inverse_mass;
    z.position += change * z.inverse_mass;
}

void World::solve_volume(Tetrahedron &t, double h) {
    auto &a = nodes_[t.nodes[0]];
    auto &b = nodes_[t.nodes[1]];
    auto &c = nodes_[t.nodes[2]];
    auto &d = nodes_[t.nodes[3]];
    const Vec ab = b.position - a.position, ac = c.position - a.position, ad = d.position - a.position;
    const Vec gb = cross(ac, ad) * t.scale, gc = cross(ad, ab) * t.scale, gd = cross(ab, ac) * t.scale;
    const Vec ga = -gb - gc - gd;
    const double w = dot(ga, ga) * a.inverse_mass + dot(gb, gb) * b.inverse_mass +
                     dot(gc, gc) * c.inverse_mass + dot(gd, gd) * d.inverse_mass;
    const double compliance = 1 / (t.stiffness * h * h);
    const double error = dot(ab, gb) - t.rest * t.scale;
    const double delta = -(error + compliance * t.multiplier) / (w + compliance);
    t.multiplier += delta;
    a.position += ga * (delta * a.inverse_mass);
    b.position += gb * (delta * b.inverse_mass);
    c.position += gc * (delta * c.inverse_mass);
    d.position += gd * (delta * d.inverse_mass);
}

Vec World::contact_point(const Contact &c, bool previous) const {
    if (c.plane) return {};
    Vec result;
    for (unsigned k = 0; k < 3; ++k) {
        const auto &n = nodes_[faces_[c.surface].nodes[k]];
        result += (previous ? n.previous : n.position) * c.bary[k];
    }
    return result;
}

double World::contact_mass(const Contact &c) const {
    double w = nodes_[c.node].inverse_mass;
    if (!c.plane) {
        for (unsigned k = 0; k < 3; ++k)
            w += nodes_[faces_[c.surface].nodes[k]].inverse_mass * c.bary[k] * c.bary[k];
    }
    return w;
}

void World::solve_contact(Contact &c) {
    auto &node = nodes_[c.node];
    const double error = dot(node.position - contact_point(c, false), c.normal) - c.offset;
    const double w = contact_mass(c);
    if (w <= epsilon) return;
    const double next = std::max(0.0, c.multiplier - error / w);
    const Vec change = c.normal * (next - c.multiplier);
    c.multiplier = next;
    node.position += change * node.inverse_mass;
    if (!c.plane) {
        for (unsigned k = 0; k < 3; ++k) {
            auto &n = nodes_[faces_[c.surface].nodes[k]];
            n.position -= change * (n.inverse_mass * c.bary[k]);
        }
    }
}

void World::contact_impulse(const Contact &c, Vec impulse) {
    auto &n = nodes_[c.node];
    n.velocity += impulse * n.inverse_mass;
    if (!c.plane) {
        for (unsigned k = 0; k < 3; ++k) {
            auto &surface = nodes_[faces_[c.surface].nodes[k]];
            surface.velocity -= impulse * (surface.inverse_mass * c.bary[k]);
        }
    }
}

void World::finish_velocities(double h) {
    for (auto &n : nodes_) n.velocity = (n.position - n.previous) / h;
    for (Index i : active_beams_) {
        const auto &b = beams_[i];
        auto &a = nodes_[b.a];
        auto &z = nodes_[b.b];
        const Vec d = z.position - a.position;
        const double length = norm(d), w = b.inverse_effective_mass;
        if (w <= epsilon || length <= epsilon) continue;
        const Vec axis = d / length;
        const double relative = dot(z.velocity - a.velocity, axis);
        const double fraction = -std::expm1(-b.material.damping * h * w);
        const Vec impulse = axis * (relative * fraction / w);
        a.velocity += impulse * a.inverse_mass;
        z.velocity -= impulse * z.inverse_mass;
        metrics.damping_work += .5 * relative * relative * (2 * fraction - fraction * fraction) / w;
    }
    for (const auto &c : contacts_) {
        const Vec relative_position = nodes_[c.node].position - contact_point(c, false);
        const double gap = dot(relative_position, c.normal) - c.offset;
        metrics.max_penetration = std::max(metrics.max_penetration, -gap);
        if (gap > settings.contact_skin || c.multiplier <= epsilon) continue;
        const double w = contact_mass(c);
        Vec relative = nodes_[c.node].velocity;
        if (!c.plane) {
            for (unsigned k = 0; k < 3; ++k)
                relative -= nodes_[faces_[c.surface].nodes[k]].velocity * c.bary[k];
        }
        const double vn = dot(relative, c.normal);
        const double normal_impulse = std::max(0.0, -vn / w);
        const Vec tangent = relative - c.normal * vn;
        const double speed = norm(tangent);
        const double friction = std::min(speed / w, c.friction * (c.multiplier / h + normal_impulse));
        Vec impulse = c.normal * normal_impulse;
        if (speed > epsilon) impulse -= tangent * (friction / speed);
        contact_impulse(c, impulse);
        metrics.friction_work += friction * (speed - .5 * friction * w);
    }
}

void World::update_material(double h) {
    bool fractured = false;
    for (Index i : active_beams_) {
        auto &b = beams_[i];
        b.reference_changed = false;
        const double length = norm(nodes_[b.a].position - nodes_[b.b].position);
        const double strain = (length - b.rest) / b.rest;
        const auto &m = b.material;
        const double stiffness = m.stiffness * (1 - b.weakening);
        b.force = -b.multiplier / (h * h);
        metrics.max_strain = std::max(metrics.max_strain, std::abs(strain));
        metrics.max_force = std::max(metrics.max_force, std::abs(b.force));
        auto fail = [&] {
            metrics.failure_work += .5 * stiffness * (length - b.rest) * (length - b.rest);
            b.broken = true;
            fractured = true;
            b.force = 0;
        };
        if (std::abs(strain) >= m.failure) {
            fail();
            continue;
        }
        const double excess = std::abs(strain) - m.yield;
        if (excess <= 0) continue;
        const double target = length / (1 + std::copysign(m.yield, strain));
        const double old_error = length - b.rest;
        const double next = std::lerp(b.rest, target, -std::expm1(-m.flow * h));
        const double rest = std::clamp(next, .16 * b.original, 2.5 * b.original);
        b.reference_changed = rest != b.rest;
        if (b.reference_changed) b.plastic_path += std::abs(std::log(rest / b.rest));
        b.rest = rest;
        const double error = length - b.rest;
        metrics.plastic_work += .5 * stiffness * std::max(0.0, old_error * old_error - error * error);
        const double severe = std::max(0.0, std::abs(strain) - (m.yield + m.failure) * .5);
        b.weakening = std::min(1 - m.min_stiffness, b.weakening + severe * m.fatigue * h);
        if (b.plastic_path >= m.ductility) fail();
    }
    if (fractured) std::erase_if(active_beams_, [&](Index i) { return beams_[i].broken; });
    for (Index i : active_volumes_) {
        auto &t = volumes_[i];
        if (fractured) {
            for (Index edge : t.support) if (edge != none && beams_[edge].broken) t.active = false;
        }
        if (!t.active || t.flow <= 0) continue;
        const auto &n = t.nodes;
        const double volume = volume6(nodes_[n[0]].position, nodes_[n[1]].position,
                                      nodes_[n[2]].position, nodes_[n[3]].position);
        const double old_error = (volume - t.rest) * t.scale;
        const bool full_support = std::find(t.support.begin(), t.support.end(), none) == t.support.end();
        if (full_support) {
            if (!std::any_of(t.support.begin(), t.support.end(), [&](Index edge) {
                return beams_[edge].reference_changed;
            })) continue;
            std::array<double, 6> lengths{};
            for (unsigned k = 0; k < lengths.size(); ++k) lengths[k] = beams_[t.support[k]].rest;
            const double target = metric_volume6(lengths);
            // A nearly singular or inconsistent edge metric cannot define an oriented rest cell.
            // Keep the last viable volume until the metric recovers or a supporting beam fails.
            if (target > .04 * std::abs(t.original)) t.rest = std::copysign(target, t.original);
        } else {
            const double ratio = volume / t.rest;
            if (ratio <= 0) continue;
            const double strain = std::cbrt(ratio) - 1;
            if (std::abs(strain) <= t.yield) continue;
            const double target = volume / std::pow(1 + std::copysign(t.yield, strain), 3);
            const double next = std::lerp(t.rest, target, -std::expm1(-t.flow * h));
            t.rest = t.original * std::clamp(next / t.original, .04, 5.0);
        }
        const double error = (volume - t.rest) * t.scale;
        metrics.plastic_work += .5 * t.stiffness * (old_error * old_error - error * error);
    }
    if (fractured) std::erase_if(active_volumes_, [&](Index i) { return !volumes_[i].active; });
}

void World::step(double dt) {
    if (!(dt > 0 && std::isfinite(dt)) || settings.substeps == 0 || settings.iterations == 0)
        throw std::invalid_argument("invalid solver step");
    const auto begin = Time::now();
    metrics = {};
    const double h = dt / settings.substeps;
    refresh_connectivity();
    metrics.iterations = settings.iterations;
    metrics.substeps = settings.substeps;
    for (unsigned k = 0; k < settings.substeps; ++k) {
        predict(h, settings.substeps - k);
        generate_contacts();
        const auto start = Time::now();
        for (unsigned i = 0; i < settings.iterations; ++i) {
            for (Index j : active_beams_) solve_beam(beams_[j], h);
            for (Index j : active_volumes_) solve_volume(volumes_[j], h);
            for (auto &contact : contacts_) solve_contact(contact);
        }
        finish_velocities(h);
        update_material(h);
        metrics.solve_us += micros(start);
        persistent_.swap(contacts_);
        std::sort(persistent_.begin(), persistent_.end(), [](const Contact &a, const Contact &b) {
            return std::tuple(a.node, a.surface, a.plane) < std::tuple(b.node, b.surface, b.plane);
        });
    }
    for (auto &n : nodes_) n.force = {};
    metrics.step_us = micros(begin);
}

double World::kinetic_energy() const {
    double result = 0;
    for (const auto &n : nodes_) result += .5 * n.mass * dot(n.velocity, n.velocity);
    return result;
}

double World::elastic_energy() const {
    double result = 0;
    for (Index i : active_beams_) {
        const auto &b = beams_[i];
        const double error = norm(nodes_[b.a].position - nodes_[b.b].position) - b.rest;
        result += .5 * b.material.stiffness * (1 - b.weakening) * error * error;
    }
    for (Index i : active_volumes_) {
        const auto &t = volumes_[i];
        const auto &n = t.nodes;
        const double value = volume6(nodes_[n[0]].position, nodes_[n[1]].position,
                                     nodes_[n[2]].position, nodes_[n[3]].position);
        const double error = (value - t.rest) * t.scale;
        result += .5 * t.stiffness * error * error;
    }
    return result;
}

Vec World::momentum() const {
    Vec result;
    for (const auto &n : nodes_) result += n.velocity * n.mass;
    return result;
}

} // namespace roadframe
