#include "Scene.hpp"
#include <optional>
#include <map>
#include <tuple>
namespace motor {
namespace {
using P = glm::vec3;
const P colors[] = {{.91, .93, .96}, {.32, .43, .57}, {.87, .36, .08},
                    {.95, .09, .13}, {.08, .28, .9},  {.78, .4, .15}};
P heatColor(double v) {
  static const P ramp[] = {{.026, .045, .25}, {.015, .24, .81}, {.01, .72, .9},  {.05, .78, .36},
                           {.97, .93, .04},   {1, .29, .02},    {.67, .01, .045}};
  float a = float(std::clamp(v, 0., 1.) * 6);
  int i = std::min(5, int(a));
  return glm::mix(ramp[i], ramp[i + 1], a - i);
}
P vertex(const Vector& v) { return P(v[0], v[1], v[2]); }
struct Builder {
  Array &solid, &lines;
  bool mesh;
  double interval = 0, reference = 0;
  void line(P a, P b) { lines.values.insert(lines.values.end(), {a.x, a.y, a.z, b.x, b.y, b.z}); }
  void contours(const std::array<P, 3>& positions, const std::array<double, 3>& values) {
    if (interval <= 0) return;
    auto range = std::minmax_element(values.begin(), values.end());
    int first = int(std::ceil((*range.first - reference) / interval));
    for (int step = first; reference + step * interval < *range.second; ++step) {
      const double level = reference + step * interval;
      P pair[2];
      int hit = 0;
      for (int i = 0; i < 3; ++i) {
        int j = (i + 1) % 3;
        if ((values[i] > level) == (values[j] > level)) continue;
        float a = float((level - values[i]) / (values[j] - values[i]));
        pair[hit++] = glm::mix(positions[i], positions[j], a) + P(0, 0, .008f);
      }
      if (hit == 2) line(pair[0], pair[1]);
    }
  }
  void face(P a, P b, P c, int tag, P ca, P cb, P cc, float value) {
    auto n = glm::cross(b - a, c - a);
    if (glm::dot(n, n) < 1.e-19f) return;
    n = glm::normalize(n);
    auto append = [&](P p, P color) {
      solid.values.insert(solid.values.end(),
                          {p.x, p.y, p.z, n.x, n.y, n.z, color.x, color.y, color.z, value, float(tag)});
    };
    append(a, ca);
    append(b, cb);
    append(c, cc);
    if (mesh) {
      line(a, b);
      line(b, c);
      line(c, a);
    }
  }
  void face(P a, P b, P c, int tag, P color, float value = 0) {
    face(a, b, c, tag, color, color, color, value);
  }
  void quad(P a, P b, P c, P d, int tag, P color, float value = 0) {
    face(a, b, c, tag, color, value);
    face(c, d, a, tag, color, value);
  }
};
void domain(Builder& b, const Domain& side, const Eigen::VectorXd& potential, const Design& d,
            const Scene& scene, double angle, double length, float offset, double limit, bool placed) {
  bool field = scene.mode == Field;
  bool flat = scene.section;
  float h = flat ? 0 : float(length * .5);
  std::vector<P> pos;
  for (auto& v : side.nodes)
    pos.emplace_back(1000 * (v.x() * cos(angle) - v.y() * sin(angle)),
                     1000 * (v.x() * sin(angle) + v.y() * cos(angle)), h + offset);
  using Edge = std::pair<int, int>;
  struct Wall {
    int tag;
    P first, second;
    float magnitude;
  };
  std::map<Edge, Wall> edges;
  struct NodalField {
    XY weighted = XY::Zero();
    double area = 0.;
  };
  std::array<std::vector<NodalField>, FieldCoil + 1> recovered;
  auto visible = [&](const Cell& c) {
    if (c.tag == Air) return field && (side.nodes[c.id[0]].norm() - side.edge) * side.sign < -1.e-10;
    return c.tag != Coil || field || (scene.coils && !placed);
  };
  if (field && scene.smooth) {
    for (const auto& cell : side.cells) {
      if (!visible(cell)) continue;
      auto& material = recovered[cell.tag];
      if (material.empty()) material.resize(pos.size());
      const XY weighted = cell.area * cell.flux(potential);
      for (int id : cell.id) {
        material[id].weighted += weighted;
        material[id].area += cell.area;
      }
    }
  }
  for (auto& cell : side.cells) {
    int tag = cell.tag;
    if (!visible(cell)) continue;
    auto [i, j, k] = cell.id;
    P a = pos[i], u = pos[j], v = pos[k];
    double magnitude = cell.flux(potential).norm();
    bool highlight = scene.highlight && tag == Iron && magnitude > d.knee;
    P color = field ? (highlight ? P(1, .02, .1) : heatColor(magnitude / limit)) : colors[tag];
    auto shade = [&](int id) {
      if (!field || !scene.smooth || highlight) return color;
      auto& node = recovered[tag][id];
      return heatColor(node.weighted.norm() / node.area / limit);
    };
    P shades[] = {shade(i), shade(j), shade(k)};
    b.face(a, u, v, tag, shades[0], shades[1], shades[2], magnitude);
    if (!flat) {
      P z(0, 0, 2 * h);
      b.face(a - z, v - z, u - z, tag, shades[0], shades[2], shades[1], magnitude);
      for (int l = 0; l < 3; l++) {
        int x = l, y = (l + 1) % 3;
        if (cell.id[x] > cell.id[y]) std::swap(x, y);
        Edge e{cell.id[x], cell.id[y]};
        auto it = edges.find(e);
        if (it == edges.end())
          edges.emplace(e, Wall{tag, shades[x], shades[y], float(magnitude)});
        else if (it->second.tag == tag)
          edges.erase(it);
        else if (it->second.tag == Air)
          it->second = {tag, shades[x], shades[y], float(magnitude)};
      }
    }
    if (b.interval > 0) b.contours({a, u, v}, {potential[i], potential[j], potential[k]});
  }
  for (auto& [e, wall] : edges) {
    auto a = pos[e.first], c = pos[e.second], z = P(0, 0, 2 * h);
    b.face(a, c, c - z, wall.tag, wall.first, wall.second, wall.second, wall.magnitude);
    b.face(c - z, a - z, a, wall.tag, wall.second, wall.first, wall.first, wall.magnitude);
  }
}
void airGap(Builder& b, const Geometry& g, const Frame& f, double limit) {
  struct Rim {
    double angle;
    int ring;
    XY point;
    double potential;
    P position() const { return P(1000 * point.x(), 1000 * point.y(), 0); }
  };
  std::vector<Rim> rim;
  rim.reserve(g.stator.theta.size() + g.rotor.theta.size());
  for (int ring : {0, 1}) {
    auto& side = ring ? g.rotor : g.stator;
    auto& field = ring ? f.r : f.s;
    double angle = ring ? f.angle : 0.;
    for (size_t i = 0; i < side.theta.size(); ++i) {
      auto& v = side.nodes[i];
      XY p(v.x() * cos(angle) - v.y() * sin(angle), v.x() * sin(angle) + v.y() * cos(angle));
      double next = i + 1 < side.theta.size() ? side.theta[i + 1] : side.theta.front() + tau;
      double mid = .5 * (side.theta[i] + next) + angle;
      rim.push_back({std::remainder(mid, tau), ring, p, field[i]});
    }
  }
  std::sort(rim.begin(), rim.end(), [](const Rim& a, const Rim& b) {
    return std::tie(a.angle, a.ring) < std::tie(b.angle, b.ring);
  });
  const Rim* current[2]{};
  for (const auto& v : rim)
    if (!current[v.ring]) current[v.ring] = &v;
  for (auto it = rim.rbegin(); it != rim.rend(); ++it) {
    const auto& a = *it;
    const auto& u = *current[a.ring];
    const auto& v = *current[1 - a.ring];
    current[a.ring] = &a;
    const XY x = u.point - a.point, y = v.point - a.point;
    const double det = x.x() * y.y() - x.y() * y.x();
    if (std::abs(det) < 1.e-20) continue;
    const double magnitude =
        ((u.potential - a.potential) * y - (v.potential - a.potential) * x).norm() / std::abs(det);
    const P color = heatColor(magnitude / limit);
    if (det > 0)
      b.face(a.position(), u.position(), v.position(), Air, color, magnitude);
    else
      b.face(a.position(), v.position(), u.position(), Air, color, magnitude);
    b.contours({a.position(), u.position(), v.position()}, {a.potential, u.potential, v.potential});
  }
}
void conductors(Builder& b, const Design& d, const std::vector<XY>& wires, float offset, bool cut) {
  bool round = d.wireShape == "Round";
  int count = round ? 10 : 4;
  double stack = d.stack;
  if (!cut && !d.cad.isNull() && d.cad.contains("wireStack")) {
    double scale = d.stack / number(get(get(d.cad, "original"), "stack"));
    stack = scale * number(get(d.cad, "wireStack"));
    offset += float(scale * (number(get(d.cad, "wireCenter")) - axialCenter(d.cad, false)));
  }
  float x = .5 * (round ? d.diameter : d.wireWidth),
        y = .5 * (d.wireShape == "Rectangular" ? d.wireHeight : 2 * x);
  for (int slot = 0; slot < d.slots; slot++) {
    double t = d.slotAngle(slot);
    P radial(cos(t), sin(t), 0), side(-sin(t), cos(t), 0);
    for (size_t j = 0; j < wires.size(); j++) {
      int tag = (round ? 8 : 10) + (j >= wires.size() / 2);
      P c = tag % 2 ? P(.07, .68, .60) : P(.96, .49, .11);
      auto center = radial * float(wires[j].x()) + side * float(wires[j].y()) + P(0, 0, offset);
      auto edge = [&](int i, float coating = 0) {
        float w = x + coating, h = y + coating;
        return center +
               (round ? radial * float(h * cos(tau * i / count)) + side * float(w * sin(tau * i / count))
                      : radial * (i % 4 < 2 ? h : -h) + side * (i % 4 == 1 || i % 4 == 2 ? w : -w));
      };
      P h(0, 0, cut ? 0 : stack * .5);
      for (int i = 0; i < count; i++) {
        P a = edge(i), u = edge(i + 1);
        if (d.insulation > 0) {
          P e = edge(i, d.insulation), f = edge(i + 1, d.insulation);
          b.quad(e + h, f + h, u + h, a + h, tag, .35f * c, 2 * x);
          if (!cut) b.quad(f - h, e - h, a - h, u - h, tag, .35f * c, 2 * x);
        }
        if (round) b.face(center + h, a + h, u + h, tag, c, 2 * x);
        if (!cut) {
          b.quad(a + h, u + h, u - h, a - h, tag, c, 2 * x);
          if (round) b.face(center - h, u - h, a - h, tag, c, 2 * x);
        }
      }
      if (!round) {
        b.quad(edge(0) + h, edge(1) + h, edge(2) + h, edge(3) + h, tag, c, 2 * x);
        if (!cut) b.quad(edge(0) - h, edge(3) - h, edge(2) - h, edge(1) - h, tag, c, 2 * x);
      }
    }
  }
}
void ends(Builder& b, const Design& d, float offset) {
  float r = d.radius + (d.outer ? -.5 : .5) * d.depth;
  float w = std::min(float(d.depth * .18), float(.15 * tau * r / d.slots));
  for (int i = 0; i < d.slots; i++)
    for (int sign : {-1, 1}) {
      auto point = [&](int step, int corner) {
        double t = step * pi / 16, theta = d.slotAngle(i) + pi * d.span * (1 - cos(t)) / d.slots;
        float radius = r + float(w * (1.1 * cos(t) + cos(tau * corner / 8)));
        return P(radius * cos(theta), radius * sin(theta),
                 offset + sign * (d.stack * .5 + w * (.6 + 1.6 * sin(t) + sin(tau * corner / 8))));
      };
      for (int j = 0; j < 16; j++)
        for (int k = 0; k < 8; k++)
          b.quad(point(j, k), point(j, k + 1), point(j + 1, k + 1), point(j + 1, k), Coil, colors[Coil],
                 -1);
    }
}
void fieldVolume(Builder& b, Geometry& g, Scene& scene, Value& v) {
  int nt = g.nt, nr = g.nr;
  double max = std::max(1.e-9, number(v[scene.axialComponent ? "axialScale" : "scale"]));
  auto visible = [&](int k, int i, int j) {
    if (k < 0 || k >= g.nz || i < 0 || i >= nr || (scene.slice && k != scene.layer) ||
        (!scene.slice && j >= 3 * nt / 4))
      return false;
    return scene.slice || g.tags[(k * nr + i) * nt + j] != Air;
  };
  for (int k = 0; k < g.nz; k++)
    for (int i = 0; i < nr; i++)
      for (int j = 0; j < nt; j++) {
        if (!visible(k, i, j)) continue;
        auto p = [&](int a, int x, int h) {
          double t = tau * (j + a) / nt;
          return 1000.f * P(g.radii[i + x] * cos(t), g.radii[i + x] * sin(t), g.levels[k + h]);
        };
        int l = (k * nr + i) * nt + j;
        float f = scene.axialComponent ? std::abs(g.flux[l].z()) : g.flux[l].norm();
        for (int h : {0, 1}) {
          int a = 2 * h - 1;
          auto show = [&](P x, P y, P z, P u) { b.quad(x, y, z, u, g.tags[l], heatColor(f / max), f); };
          if (!visible(k + a, i, j)) show(p(0, 0, h), p(1, 0, h), p(1, 1, h), p(0, 1, h));
          if (!visible(k, i + a, j)) show(p(0, h, 0), p(1, h, 0), p(1, h, 1), p(0, h, 1));
          if (!visible(k, i, (j + nt + a) % nt)) show(p(h, 0, 0), p(h, 1, 0), p(h, 1, 1), p(h, 0, 1));
        }
      }
}
}
void buildGeometry(Session& session, Scene& scene, Array& data, Array& lines) {
  data.values.clear();
  Builder b{data, lines, scene.mesh};
  if (scene.preview) {
    auto& p = session.preview;
    double limit = 1;
    bool originals = number(p["page"]) == 3, placed = false;
    p["wire_error"] = "";
    if (!originals && scene.coils && !session.project["cad"].isNull() &&
        flag(session.project["round_wire"])) {
      try {
        Design design(session.project);
        auto wires = packWires(design);
        if (wires.size() * design.slots >= 30000)
          throw std::invalid_argument("Too many strands for the 3D view. Showing winding blocks.");
        conductors(b, design, wires, float(axialCenter(design.cad, false)), false);
        placed = true;
      } catch (const std::exception& e) {
        p["wire_error"] = e.what();
      }
    }
    for (size_t i = 0; i < session.solids.size(); i++) {
      if (originals && flag(p["isolate"]) && read<int>(p["index"]) != int(i)) continue;
      auto& s = session.solids[i];
      auto& design = session.project;
      bool rotor = s.role == 2 || s.role == 4;
      if (!originals && s.role == 3 && (!scene.coils || placed)) continue;
      std::optional<RadialTransform> transform;
      double scaleZ = 1;
      if (s.role && !design["cad"].isNull()) {
        auto& orig = design["cad"]["original"];
        auto length = rotor ? "rotorStack" : "stack";
        double stack = number(design[length]);
        scaleZ = (stack ? stack : number(design["stack"])) / number(orig[length]);
        transform.emplace(orig, rotor, flag(design["outer"]), number(design["radius"]),
                          number(design["gap"]), number(design[rotor ? "height" : "depth"]),
                          number(design[rotor ? "back" : "yoke"]));
      }
      P color = s.role == 3 ? colors[Coil] : s.role == 4 ? colors[North] : colors[Iron];
      if (originals && i == size_t(number(p["index"]))) color = P(.22, .85, .73);
      for (size_t j = 0; j + 2 < s.points.size(); j += 3) {
        auto point = [&](int k) {
          Vector v = s.points[j + k];
          for (int axis = 0; axis < 3; axis++) v[axis] -= number(p["center"].at(axis));
          if (transform) {
            v.head<2>() = (*transform)(v.head<2>());
            double center = axialCenter(design["cad"], rotor);
            v.z() = center + (v.z() - center) * scaleZ;
          }
          limit = std::max(limit, v.norm());
          return vertex(v);
        };
        b.face(point(0), point(1), point(2), 7, color, float(i + 1));
      }
    }
    scene.scale = float(1 / limit);
    return;
  }
  auto& g = *session.output.geometry;
  auto& r = session.output.data;
  Design d(session.solved);
  auto& f = g.frames.at(scene.frame);
  scene.scale =
      1 / std::max({g.stator.edge * 1000, g.rotor.edge * 1000, d.stack * .5, d.rotorStack * .5});
  if (scene.mode == Thermal) {
    auto& t = r["thermal"];
    double low = number(t["min"]), span = std::max(1.e-10, number(t["max"]) - low);
    for (auto& face : g.thermalFaces) {
      auto [i, j, k] = face;
      double v = (g.temperature[i] + g.temperature[j] + g.temperature[k]) / 3;
      b.face(1000.f * vertex(g.thermalNodes[i]), 1000.f * vertex(g.thermalNodes[j]),
             1000.f * vertex(g.thermalNodes[k]), 6, heatColor((v - low) / span), v);
    }
    return;
  }
  if (scene.mode == Volume) {
    fieldVolume(b, g, scene, r["magnetic3D"]);
    return;
  }
  double limit = std::max(1e-10, number(r["peak"]) * scene.fieldScale);
  if (scene.mode == Field) {
    if (scene.contours && !scene.mesh) {
      const double low = std::min(f.r.minCoeff(), f.s.minCoeff());
      const double high = std::max(f.r.maxCoeff(), f.s.maxCoeff());
      b.reference = .5 * (low + high);
      b.interval = std::max(1.e-12, (high - low) / (2 * scene.density));
    }
    if (scene.section && scene.rotor && scene.stator && g.gapResolved) airGap(b, g, f, limit);
  }
  float lift = scene.explode * .6f * float(d.stack + d.rotorStack);
  float rotorZ = scene.section ? 0 : float(axialCenter(d.cad, true)) + lift;
  float statorZ = scene.section ? 0 : float(axialCenter(d.cad, false)) - lift;
  if (scene.rotor) domain(b, g.rotor, f.r, d, scene, f.angle, d.rotorStack, rotorZ, limit, false);
  if (scene.stator) {
    std::vector<XY> draft;
    const auto* wires = &g.wires;
    if (scene.mode == Assembly && scene.liveWires) {
      auto edited = session.solved;
      for (auto key : {"turns", "strands", "round_wire", "wireShape", "diameter", "wireWidth",
                       "wireHeight", "insulation", "liner", "packing", "layers", "wireX", "wireY"})
        edited[key] = session.project[key];
      try {
        d = Design(edited);
        if (d.round_wire) draft = packWires(d);
      } catch (const std::exception& e) {
        session.message = e.what();
      }
      wires = &draft;
    }
    bool placed = !wires->empty() && wires->size() * d.slots < 30000;
    domain(b, g.stator, f.s, d, scene, 0, d.stack, statorZ, limit, placed);
    if (scene.mode == Assembly && scene.coils) {
      if (placed) conductors(b, d, *wires, statorZ, scene.section);
      if (!scene.section && d.cad.isNull()) ends(b, d, statorZ);
    }
  }
}
}
