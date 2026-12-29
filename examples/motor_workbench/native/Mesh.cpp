#include "Model.hpp"
namespace motor {
Domain::Domain(const Design& d, bool rotor) {
  sign = rotor == d.outer ? 1 : -1;
  radius = .001 * (d.radius + (rotor ? sign * d.gap : 0));
  int n = rotor ? d.poles : d.slots;
  int level = d.mesh, target = std::max(8, (144 + n - 1) / n) * level;
  bool measured = !d.cad.isNull();
  double f = measured ? .5 : .01 * (rotor ? d.arc : d.width);
  int side = std::max(2, int(std::nearbyint((1 - f) * target / 2)));
  int middle = std::max(4, 2 * int(std::nearbyint(f * target / 2)));
  int per = 2 * side + middle, m = n * per;
  std::vector<double> u;
  for (int i = 0; i < side; i++) u.push_back(-.5 + (1 - f) * .5 * i / side);
  for (int i = 0; i < middle; i++) u.push_back(f * (double(i) / middle - .5));
  for (int i = 0; i < side; i++) u.push_back(f * .5 + (1 - f) * .5 * i / side);
  std::vector<double> z{0.};
  std::vector<int> layers;
  auto add = [&](double h, int steps, int material) {
    double base = z.back();
    for (int i = 1; i <= steps; i++) {
      z.push_back(base + h * i / steps);
      layers.push_back(material);
    }
  };
  double bridge = d.kind == "buried" ? d.bridge : 0;
  if (measured) {
    add(rotor ? d.height : d.depth, (rotor ? 4 : 8) * level, Air);
  } else if (rotor) {
    if (bridge) add(bridge, level, Iron);
    add(d.height, 2 * level, -1);
  } else {
    double tip = d.depth * d.tip * .01, shoulder = d.depth * d.shoulder * .01;
    if (tip) add(tip, level, -2);
    add(shoulder, (n == 3 ? 10 : 2) * level, -1);
    add(d.depth - tip - shoulder - d.fillet, 3 * level, -1);
    if (d.fillet) add(d.fillet, 2 * level, -1);
  }
  add(rotor ? d.back : d.yoke, 2 * level, Iron);
  edge = radius + .001 * sign * z.back();
  add(edge * (sign > 0 ? 1000 : 800), 3 * level, Air);
  for (double depth : z) {
    double t = measured ? 0
               : rotor  ? (d.root * .01 - 1) * std::clamp((depth - bridge) / d.height, 0., 1.)
                        : d.slot(depth) / f - 1;
    double r = radius + .001 * sign * depth;
    for (int i = 0; i < m; i++) {
      double a = u[i % per],
             shift = std::copysign(std::min(std::abs(a), (.5 - std::abs(a)) * f / (1 - f)), a);
      double angle = tau / n * (i / per + a + t * shift);
      if (depth == 0) theta.push_back(angle);
      nodes.push_back(polar(r, angle));
    }
  }
  size = int(nodes.size()) - (sign > 0 ? m : 0);
  for (int j = 0; j < int(layers.size()); j++)
    for (int i = 0; i < m; i++) {
      int tag = layers[j], g = i / per, k = i % per;
      bool inside = k >= side && k < side + middle;
      if (tag < 0) {
        if (!rotor)
          tag = inside ? (tag == -2 ? Air : Coil) : Iron;
        else if (d.kind == "surface" || d.kind == "buried")
          tag = inside ? (g % 2 ? South : North) : (bridge ? Iron : Air);
        else
          tag = inside ? Iron : (d.kind == "wound" ? FieldCoil : Air);
      }
      if (tag == FieldCoil && k < side) g = (g + n - 1) % n;
      int a = j * m + i, b = j * m + (i + 1) % m;
      cells.push_back({{a, b, a + m}, tag, g});
      cells.push_back({{b, b + m, a + m}, tag, g});
    }
  if (!d.cad.isNull()) importGeometry(*this, d, rotor);
  for (auto& c : cells) {
    double twice = 0;
    for (int i = 0; i < 3; i++) {
      XY e = nodes[c.id[(i + 1) % 3]] - nodes[c.id[(i + 2) % 3]];
      twice += nodes[c.id[i]].x() * e.y();
      c.curl[i] = -e;
    }
    if (twice * sign >= -1e-20)
      throw std::invalid_argument("Inverted mesh element. Reduce the taper or refine the mesh.");
    for (auto& v : c.curl) v /= twice;
    c.area = std::abs(twice) * .5;
  }
}
Contour slotOutline(const Design& d) {
  if (!d.slotProfiles.empty()) return d.slotProfiles.front();
  Contour shape;
  double start = d.depth * d.tip * .01;
  auto wall = [&](double z, int side) {
    return polar(d.radius + (d.outer ? -z : z), side * pi * d.slot(z) / d.slots);
  };
  for (int j = 0; j < 64; ++j) {
    double a = start + (d.depth - start) * j / 64;
    double b = start + (d.depth - start) * (j + 1) / 64;
    for (int side : {-1, 1}) shape.add(wall(a, side), wall(b, side));
  }
  for (double z : {start, d.depth}) {
    double r = d.radius + (d.outer ? -z : z);
    double angle = pi * d.slot(z) / d.slots;
    for (int i = -8; i < 8; ++i) shape.add(polar(r, angle * i / 8), polar(r, angle * (i + 1) / 8));
  }
  return shape;
}
namespace {
bool fits(const Contour& slot, const XY& p, const XY& half, bool round) {
  if ((p - half - slot.lo).minCoeff() < -1e-8 || (slot.hi - p - half).minCoeff() < -1.e-8 ||
      !slot.contains(p))
    return false;
  for (const auto& edge : slot.edges) {
    XY a = edge.head<2>() - p, b = edge.tail<2>() - p;
    if ((a.cwiseMin(b).array() >= half.array() - 1e-8).any() ||
        (a.cwiseMax(b).array() <= -half.array() + 1e-8).any())
      continue;
    XY v = b - a;
    if (round) {
      double t = std::clamp(-a.dot(v) / std::max(1e-20, v.squaredNorm()), 0., 1.);
      if ((a + t * v).squaredNorm() < sq(half.x() - 1e-8)) return false;
    } else {
      XY normal(-v.y(), v.x());
      if (std::abs(a.dot(normal)) < normal.cwiseAbs().dot(half) - 1e-10) return false;
    }
  }
  return true;
}
}
std::vector<XY> packWires(const Design& d) {
  double width = d.wireShape == "Round" ? d.diameter : d.wireWidth;
  double height = d.wireShape == "Rectangular" ? d.wireHeight : width;
  double dx = width + 2 * d.insulation, dy = height + 2 * d.insulation;
  bool stagger = d.packing == "Staggered" && d.wireShape == "Round";
  double pitch = dy * (stagger ? sqrt(.75) : 1);
  int count = d.turns * d.strands;
  if (count > 25000 || 2. * count * d.slots > 250000)
    throw std::invalid_argument("Reduce the number of strands.");
  auto slot = slotOutline(d);
  for (const auto& profile : d.slotProfiles) {
    slot.lo = slot.lo.cwiseMax(profile.lo);
    slot.hi = slot.hi.cwiseMin(profile.hi);
  }
  XY half(.5 * dy + d.liner, .5 * dx + d.liner);
  bool round = d.wireShape == "Round";
  double sign = d.outer ? -1. : 1.;
  double start = d.outer ? slot.hi.x() - half.x() : slot.lo.x() + half.x();
  double end = d.outer ? slot.lo.x() + half.x() : slot.hi.x() - half.x();
  double extent = slot.hi.y() - slot.lo.y();
  if (std::max(0., sign * (end - start)) * extent > 500000 * pitch * dx)
    throw std::invalid_argument("Excessive wire grid size.");
  std::vector<XY> best;
  for (int sample = 0; sample < 20; sample++) {
    std::vector<XY> points;
    for (int row = 0;; row++) {
      double z = start + sign * (row + .1 * (sample / 2)) * pitch;
      if (sign * (z - end) > 1e-8) break;
      double shift = .5 * ((int(stagger) * row + sample) % 2) * dx;
      int first = int(std::ceil((slot.lo.y() + half.y() - shift - 1.e-8) / dx));
      int last = int(std::floor((slot.hi.y() - half.y() - shift + 1.e-8) / dx));
      for (int i = first; i <= last; ++i) {
        XY p(z, i * dx + shift);
        if (fits(slot, p, half, round) &&
            std::all_of(d.slotProfiles.begin(), d.slotProfiles.end(),
                        [&](const auto& profile) { return fits(profile, p, half, round); }))
          points.push_back(p);
        if (points.size() > 100000) throw std::invalid_argument("Excessive wire grid size.");
      }
    }
    if (points.size() > best.size()) best = std::move(points);
    if (best.size() >= 2 * count) break;
  }
  if (best.size() < 2 * count)
    throw std::invalid_argument("Conductors and insulation do not fit. Reduce turns or wire size.");
  bool lateral = d.layers == "Left first" || d.layers == "Right first";
  bool reverse = d.layers == "Right first" || d.layers == "Outer first";
  std::sort(best.begin(), best.end(), [&](const XY& a, const XY& b) {
    int i = lateral ? 1 : 0;
    return a[i] == b[i] ? a[1 - i] < b[1 - i] : reverse ? a[i] > b[i] : a[i] < b[i];
  });
  best.erase(best.begin() + count, best.end() - count);
  if (!d.wireX && !d.wireY) return best;
  for (auto& p : best) {
    p += XY(d.wireY, d.wireX);
    if (!fits(slot, p, half, round))
      throw std::invalid_argument("Wire shift crosses the slot liner. Reduce the shift.");
    for (const auto& profile : d.slotProfiles)
      if (!fits(profile, p, half, round))
        throw std::invalid_argument("Wire placement does not fit every imported slot.");
  }
  return best;
}
}
