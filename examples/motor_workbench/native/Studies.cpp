#include "Model.hpp"
#include <Eigen/LU>
#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <map>

namespace motor {
using Vec = Eigen::VectorXd;
using Sparse = Eigen::SparseMatrix<double>;
Value thermal(const Design& d, Geometry& g, double copper,
              const std::function<double(double, double)>& core) {
  auto& s = g.stator;
  int m = int(s.theta.size()), width = m / d.slots, nz = 4 * d.mesh;
  int rings = 0;
  while ((rings + 1) * m < int(s.nodes.size()) &&
         (s.nodes[(rings + 1) * m].norm() - s.edge) * s.sign < 1e-10)
    ++rings;
  int section = (rings + 1) * (width + 1), n = (nz + 1) * section;
  for (int k = 0; k <= nz; k++)
    for (int h = 0; h <= rings; h++)
      for (int i = 0; i <= width; i++) {
        auto p = s.nodes[h * m + i];
        g.thermalNodes.emplace_back(p.x(), p.y(), d.stack * .001 * (double(k) / nz - .5));
      }
  Vec cap = Vec::Zero(n), conv = cap, wire = cap, steel = cap;
  std::vector<Eigen::Triplet<double>> entries;
  using Face = std::array<int, 3>;
  std::map<Face, int> faces;
  double volume = 0;
  int count = 0;
  auto tet = [&](int a, int b, int c, int e, int tag) {
    std::array<int, 4> id{a, b, c, e};
    Eigen::Matrix3d edges;
    for (int i = 0; i < 3; i++) edges.row(i) = g.thermalNodes[id[i + 1]] - g.thermalNodes[a];
    double v = std::abs(edges.determinant()) / 6;
    if (v < 1.e-24) throw std::runtime_error("Degenerate thermal mesh.");
    volume += v;
    count++;
    Eigen::Matrix<double, 4, 3> grad;
    grad.bottomRows<3>() = edges.inverse().transpose();
    grad.row(0) = -grad.bottomRows<3>().colwise().sum();
    Vector lambda(d.ironK, d.ironK, d.laminated ? 3 : d.ironK);
    double capacity = 3.6e6 * d.ironDensity / 7650;
    if (tag == Coil) {
      lambda = Vector(1.5, 1.5, d.wireK * d.fill * .01);
      capacity = 1e6 * (1.6 + (d.wireCapacity - 1.6) * d.fill * .01);
    }
    if (tag == Air) {
      lambda.setConstant(.026);
      capacity = 1200;
    }
    Eigen::Matrix4d k = v * grad * lambda.asDiagonal() * grad.transpose();
    for (int i = 0; i < 4; i++) {
      int x = id[i];
      cap[x] += v * .25 * capacity;
      if (tag == Coil) wire[x] += .25 * v;
      if (tag == Iron) steel[x] += .25 * v;
      Face f{id[(i + 1) % 4], id[(i + 2) % 4], id[(i + 3) % 4]};
      std::sort(f.begin(), f.end());
      faces[f]++;
      for (int j = 0; j < 4; j++) entries.emplace_back(x, id[j], k(i, j));
    }
  };
  for (int k = 0; k < nz; k++)
    for (int h = 0; h < rings; h++)
      for (int i = 0; i < 2 * width; i++) {
        auto& cell = s.cells[2 * h * m + i];
        auto ids = cell.id;
        for (int& j : ids) j = k * section + j / m * (width + 1) + j % m;
        std::sort(ids.begin(), ids.end());
        auto [a, b, c] = ids;
        tet(a, b, c, c + section, cell.tag);
        tet(a, b, b + section, c + section, cell.tag);
        tet(a, a + section, b + section, c + section, cell.tag);
      }
  for (auto& [f, mult] : faces)
    if (mult == 1) {
      auto [a, b, c] = f;
      bool end = a / section == c / section;
      g.thermalFaces.push_back(f);
      if (!end && a % (width + 1) == b % (width + 1) && a % (width + 1) == c % (width + 1)) continue;
      auto& x = g.thermalNodes;
      double h = end ? d.ends : (a % section / (width + 1) == rings ? d.cooling : 10.);
      double fraction = h * (x[b] - x[a]).cross(x[c] - x[a]).norm() / 6;
      for (int j : f) conv[j] += fraction;
    }
  if (!wire.sum() || !steel.sum()) throw std::runtime_error("Thermal mesh misses a material.");
  wire /= wire.sum();
  steel /= steel.sum();
  Sparse K(n, n);
  K.setFromTriplets(entries.begin(), entries.end());
  Vec rise = Vec::Zero(n);
  auto duty = d.duty;
  if (!duty.size()) duty.push(list({d.seconds, d.rpm, 1.}));
  double total = 0, t = 0, balance = 0, peak = d.ambient;
  for (auto& row : duty.asArray()) total += number(row.at(0));
  Samples history{{0}, {d.ambient}, {d.ambient}, {d.ambient}};
  for (auto& row : duty.asArray()) {
    double duration = number(row.at(0)), rpm = number(row.at(1)), load = number(row.at(2));
    int steps = std::max(10, int(ceil(80 * duration / total)));
    double dt = duration / steps;
    Sparse A = K;
    A.diagonal() += conv + cap / dt;
    Eigen::SimplicialLDLT<Sparse> solver(A);
    if (solver.info() != Eigen::Success) throw std::runtime_error("Thermal factorization failed.");
    for (int j = 0; j < steps; j++) {
      double loss = copper * sq(load) * (1 + .01 * d.alpha * (d.ambient + wire.dot(rise) - 20));
      Vec source = (loss * wire + core(rpm, load) * steel) / d.slots;
      Vec next = solver.solve(source + cap.cwiseProduct(rise) / dt);
      balance = std::max(balance, std::abs(source.sum() - conv.dot(next) - cap.dot(next - rise) / dt));
      rise.swap(next);
      t += dt;
      peak = std::max(peak, d.ambient + rise.maxCoeff());
      if (!rise.allFinite() || peak > 1500)
        throw std::invalid_argument("Thermal runaway. Reduce current or duty.");
      history[0].push_back(t);
      history[1].push_back(d.ambient + wire.dot(rise));
      history[2].push_back(d.ambient + steel.dot(rise));
      history[3].push_back(d.ambient + rise.maxCoeff());
    }
  }
  auto data = list();
  for (auto& row : history) data.push(arrayOf(row));
  for (int j = 0; j < n; j++) g.temperature.push_back(d.ambient + rise[j]);
  return object({{"peak", peak},
                 {"min", d.ambient + rise.minCoeff()},
                 {"max", d.ambient + rise.maxCoeff()},
                 {"tetrahedra", count},
                 {"volume", volume * d.slots},
                 {"balance", balance * d.slots},
                 {"history", data}});
}

Value volume(const Design& d, Geometry& g, const Progress& progress) {
  Winding winding(d);
  int level = d.grid3D;
  auto& rad = g.radii;
  auto& z = g.levels;
  int nt = g.nt = d.angularCells();
  auto& inner = d.outer ? g.stator : g.rotor;
  auto& outer = d.outer ? g.rotor : g.stator;
  const auto& frame = g.snapshot;
  double theta = tau / nt, angle = frame.angle;
  auto divide = [](auto& v, double a, double b, int n) {
    for (int i = 0; i < n; i++) v.push_back(a + (b - a) * i / n);
  };
  divide(rad, 0., inner.edge, 3);
  divide(rad, inner.edge, inner.radius, 8 * level);
  divide(rad, inner.radius, outer.radius, 2 * level);
  divide(rad, outer.radius, outer.edge, 8 * level);
  divide(rad, outer.edge, outer.edge * 1.6, 4);
  rad.push_back(outer.edge * 1.6);
  const double center[] = {.001 * axialCenter(d.cad, false), .001 * axialCenter(d.cad, true)};
  const double half[] = {.0005 * d.stack, .0005 * d.rotorStack};
  double lo = std::min(center[0] - half[0], center[1] - half[1]);
  double hi = std::max(center[0] + half[0], center[1] + half[1]);
  double start = std::max(center[0] - half[0], center[1] - half[1]);
  double end = std::min(center[0] + half[0], center[1] + half[1]);
  divide(z, lo - outer.edge, lo, 4);
  if (start - lo > 1e-10) divide(z, lo, start, 3 * level);
  divide(z, start, end, 6 * level);
  if (hi - end > 1e-10) divide(z, end, hi, 3 * level);
  divide(z, hi, hi + outer.edge, 4);
  z.push_back(hi + outer.edge);
  int nr = g.nr = int(rad.size()) - 1, nz = g.nz = int(z.size()) - 1, n = nr * nt * nz;
  if (n > 1100000) throw std::invalid_argument("3D grid too large. Reduce grid level.");
  Vec mu = Vec::Ones(n), source = Vec::Zero(n), diag = source;
  g.tags.resize(n);
  g.flux.resize(n, Vector::Zero());
  for (int side = 0; side < 2; side++) {
    auto& dom = side ? g.rotor : g.stator;
    int count = side ? d.poles : d.slots;
    std::vector<std::vector<const Cell*>> sectors(count);
    auto sector = [count](double a) {
      return (int(std::floor(a * count / tau + .5)) % count + count) % count;
    };
    for (const auto& c : dom.cells) {
      if (c.tag == Air) continue;
      XY p = dom.nodes[c.id[0]] + dom.nodes[c.id[1]] + dom.nodes[c.id[2]];
      sectors[sector(std::atan2(p.y(), p.x()))].push_back(&c);
    }
    std::vector<bool> represented(count);
    bool steel = false;
    std::vector<double> current(count), loads(nr * nt), permeability(nr * nt, 1.);
    std::vector<int> tags(nt * nr), groups(nt * nr);
    for (int i = 0; i < nr; i++)
      for (int j = 0; j < nt; j++) {
        int index = i * nt + j;
        double r = (rad[i] + rad[i + 1]) * .5, a = (j + .5) * theta - (side ? angle : 0);
        if (j == 0 && progress) progress(.91 + .005 * (side + double(i) / nr), "Sampling 3D materials");
        if ((r - dom.radius) * dom.sign < 0 || (r - dom.edge) * dom.sign > 0) continue;
        XY p = polar(r, a);
        for (auto c : sectors[sector(a)]) {
          bool inside = true;
          for (int l = 0; l < 3; l++) {
            XY delta = p - dom.nodes[c->id[l]];
            if (1 - c->curl[l].y() * delta.x() + c->curl[l].x() * delta.y() < -1e-8) {
              inside = false;
              break;
            }
          }
          if (!inside) continue;
          tags[index] = c->tag;
          groups[index] = c->group;
          if (c->tag == Iron) {
            steel = true;
            double b = c->flux(side ? frame.r : frame.s).norm();
            permeability[index] =
                1 / (1 / d.mu + (d.nonlinear && b > d.knee ? .25 * sq(b - d.knee) / b : 0));
          }
          if (c->tag == North || c->tag == South) {
            permeability[index] = d.magMu;
            represented[c->group] = true;
          }
          if (c->tag == Coil || c->tag == FieldCoil) {
            loads[index] = r * (rad[i + 1] - rad[i]);
            current[c->group] += loads[index];
            represented[c->group] = true;
          }
          break;
        }
      }
    if (!steel) throw std::invalid_argument("3D grid missed a core. Increase grid level.");
    if ((!side || d.kind == "wound" || d.kind == "surface" || d.kind == "buried") &&
        std::find(represented.begin(), represented.end(), false) != represented.end())
      throw std::invalid_argument("3D grid missed a winding or magnet. Increase grid level.");
    bool packed = !side && !g.wires.empty();
    if (packed) {
      std::vector<std::vector<std::pair<XY, int>>> cells(count);
      for (int i = 0; i < nr; ++i)
        for (int j = 0; j < nt; ++j) {
          int l = i * nt + j;
          if (tags[l] != Coil) continue;
          int group = groups[l];
          double a = (j + .5) * theta - d.slotAngle(group);
          cells[group].emplace_back(polar(500 * (rad[i] + rad[i + 1]), a), l);
        }
      std::fill(loads.begin(), loads.end(), 0.);
      for (int group = 0; group < count; ++group) {
        const auto& candidates = cells[group];
        for (size_t k = 0; k < g.wires.size(); ++k) {
          auto distance = [&](const auto& c) { return (c.first - g.wires[k]).squaredNorm(); };
          auto closest =
              std::min_element(candidates.begin(), candidates.end(),
                               [&](const auto& a, const auto& b) { return distance(a) < distance(b); });
          const auto& phase = k < g.wires.size() / 2 ? winding.out[group] : winding.in[group];
          loads[closest->second] += mu0 * phase.dot(g.snapshotCurrent) / d.strands;
        }
      }
    }
    double field = 0;
    for (int i = 0; i < nr; i++) {
      double r = (rad[i] + rad[i + 1]) * .5, dr = rad[i + 1] - rad[i], sum = 0, average = 0;
      for (int j = 0; j < nt; j++) {
        int l = i * nt + j, k = groups[l];
        if (!packed && loads[l])
          loads[l] *= mu0 *
                      (side ? d.field * (k % 2 ? -1. : 1.)
                            : d.turns * (winding.out[k] + winding.in[k]).dot(g.snapshotCurrent)) /
                      current[k];
        sum += loads[l];
      }
      sum /= nt;
      std::vector<double> hr(nt);
      double integral = 0;
      for (int j = 0; j < nt; j++) {
        double f = loads[i * nt + j] - sum;
        hr[j] = -integral - .5 * f;
        average += hr[j] / nt;
        integral += f;
      }
      for (int j = 0; j < nt; j++) {
        int l = i * nt + j, tag = tags[l];
        double radial = (hr[j] - average) / dr;
        if (tag == North || tag == South)
          radial += d.br * (1 + .01 * d.brSlope * (d.magTemp - 20)) * (tag == North ? 1 : -1) / d.magMu;
        for (int k = 0; k < nz; k++) {
          if (std::abs(.5 * (z[k] + z[k + 1]) - center[side]) > half[side]) continue;
          int index = k * nr * nt + l;
          if (tag) {
            g.tags[index] = tag;
            mu[index] = permeability[l];
          }
          g.flux[index] += Vector(radial, (field + .5 * sum) / (r * theta), 0);
        }
      }
      field += sum;
    }
  }
  struct Link {
    int a, b, dir;
    double k, drop, area;
  };
  std::vector<Link> links;
  links.reserve(3 * n);
  for (int k = 0; k < nz; k++)
    for (int i = 0; i < nr; i++)
      for (int j = 0; j < nt; j++) {
        int a = (k * nr + i) * nt + j;
        double dr = rad[i + 1] - rad[i], dz = z[k + 1] - z[k], ds = .5 * (rad[i] + rad[i + 1]) * theta;
        auto connect = [&](int b, int dir, double area, double w, double h) {
          double conduct = 2 * area / (w / mu[a] + h / mu[b]);
          double drop = .5 * (g.flux[a][dir] * w + g.flux[b][dir] * h);
          links.push_back({a, b, dir, conduct, drop, area});
          diag[a] += conduct;
          diag[b] += conduct;
          source[a] -= conduct * drop;
          source[b] += conduct * drop;
        };
        if (i + 1 < nr) connect(a + nt, 0, rad[i + 1] * theta * dz, dr, rad[i + 2] - rad[i + 1]);
        connect(a + (j + 1 == nt ? 1 - nt : 1), 1, dr * dz, ds, ds);
        if (k + 1 < nz) connect(a + nt * nr, 2, dr * ds, dz, z[k + 2] - z[k + 1]);
      }
  Vec x = Vec::Zero(n), res = source, p = res.cwiseQuotient(diag), y(n);
  double init = p.dot(res), norm = init;
  int iteration = 0;
  for (; norm > init * 1e-16 && iteration < 6000; iteration++) {
    if (progress && iteration % 16 == 0)
      progress(.92 + .03 * iteration / 6000, "3D magnetic iteration " + std::to_string(iteration));
    y.setZero();
    for (auto& l : links) {
      double v = l.k * (p[l.a] - p[l.b]);
      y[l.a] += v;
      y[l.b] -= v;
    }
    double alpha = norm / p.dot(y);
    x += alpha * p;
    res -= alpha * y;
    Vec v = res.cwiseQuotient(diag);
    double next = res.dot(v);
    p = v + (next / norm) * p;
    norm = next;
  }
  if (!x.allFinite() || norm > init * 1e-16)
    throw std::runtime_error("3D magnetic flux did not converge.");
  std::fill(g.flux.begin(), g.flux.end(), Vector::Zero());
  for (auto& l : links) {
    double b = .5 * l.k * (l.drop + x[l.a] - x[l.b]) / l.area;
    g.flux[l.a][l.dir] += b;
    g.flux[l.b][l.dir] += b;
  }
  double peak = 0, axial = 0, sat = 0, steel = 0;
  Value height = list();
  for (int k = 0; k < nz; k++) {
    height.push(500 * (z[k] + z[k + 1]));
    for (int i = 0; i < nr; i++)
      for (int j = 0; j < nt; j++) {
        int a = (k * nr + i) * nt + j;
        if (g.tags[a] != Iron) continue;
        double v = (sq(rad[i + 1]) - sq(rad[i])) * (z[k + 1] - z[k]), b = g.flux[a].norm();
        steel += v;
        if (b > d.knee) sat += v;
        peak = std::max(peak, b);
        axial = std::max(axial, std::abs(g.flux[a].z()));
      }
  }
  if (steel <= 0) throw std::invalid_argument("3D grid missed the steel. Increase grid level.");
  Value radial = list(), vertical = list();
  int gap = 3 + 8 * level + level;
  for (int k = 0; k < nz; k++) {
    double r2 = 0, z2 = 0;
    for (int i = gap - 1; i <= gap; ++i)
      for (int j = 0; j < nt; ++j) {
        auto& f = g.flux[(k * nr + i) * nt + j];
        r2 += sq(f.x());
        z2 += sq(f.z());
      }
    radial.push(sqrt(r2 / (2 * nt)));
    vertical.push(sqrt(z2 / (2 * nt)));
  }
  return object({{"steelModel", d.nonlinear ? "Frozen secant" : "Linear"},
                 {"cells", n},
                 {"degrees", angle * d.cycles() * 180 / pi},
                 {"peak", peak},
                 {"axialPeak", axial},
                 {"aboveKneePct", 100 * sat / steel},
                 {"scale", peak},
                 {"axialScale", axial},
                 {"residual", init ? sqrt(norm / init) : 0.},
                 {"iterations", iteration},
                 {"profile", object({{"z_mm", height}, {"radial_T", radial}, {"axial_T", vertical}})}});
}
}
