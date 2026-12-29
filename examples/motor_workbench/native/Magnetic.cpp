#include "Model.hpp"
#include <Eigen/SparseCholesky>
#include <Eigen/Cholesky>

namespace motor {
namespace {
using Sparse = Eigen::SparseMatrix<double>;
using Triplet = Eigen::Triplet<double>;
using Vec = Eigen::VectorXd;
struct Reduced {
  Matrix k, b, extension, part;
  Matrix expand(const Matrix& a, const Matrix& i) const {
    Matrix x(a.rows() + part.rows(), a.cols());
    x.topRows(a.rows()) = a;
    x.bottomRows(part.rows()).noalias() = extension * a + part * i;
    return x;
  }
};
int symmetry(const Design& d, const Winding& w) {
  if (!d.cad.isNull()) return 1;
  int n = std::gcd(d.slots, d.poles);
  for (int r = n; r >= 2; r--)
    if (n % r == 0) {
      int sign = (d.poles / r) % 2 ? -1 : 1;
      bool ok = true;
      for (int i = d.slots / r; i < d.slots; i++) {
        int j = i - d.slots / r;
        if (w.out[i] != sign * w.out[j] || w.in[i] != sign * w.in[j]) {
          ok = false;
          break;
        }
      }
      if (ok) return r;
    }
  return 1;
}
struct System {
  const Domain& dom;
  int repeats, polarity, m, n;
  Matrix cosine, sine, boundary, source;
  Sparse stiff;
  Reduced linear;
  std::vector<Cell> cells;
  double knee;
  int index(int i) const { return i / (repeats * m) * m + i % m; }
  int phase(int i) const { return (i / m % repeats) % 2 ? polarity : 1; }
  System(const Design& d, const Winding& w, const Domain& domain, const std::vector<XY>& wires,
         bool rotor, int count, const std::vector<int>& harmonic, const Vec& diag)
      : dom(domain),
        repeats(count),
        polarity((d.poles / count) % 2 ? -1 : 1),
        m(int(dom.theta.size()) / count),
        n(dom.size / count),
        knee(d.knee) {
    source = Matrix::Zero(n, rotor ? 1 : 3);
    std::vector<Triplet> a;
    std::vector<double> area(rotor ? d.poles : d.slots);
    double br = d.br * (1 + .01 * d.brSlope * (d.magTemp - 20));
    for (auto& c : dom.cells)
      if (c.tag == Coil || c.tag == FieldCoil) area[c.group] += c.area;
    const int stride = m * count;
    for (auto c : dom.cells) {
      if (c.id[0] % stride >= m && c.id[2] % stride >= m) continue;
      if ((c.id[2] % stride) >= m) continue;
      if (c.id[0] > c.id[2] && c.id[0] % stride == 0 && count > 1) continue;
      XY direction = XY::Zero();
      for (int id : c.id) direction += dom.nodes[id];
      bool pm = c.tag == North || c.tag == South;
      if (pm) direction.normalize();
      for (int j = 0; j < 3; j++) {
        c.curl[j] *= phase(c.id[j]);
        c.id[j] = index(c.id[j]);
      }
      double nu = c.tag == Iron ? 1 / d.mu : pm ? 1 / d.magMu : 1.;
      for (int j = 0; j < 3; j++) {
        int id = c.id[j];
        if (id >= n) continue;
        for (int k = 0; k < 3; k++)
          if (c.id[k] < n) a.emplace_back(id, c.id[k], nu * c.area * c.curl[j].dot(c.curl[k]));
        if (pm)
          source(id, 0) += c.area * c.curl[j].dot(direction) * br * (c.tag == North ? 1 : -1) / d.magMu;
      }
      if (c.tag == Iron) cells.push_back(c);
    }
    for (size_t i = 0; i < dom.cells.size(); i++) {
      auto& c = dom.cells[i];
      if (c.tag != FieldCoil && (c.tag != Coil || !wires.empty())) continue;
      for (int id : c.id)
        if (id % stride < m) {
          double wt = mu0 * c.area / (3 * area.at(c.group));
          if (rotor)
            source(index(id), 0) += wt * d.field * (c.group % 2 ? -1 : 1);
          else
            source.row(index(id)) += wt * d.turns * (w.out[c.group] + w.in[c.group]).transpose();
        }
    }
    if (!rotor && !wires.empty()) {
      for (int g = 0; g < d.slots; g++) {
        const double t = d.slotAngle(g);
        for (size_t i = 0; i < wires.size(); i++) {
          XY p = .001 * (wires[i].x() * polar(1, t) + wires[i].y() * polar(1, t + pi / 2));
          bool found = false;
          for (const auto& c : dom.cells) {
            if (c.tag != Coil || c.group != g) continue;
            Vector weights;
            for (int j = 0; j < 3; ++j) {
              XY delta = p - dom.nodes[c.id[j]];
              weights[j] = 1. - c.curl[j].y() * delta.x() + c.curl[j].x() * delta.y();
            }
            if (weights.minCoeff() < -1.e-8) continue;
            for (int j = 0; j < 3; j++)
              if (c.id[j] % stride < m)
                source.row(index(c.id[j])) += mu0 / d.strands * weights[j] *
                                              (2 * i < wires.size() ? w.out[g] : w.in[g]).transpose();
            found = true;
            break;
          }
          if (!found) throw std::invalid_argument("A placed conductor is outside the slot.");
        }
      }
    }
    stiff.resize(n, n);
    stiff.setFromTriplets(a.begin(), a.end());
    cosine.resize(harmonic.size(), m);
    sine.resize(harmonic.size(), m);
    for (int i = 0; i < m; i++) {
      double t = dom.theta[i], left = i ? t - dom.theta[i - 1] : t + tau - dom.theta.back();
      double right = i + 1 < stride ? dom.theta[i + 1] - t : dom.theta.front() + tau - t;
      for (int j = 0; j < int(harmonic.size()); j++) {
        int k = harmonic[j];
        Complex v = (left + right) / (2 * tau);
        if (k) {
          auto z = [&](double x) { return std::polar(1., -k * x); };
          v = ((z(t) - z(t - left)) / left - (z(t + right) - z(t)) / right) / (tau * k * k);
        }
        cosine(j, i) = v.real() * sqrt(count);
        sine(j, i) = v.imag() * sqrt(count);
      }
    }
    boundary =
        cosine.transpose() * diag.asDiagonal() * cosine + sine.transpose() * diag.asDiagonal() * sine;
    linear = reduce(stiff, source);
  }
  Reduced reduce(const Sparse& k, const Matrix& b) const {
    int l = n - m;
    Sparse off = k.bottomLeftCorner(l, m), inner = k.bottomRightCorner(l, l);
    Eigen::SimplicialLDLT<Sparse> solver(inner);
    if (solver.info() != Eigen::Success) throw std::runtime_error("Singular magnetic mesh.");
    Reduced r;
    r.extension = solver.solve(-Matrix(off));
    r.part = solver.solve(b.bottomRows(l));
    r.k = boundary + Matrix(k.topLeftCorner(m, m)) + off.transpose() * r.extension;
    r.b = b.topRows(m) - off.transpose() * r.part;
    return r;
  }
  Vec expand(const Vec& v) const {
    Vec x = Vec::Zero(dom.nodes.size());
    for (int j = 0; j < dom.size; j += m) x.segment(j, m) = phase(j) * v.segment(index(j), m);
    return x;
  }
  double energy(const Vec& x, const Vec& load) const {
    double e = x.dot(.5 * (stiff * x) - load) + .5 * x.head(m).dot(boundary * x.head(m));
    for (auto& c : cells) {
      double h = c.flux(x).norm() - knee;
      if (h > 0) e += c.area * h * h * h / 12;
    }
    return e;
  }
  Reduced tangent(const Vec& x, const Vec& load) const {
    std::vector<Triplet> entries;
    Vec b = load;
    for (auto& c : cells) {
      XY f = c.flux(x);
      double mag = f.norm(), h = mag - knee;
      if (h <= 0) continue;
      f /= mag;
      double g = .25 * h * h / mag;
      for (int i = 0; i < 3; i++) {
        double v = c.curl[i].dot(f);
        b[c.id[i]] -= .25 * c.area * h * h * v;
        for (int j = 0; j < 3; j++) {
          double k = c.area * (g * c.curl[i].dot(c.curl[j]) + (.5 * h - g) * v * c.curl[j].dot(f));
          entries.emplace_back(c.id[i], c.id[j], k);
          b[c.id[i]] += k * x[c.id[j]];
        }
      }
    }
    Sparse extra(n, n);
    extra.setFromTriplets(entries.begin(), entries.end());
    return reduce(stiff + extra, b);
  }
};
struct Fields {
  Matrix a, b;
};
struct Machine {
  std::vector<int> harmonics;
  Vec diag, cross;
  double width;
  std::unique_ptr<System> s, r;
  bool nonlinear;
  Machine(const Design& d, const Winding& w, Geometry& g) : nonlinear(d.nonlinear) {
    int repeat = magneticSectors(d, w, g);
    int order = 2 * int(std::max(g.stator.theta.size(), g.rotor.theta.size()));
    width = std::abs(log(g.stator.radius / g.rotor.radius));
    for (int k = (d.poles / repeat) % 2 ? repeat / 2 : 0; k <= order; k += repeat)
      harmonics.push_back(k);
    diag.resize(harmonics.size());
    cross.resize(harmonics.size());
    for (int i = 0; i < diag.size(); i++) {
      int k = harmonics[i];
      diag[i] = k ? 2 * tau * k / tanh(k * width) : tau / width;
      cross[i] = k ? -2 * tau * k / sinh(k * width) : -tau / width;
    }
    s = std::make_unique<System>(d, w, g.stator, g.wires, false, repeat, harmonics, diag);
    r = std::make_unique<System>(d, w, g.rotor, g.wires, true, repeat, harmonics, diag);
  }
  Matrix coupling(double angle) const {
    Matrix re(r->cosine.rows(), r->m), im(r->cosine.rows(), r->m);
    for (int i = 0; i < cross.size(); i++) {
      double x = angle * harmonics[i], u = cos(x) * cross[i], v = sin(x) * cross[i];
      re.row(i) = u * r->cosine.row(i) + v * r->sine.row(i);
      im.row(i) = u * r->sine.row(i) - v * r->cosine.row(i);
    }
    return s->cosine.transpose() * re + s->sine.transpose() * im;
  }
  Fields coupled(const Matrix& c, const Reduced& l, const Reduced& q, const Matrix& i) const {
    int m = s->m, n = r->m;
    Matrix k(m + n, m + n), b(n + m, i.cols()), one = Matrix::Ones(1, i.cols());
    k.topLeftCorner(m, m) = l.k;
    k.bottomRightCorner(n, n) = q.k;
    k.bottomLeftCorner(n, m) = c.transpose();
    b.topRows(m) = l.b * i;
    b.bottomRows(n) = q.b * one;
    Eigen::LLT<Matrix> chol(k);
    if (chol.info() != Eigen::Success) throw std::runtime_error("Air gap factorization failed.");
    chol.solveInPlace(b);
    return {l.expand(b.topRows(m), i), q.expand(b.bottomRows(n), one)};
  }
  Fields solve(const Matrix& c, const Matrix& i) const {
    auto f = coupled(c, s->linear, r->linear, i);
    if (!nonlinear) return f;
    for (int col = 0; col < i.cols(); col++) {
      auto a = f.a.col(col), b = f.b.col(col);
      Vec ls = s->source * i.col(col), lr = r->source.col(0);
      auto energy = [&](const Vec& x, const Vec& y) {
        return s->energy(x, ls) + r->energy(y, lr) + x.head(s->m).dot(c * y.head(r->m));
      };
      for (int iteration = 0;; iteration++) {
        if (iteration >= 35) throw std::runtime_error("Nonlinear steel did not converge.");
        auto y = coupled(c, s->tangent(a, ls), r->tangent(b, lr), Matrix::Ones(1, 1));
        Vec da = y.a.col(0) - a, db = y.b.col(0) - b;
        if (std::max(da.cwiseAbs().maxCoeff(), db.cwiseAbs().maxCoeff()) < 1.e-10) break;
        double e = energy(a, b), step = 1.;
        while (energy(a + step * da, b + step * db) > e + 1.e-16) {
          step *= .5;
          if (step < 1e-7) throw std::runtime_error("Nonlinear steel line search stalled.");
        }
        a += step * da;
        b += step * db;
      }
    }
    return f;
  }
};
}
int magneticSectors(const Design& d, const Winding& w, const Geometry& g) {
  const int count = symmetry(d, w);
  for (const Domain* side : {&g.stator, &g.rotor}) {
    const auto columns = side->theta.size() / count;
    const int rows = side->size / count;
    if (double(columns) * rows > (d.nonlinear ? 5000000 : 14000000))
      throw std::invalid_argument("Air gap matrix too large. Reduce mesh level.");
  }
  return count;
}
Cycle magnetic(const Design& d, const Winding& w, Geometry& g, const Progress& progress) {
  if (d.round_wire) g.wires = packWires(d);
  Machine m(d, w, g);
  auto& s = *m.s;
  auto& r = *m.r;
  const int n = d.samples;
  const double scale = d.overlap() * s.repeats / mu0;
  Cycle out;
  double offset = 0;
  if (d.kind == "reluctance") {
    Matrix basis(3, 2);
    basis << 1, 0, -.5, sqrt(.75), -.5, -sqrt(.75);
    Matrix inductance = basis.transpose() * s.source.transpose() * m.solve(m.coupling(0), basis).a;
    offset = .5 * atan2(2 * inductance(0, 1), inductance(0, 0) - inductance(1, 1));
  } else if (d.kind != "switched") {
    Vector l = s.source.transpose() * m.solve(m.coupling(0), Vector::Zero()).a;
    offset = atan2(sqrt(.75) * (l[1] - l[2]), l[0] - .5 * (l[1] + l[2]));
  }
  std::vector<XY> low(3 * g.stator.cells.size(), XY::Constant(1e100)),
      high(low.size(), XY::Constant(-1e100));
  int stride = 1;
  while (n % stride || double(n / stride) * (g.stator.nodes.size() + g.rotor.nodes.size()) > 8000000)
    ++stride;
  for (auto key : {"stator", "rotor"})
    out.saturation[key] = object({{"maxPct", 0.}, {"meanPct", 0.}, {"degrees", 0.}, {"peak", 0.}});
  out.saturation["knee"] = d.knee;
  out.saturation["nonlinear"] = d.nonlinear;
  int snapshot = d.magnetic3D ? int(n * d.angle3D / 360.) % n : -1;
  for (int j = 0; j < n; j++) {
    if (progress)
      progress(.02 + .88 * j / n, "Magnetic field " + std::to_string(j + 1) + " / " + std::to_string(n));
    double angle = tau * (j + .5) / n, t = angle / d.cycles();
    Vector axis, q, unit;
    for (int k = 0; k < 3; k++) {
      double a = angle + offset - tau * k / 3;
      axis[k] = cos(a);
      q[k] = -sin(a);
      unit[k] = -sin(a + d.advance * pi / 180);
    }
    if (d.drive == "six") {
      static constexpr int states[][3] = {{1, 0, -1}, {0, 1, -1}, {-1, 1, 0},
                                          {-1, 0, 1}, {0, -1, 1}, {1, -1, 0}};
      int k = (int(floor((angle + offset + pi * .5 + d.advance * pi / 180) * 3 / pi + 1e-10)) + 12) % 6;
      for (int i = 0; i < 3; i++) unit[i] = states[k][i];
    } else if (d.drive == "pulse") {
      double best = tau;
      for (int i = 0; i < 3; i++) {
        double h = fmod(
            (i + .5) * tau * d.poles / d.slots - angle - d.advance * pi / 180 + 1e-10 + 3 * tau, tau);
        if (h < best) {
          best = h;
          unit = Vector::Unit(i);
        }
      }
    }
    if (j == snapshot) g.snapshotCurrent = unit * d.current;
    out.unit.push_back(unit);
    out.qAxis.push_back(q);
    out.direct.push_back(axis.dot(unit) * d.current * 2 / 3);
    out.quadrature.push_back(q.dot(unit) * d.current * 2 / 3);
    int loads = d.drive != "pulse" && (d.drive != "sine" || d.advance) ? 4 : 3;
    Matrix i = Matrix::Zero(3, loads);
    i.col(1) = unit * (d.current * .5);
    i.col(2) = unit * d.current;
    if (loads == 4) i.col(3) = q * d.current;
    Fields sol = m.solve(m.coupling(t), i);
    Matrix ar = s.cosine * sol.a.topRows(s.m), ai = s.sine * sol.a.topRows(s.m);
    Matrix br = r.cosine * sol.b.topRows(r.m), bi = r.sine * sol.b.topRows(r.m);
    Matrix linkage = scale * s.source.transpose() * sol.a;
    for (int k = 0; k < 3; k++) out.link[k].push_back(linkage.col(k));
    Vec torque = Vec::Zero(loads);
    Frame frame;
    frame.index = j;
    frame.angle = t;
    int gapCount = 2 * (m.harmonics.back() + 1);
    if (j % stride == 0) frame.gap.resize(gapCount);
    for (int h = 0; h < int(m.harmonics.size()); h++) {
      int k = m.harmonics[h];
      Complex rot = std::polar(1., -k * t);
      for (int col = 0; col < loads; col++) {
        Complex x(ar(h, col), ai(h, col)), y = rot * Complex(br(h, col), bi(h, col));
        torque[col] -= scale * k * m.cross[h] * std::imag(std::conj(x) * y);
        if (col == 2 && k && !frame.gap.empty()) {
          Complex coeff = (x + y) * Complex(0, k) * sqrt(double(s.repeats)) /
                          (cosh(.5 * k * m.width) * sqrt(g.stator.radius * g.rotor.radius));
          Complex step = std::polar(1., tau * k / gapCount);
          for (auto& v : frame.gap) {
            v += coeff.real();
            coeff *= step;
          }
        }
      }
    }
    out.qTorque.push_back(torque[loads - 1] - torque[0]);
    out.torque.push_back(torque.head<3>());
    for (int side = 0; side < 2; side++) {
      auto& sys = side ? r : s;
      auto& sat = out.saturation[side ? "rotor" : "stator"];
      double peak = 0, over = 0, mass = 0;
      std::vector<std::pair<double, double>> area;
      for (int k = side ? 2 : 0; k < 3; k++) {
        Vec x = sys.expand((side ? sol.b : sol.a).col(k));
        int p = 0;
        for (auto& c : sys.dom.cells) {
          if (c.tag != Iron) continue;
          XY f = c.flux(x);
          if (!side) {
            int idx = 3 * (p++) + k;
            low[idx] = low[idx].cwiseMin(f);
            high[idx] = high[idx].cwiseMax(f);
          }
          if (k != 2) continue;
          double b = f.norm();
          peak = std::max(peak, b);
          if (b > d.knee) over += c.area;
          mass += c.area;
          area.emplace_back(b, c.area);
        }
        if (k == 2 && (j == snapshot || !frame.gap.empty())) (side ? frame.r : frame.s) = std::move(x);
      }
      if (!mass) throw std::invalid_argument("No steel in magnetic mesh.");
      std::sort(area.begin(), area.end());
      double weight = 0;
      for (auto& [b, a] : area) {
        weight += a;
        if (weight >= .975 * mass) {
          out.limit = std::max(out.limit, b);
          break;
        }
      }
      out.peak = std::max(out.peak, peak);
      if (peak > number(sat["peak"])) sat["peak"] = peak;
      double fraction = 100 * over / mass;
      out.peaks[side].push_back(peak);
      out.aboveKnee[side].push_back(fraction);
      if (fraction > number(sat["maxPct"])) {
        sat["maxPct"] = fraction;
        sat["degrees"] = angle * 180 / pi;
      }
      sat["meanPct"] = number(sat["meanPct"]) + fraction / n;
    }
    if (j == snapshot) g.snapshot = frame;
    if (!frame.gap.empty()) g.frames.push_back(std::move(frame));
  }
  int i = 0;
  for (auto& c : g.stator.cells)
    if (c.tag == Iron) {
      double mass = c.area * d.ironDensity * d.overlap();
      out.mass += mass;
      for (int k = 0; k < 3; k++, i++)
        out.loss[k] += d.loss * .25 * mass * (high[i] - low[i]).squaredNorm();
    }
  return out;
}
}
