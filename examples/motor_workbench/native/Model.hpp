#pragma once
#include <raisim/mcp/Json.hpp>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace motor {
using Value = raisim::mcp::Json;
using Strings = std::vector<std::string>;
using Samples = std::vector<std::vector<double>>;
using XY = Eigen::Vector2d;
using Vector = Eigen::Vector3d;
using Matrix = Eigen::MatrixXd;
using Complex = std::complex<double>;
constexpr double pi = 3.14159265358979323846, tau = 2 * pi, mu0 = 4.e-7 * pi, rpmUnit = tau / 60.;
inline double sq(double x) { return x * x; }
inline XY polar(double r, double t) { return {r * cos(t), r * sin(t)}; }
inline Value object(std::initializer_list<Value::Member> items = {}) { return Value::object(items); }
inline Value list(std::initializer_list<Value> items = {}) { return Value::array(items); }
inline double number(const Value& v) { return v.asNumber(); }
inline bool flag(const Value& v) { return v.asBool(); }
inline const std::string& text(const Value& v) { return v.asString(); }
inline const Value& get(const Value& v, const std::string& key) {
  auto p = v.find(key);
  if (!p) throw std::invalid_argument("Missing " + key);
  return *p;
}
inline Strings keys(const Value& v) {
  Strings out;
  for (auto& [k, val] : v.asObject()) out.push_back(k);
  return out;
}
inline void merge(Value& v, const Value& other) {
  for (auto& [k, item] : other.asObject()) v[k] = item;
}
template <class T>
T read(const Value& v) {
  if constexpr (std::is_same_v<T, std::string>)
    return text(v);
  else if constexpr (std::is_arithmetic_v<T>)
    return T(number(v));
  else {
    T out;
    for (const auto& i : v.asArray()) out.push_back(read<typename T::value_type>(i));
    return out;
  }
}
template <class T>
Value arrayOf(const T& v) {
  Value a = list();
  for (auto& x : v) a.push(x);
  return a;
}
extern const Value examples, materials, sections, fields;
Value defaults();
Value example(const std::string& name, bool interactive = true);
Value normalize(const Value& parameters);
void useSection(Value& p, const std::string& name);
double slotWidth(Value& p, double depth);
inline double axialCenter(const Value& cad, bool rotor) {
  const char* key = rotor ? "rotorCenter" : "statorCenter";
  return !cad.isNull() && cad.contains(key) ? number(get(cad, key)) : 0.;
}
inline double overlapMm(const Value& cad, double stack, double rotorStack) {
  double a = axialCenter(cad, false), b = axialCenter(cad, true);
  if (!rotorStack) rotorStack = stack;
  return std::max(
      0., std::min(a + .5 * stack, b + .5 * rotorStack) - std::max(a - .5 * stack, b - .5 * rotorStack));
}
struct Contour {
  int tag = 0, group = -1;
  XY lo = XY::Constant(1e100), hi = XY::Constant(-1e100);
  std::vector<Eigen::Vector4d> edges;
  void add(const XY& a, const XY& b);
  bool contains(const XY& p) const;
  double area() const;
};
struct Design {
  explicit Design(Value p);
  std::string kind, drive, wireShape, layers, packing;
  bool outer, laminated, nonlinear, magnetic3D, round_wire;
  Value duty, cad;
  std::array<std::vector<Contour>, 2> cuts;
  std::vector<Contour> slotProfiles;
  std::vector<double> slotAngles;
  double slotArea = 0, coilRadius = 0;
  double slotAngle(int i) const { return slotAngles.empty() ? tau * i / slots : slotAngles.at(i); }
  int angularCells() const { return std::max(72, 6 * std::max(slots, poles)) * grid3D; }
  int cycles() const { return kind == "switched" ? poles : poles / 2; }
  double slot(double depthMm) const;
  double overlap() const { return .001 * overlapMm(cad, stack, rotorStack); }
  double brSlope;
  double magMu;
  double magDensity;
  double magLimit;
  double rho20;
  double alpha;
  double wireK;
  double wireCapacity;
  double ironK;
  double ironDensity;
  double floor;
  double bow;
  double tip;
  double shoulder;
  double fillet;
  double mouth;
  double root;
  int slots;
  int poles;
  double radius;
  double stack;
  double rotorStack;
  double gap;
  double depth;
  double width;
  double yoke;
  double back;
  double height;
  double arc;
  double bridge;
  int turns;
  int span;
  double diameter;
  double wireWidth;
  double wireHeight;
  double terminalR;
  double terminalTemp;
  double insulation;
  double liner;
  int strands;
  double wireX;
  double wireY;
  double fill;
  double end;
  double br;
  double magTemp;
  double mu;
  double knee;
  double loss;
  double lamination;
  double lossGauge;
  double eddyShare;
  double current;
  double advance;
  double field;
  double fieldLoss;
  double rpm;
  double bus;
  double temp;
  double drag;
  double gear;
  double load;
  double inertia;
  double duration;
  double pwm;
  double armatureL;
  double rotorJ;
  double ambient;
  double cooling;
  double ends;
  double limit;
  double seconds;
  int mesh;
  double angle3D;
  int grid3D;
  int samples;
  double resistance;
  double kt;
  double brush;
  double frequency;
  double line;
  double rr;
  double ls;
  double lr;
  double lm;
  double rc;
};
void prepareCad(Design& d);
enum Material { Air, Iron, Coil, North, South, FieldCoil };
struct Winding {
  explicit Winding(const Design& d);
  std::vector<Vector> out, in;
  double kw = 0, wire = 0, fill = 0, length = 0, resistance = 0, calculated = 0;
  Value labels;
};
struct Cell {
  std::array<int, 3> id;
  int tag, group;
  std::array<XY, 3> curl;
  double area;
  XY flux(const Eigen::VectorXd& potential) const {
    return curl[0] * potential[id[0]] + curl[1] * potential[id[1]] + curl[2] * potential[id[2]];
  }
};
struct Domain {
  std::vector<XY> nodes;
  std::vector<Cell> cells;
  std::vector<double> theta;
  double radius = 0, edge = 0;
  int sign = 1, size = 0;
  Domain(const Design& d, bool rotor);
};
struct Frame {
  int index = 0;
  double angle = 0;
  Eigen::VectorXd s, r;
  std::vector<double> gap;
};
struct RadialTransform {
  double initial, face, layer, newLayer, core, newCore, direction;
  RadialTransform(const Value& original, bool rotor, bool outer, double radius, double gap, double depth,
                  double yoke)
      : face(radius), newLayer(depth), newCore(yoke) {
    direction = (outer == rotor) ? 1. : -1.;
    initial = number(get(original, "radius"));
    if (rotor) {
      initial += direction * number(get(original, "gap"));
      face += direction * gap;
    }
    layer = number(get(original, rotor ? "height" : "depth"));
    core = number(get(original, rotor ? "back" : "yoke"));
    if (layer <= 0 || core <= 0) throw std::invalid_argument("Invalid CAD dimensions.");
  }
  XY operator()(const XY& p) const {
    double r = p.norm();
    if (r < 1e-10) return p;
    double distance = direction * (r - initial);
    double moved =
        distance < layer ? distance * newLayer / layer : newLayer + (distance - layer) * newCore / core;
    double next = face + direction * moved;
    next = std::max(0., next);
    return p * (next / r);
  }
};
struct Solid {
  std::string name;
  int role = 0;
  std::vector<Vector> points;
};
struct Geometry {
  Domain stator, rotor;
  std::vector<Frame> frames;
  std::vector<XY> wires;
  std::vector<double> slotAngles;
  std::vector<double> temperature;
  std::vector<Vector> thermalNodes;
  std::vector<std::array<int, 3>> thermalFaces;
  int nr = 0, nt = 0;
  std::vector<double> radii, levels;
  Frame snapshot;
  Vector snapshotCurrent = Vector::Zero();
  std::vector<Vector> flux;
  std::vector<int> tags;
  int nz = 0;
  bool gapResolved = true;
  Geometry(const Design& d) : stator(d, false), rotor(d, true), slotAngles(d.slotAngles) {
    const auto& outer = stator.radius > rotor.radius ? stator : rotor;
    const auto midGap = .5 * (stator.radius + rotor.radius);
    double previous = outer.theta.back() - tau;
    for (double angle : outer.theta) {
      if (outer.radius * std::cos(.5 * (angle - previous)) <= midGap) gapResolved = false;
      previous = angle;
    }
  }
};
struct Result {
  Value data = object(), charts = object(), constants = list();
  std::unique_ptr<Geometry> geometry;
};
using Progress = std::function<void(double, const std::string&)>;
struct Cycle {
  std::vector<Vector> torque, unit, qAxis;
  std::array<std::vector<double>, 2> peaks, aboveKnee;
  std::vector<double> qTorque;
  std::array<std::vector<Vector>, 3> link;
  std::vector<double> direct, quadrature;
  Vector loss = Vector::Zero();
  double peak = 0, limit = 0, mass = 0;
  Value saturation = object();
};
int magneticSectors(const Design& d, const Winding& w, const Geometry& g);
Cycle magnetic(const Design& d, const Winding& w, Geometry& g, const Progress& progress);
Result analyze(Value project, bool heat, const Progress& progress = {});
Value thermal(const Design& d, Geometry& g, double copper,
              const std::function<double(double, double)>& core);
Value volume(const Design& d, Geometry& g, const Progress& progress);
Contour slotOutline(const Design& d);
std::vector<XY> packWires(const Design& d);
void importGeometry(Domain& side, const Design& d, bool rotor);
void chart(Result& result, const std::string& name, const std::string& unit, const std::string& axis,
           const Strings& labels, const Samples& samples, bool cycle = false);
}
