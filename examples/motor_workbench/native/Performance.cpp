#include "Model.hpp"
#include <sstream>
#include <iomanip>
namespace motor {
void chart(Result& out, const std::string& name, const std::string& unit, const std::string& axis,
           const Strings& labels, const Samples& samples, bool cycle) {
  auto series = list();
  for (auto& v : samples) series.push(arrayOf(v));
  out.charts[name] = list({unit, axis, arrayOf(labels), series, cycle});
}
namespace {
using Series = std::vector<double>;
double mean(const Series& v) { return std::accumulate(v.begin(), v.end(), 0.) / v.size(); }
double range(const Series& v) {
  auto p = std::minmax_element(v.begin(), v.end());
  return *p.second - *p.first;
}
double interpolate(Vector v, double f) {
  return v[0] + f * (4 * v[1] - 3 * v[0] - v[2] + 2 * f * (v[0] + v[2] - 2 * v[1]));
}
Value actuator(const Design& d, double r, double kt, double bus, double torque) {
  if (std::min({r, kt, bus, torque}) <= 0) return {};
  std::ostringstream s;
  s.imbue(std::locale::classic());
  s << std::setprecision(9) << "<actuator_model name=\"" << d.kind << "\" gear_ratio=\"" << d.gear
    << "\">\n  <motor resistance=\"" << r << "\" torque_constant=\"" << kt << "\" velocity_constant=\""
    << 1 / kt << "\" bus_voltage=\"" << bus << "\" peak_torque=\"" << torque
    << "\"/>\n</actuator_model>\n";
  return s.str();
}
void startup(Result& out, const Design& d, double R, double L, double kt, double amps, double rotor) {
  double J = rotor + d.inertia * 1e-4, dt = d.duration / 2000,
         u = std::max(0., d.bus * d.pwm * .01 - (d.kind == "dc" ? d.brush : 0.));
  double a = R + L / dt, b = .001 * d.drag + J / dt, i = 0, speed = 0;
  Samples values(4, Series{0});
  for (int n = 1; n <= 2000; n++) {
    double v = u + L * i / dt, t = J * speed / dt - d.load;
    i = (b * v - kt * t) / (a * b + kt * kt);
    if (t + kt * i < 0) i = v / a;
    i = std::clamp(i, 0., amps);
    speed = std::max(0., (t + kt * i) / b);
    if (n <= 20 || n % 10 == 0) {
      values[0].push_back(n * dt);
      values[1].push_back(speed / rpmUnit);
      values[2].push_back(i);
      values[3].push_back(i * kt);
    }
  }
  out.data["startup"] = object({{"rotorInertia", rotor}, {"inductance", L}});
  chart(out, "Startup speed", "rpm", "s", {"Speed"}, {values[0], values[1]}, false);
  chart(out, "Startup current", "A", "s", {"Current"}, {values[0], values[2]}, false);
  chart(out, "Startup torque", "N·m", "s", {"Motor"}, {values[0], values[3]}, false);
}
Value point(double torque, double rpm, double current, double volts, Value loss) {
  double shaft = torque * rpm * rpmUnit - number(loss["drag"]), power = shaft;
  for (auto& [key, v] : loss.asObject()) power += number(v);
  return object({{"torque", torque},
                 {"amps", current},
                 {"volts", volts},
                 {"shaft", shaft},
                 {"input", power},
                 {"losses", loss},
                 {"efficiency", shaft > 0 && power > 0 ? 100 * shaft / power : 0.}});
}
void curves(Result& out, const Samples& v) {
  out.data["speed"] = arrayOf(v[0]);
  auto curve = [&](const char* key, int index, const char* name, const char* unit, const char* label) {
    auto samples = list();
    for (double value : v[index]) samples.push(std::isfinite(value) ? Value(value) : Value());
    out.data["curve"][key] = samples;
    out.charts[name] = list({unit, "rpm", list({label}), list({out.data["speed"], samples}), false});
  };
  curve("torque", 1, "Torque vs speed", "N·m", "Torque");
  curve("amps", 2, "Current", "A", "Current");
  curve("shaft", 3, "Shaft power", "W", "Power");
  curve("efficiency", 4, "Efficiency", "%", "Efficiency");
}
Result circuit(const Design& d) {
  Result out;
  bool dc = d.kind == "dc";
  double R = d.resistance * (1 + .01 * d.alpha * (d.temp - 20)), V = d.bus - d.brush,
         sync = 120 * d.frequency / d.poles;
  double limit = dc ? V / (rpmUnit * d.kt) : sync;
  auto run = [&](double speed) {
    double omega = speed * rpmUnit, drag = .001 * d.drag * omega * omega;
    if (dc) {
      double i = std::clamp((V - d.kt * omega) / R, 0., d.current);
      return point(i * d.kt, speed, i, d.kt * omega + i * R + (i ? d.brush : 0.),
                   object({{"copper", R * i * i}, {"brushes", d.brush * i}, {"drag", drag}}));
    }
    double x = tau * d.frequency * .001, slip = 1 - speed / sync;
    Complex y2 = slip / Complex(d.rr, x * d.lr * slip), y = Complex(1 / d.rc, -1 / (x * d.lm)) + y2;
    Complex gap = d.line / sqrt(3.) / (1. + Complex(R, x * d.ls) * y), i = gap * y;
    double p = 3. * norm(gap) * y2.real();
    auto v = point(p / (rpmUnit * sync), speed, abs(i), d.line,
                   object({{"copper", 3 * norm(i) * R},
                           {"rotor", slip * p},
                           {"steel", 3 * norm(gap) / d.rc},
                           {"drag", drag}}));
    v["slip"] = slip;
    v["pf"] = i.real() / abs(i);
    return v;
  };
  auto& r = out.data;
  r = run(d.rpm);
  r["resistance"] = R;
  r["warnings"] = list();
  r["xml"] = nullptr;
  if (d.rpm > limit)
    r["warnings"].push(dc ? "Above drive voltage limit." : "Negative slip. Efficiency is for motoring.");
  if (dc) {
    r["noLoad"] = V / (rpmUnit * (d.kt + R * .001 * d.drag / d.kt));
    if (d.drag)
      r["noLoad"] = std::min(number(r["noLoad"]), d.kt * d.current / (rpmUnit * .001 * d.drag));
    r["kt"] = d.kt;
    r["xml"] = actuator(d, R, d.kt, V, d.current * d.kt);
    r["constants"] = object({{"kt", d.kt},
                             {"ke", d.kt},
                             {"kv", 1 / (d.kt * rpmUnit)},
                             {"km", d.kt / sqrt(R)},
                             {"tau", d.armatureL * .001 / R}});
    out.constants.push(list({"Torque constant", d.kt, "N·m/A"}));
    out.constants.push(list({"Back EMF constant", r["constants"]["ke"], "V·s/rad"}));
    out.constants.push(list({"Velocity constant", r["constants"]["kv"], "rpm/V"}));
    out.constants.push(list({"Motor constant", r["constants"]["km"], "N·m/√W"}));
    out.constants.push(list({"Electrical time constant", r["constants"]["tau"], "s"}));
  } else
    r["synchronous"] = sync;
  Samples c(5);
  for (int i = 0; i <= 120; i++) {
    double speed = std::max(limit, d.rpm) * i / 120;
    auto v = run(speed);
    c[0].push_back(speed);
    int k = 1;
    for (auto key : {"torque", "amps", "shaft", "efficiency"}) c[k++].push_back(number(v[key]));
  }
  curves(out, c);
  if (dc) startup(out, d, R, d.armatureL * .001, d.kt, d.current, d.rotorJ * .0001);
  return out;
}
std::vector<Vector> derivative(const std::vector<Vector>& x) {
  int n = int(x.size());
  std::vector<Vector> v(n, Vector::Zero());
  for (int k = 1; k < n / 2; k++) {
    double w = (k % 2 ? -1. : 1.) * .5 / tan(pi * k / n);
    for (int j = 0; j < n; j++) v[j] += w * (x[(j + n - k) % n] - x[(j + k) % n]);
  }
  return v;
}
Series conduction(const std::vector<Vector>& link, const std::vector<Vector>& unit) {
  int n = int(link.size());
  Series out(n);
  for (int j = 0; j < n; j++) {
    auto v = [&](int i) { return unit[j].dot(link[(j + n + i) % n]); };
    bool left = unit[(j + n - 1) % n] == unit[j], right = unit[(j + 1) % n] == unit[j];
    if (left && right)
      out[j] = (v(1) - v(-1)) * .5;
    else {
      int sign = right ? 1 : -1;
      if (!left && !right) throw std::invalid_argument("Increase cycle samples for commutation.");
      out[j] =
          sign * (unit[(j + n + 2 * sign) % n] == unit[j] ? 2 * v(sign) - 1.5 * v(0) - .5 * v(2 * sign)
                                                          : v(sign) - v(0));
    }
    out[j] *= n / tau;
  }
  return out;
}
}
Result analyze(Value project, bool heat, const Progress& progress) {
  Design d(normalize(project));
  if (d.kind == "dc" || d.kind == "induction") return circuit(d);
  Winding w(d);
  d.fill = w.fill;
  Result out;
  out.geometry = std::make_unique<Geometry>(d);
  auto& g = *out.geometry;
  Cycle c = magnetic(d, w, g, progress);
  double resistance = w.resistance * (1 + .01 * d.alpha * (d.temp - 20)), omega = d.rpm * rpmUnit;
  double conduct = d.drive == "pulse" ? 1.
                   : d.drive == "six" ? 2.
                                      : 1.5,
         copper = w.resistance * sq(d.current) * conduct;
  int n = d.samples, cycles = d.cycles();
  auto emf = derivative(c.link[0]);
  std::vector<Vector> induced[3];
  Series line[3];
  for (int l = 0; l < 3; l++) {
    if (d.drive == "sine")
      induced[l] = derivative(c.link[l]);
    else
      line[l] = conduction(c.link[l], c.unit);
  }
  double rms = 0, ePhase = 0, eA = 0, peak = 0, kt0 = 0, ktQ0 = 0, L = 0;
  Vector torque = Vector::Zero();
  Samples wave(12);
  for (int j = 0; j < n; j++) {
    auto& e = emf[j];
    e *= cycles;
    peak = std::max(peak, e.maxCoeff() - e.minCoeff());
    eA += sq(e[0]);
    ePhase += e.squaredNorm();
    kt0 += e.dot(c.unit[j]);
    ktQ0 += e.dot(c.qAxis[j]);
    for (int k = 0; k < 3; k++) rms += sq(e[k] - e[(k + 1) % 3]);
    torque += (c.torque[j].array() - c.torque[j][0]).matrix() / n;
    L += c.unit[j].dot(c.link[2][j] - c.link[0][j]);
    wave[0].push_back(360 * (j + .5) / n);
    wave[1].push_back(c.torque[j][2]);
    wave[2].push_back(c.torque[j][0]);
    for (int k = 0; k < 3; k++) {
      wave[3 + k].push_back(e[k] * omega);
      wave[6 + k].push_back(c.unit[j][k] * d.current);
      wave[9 + k].push_back(c.link[2][j][k] * 1000);
    }
  }
  double kt = d.current ? torque[2] / d.current : kt0 / n, ke = sqrt(rms / (3 * n)),
         freq = d.rpm * cycles / 60, share = .01 * d.eddyShare;
  double gauge = d.laminated ? d.lamination / d.lossGauge : 1.;
  auto iron = [&](double speed, double f) {
    double x = speed * cycles / 3000;
    return std::max(0., interpolate(c.loss, f)) * ((1 - share) * x + share * sq(x * gauge));
  };
  auto operating = [&](double speed, double f) {
    double amps = d.current * f, rad = speed * rpmUnit, volts = amps ? 0. : peak * rad;
    for (int j = 0; j < n && amps; j++) {
      if (d.drive == "sine") {
        Vector v;
        for (int k = 0; k < 3; k++)
          v[k] = interpolate({induced[0][j][k], induced[1][j][k], induced[2][j][k]}, f) * cycles * rad +
                 resistance * amps * c.unit[j][k];
        volts = std::max(volts, v.maxCoeff() - v.minCoeff());
      } else
        volts = std::max(volts,
                         std::abs(interpolate({line[0][j], line[1][j], line[2][j]}, f) * cycles * rad +
                                  conduct * resistance * amps));
    }
    return point(interpolate(torque, f), speed, amps, volts,
                 object({{"copper", resistance * sq(amps) * conduct},
                         {"steel", iron(speed, f)},
                         {"drag", d.drag * .001 * sq(rad)},
                         {"field", d.kind == "wound" ? d.fieldLoss : 0.}}));
  };
  auto& r = out.data;
  r = operating(d.rpm, 1);
  merge(r, object({{"warnings", list()},
                   {"resistance", resistance},
                   {"peak", c.peak},
                   {"fieldLimit", c.limit},
                   {"kw", d.kind == "switched" ? Value() : Value(w.kw)},
                   {"wire", w.wire},
                   {"fill", w.fill},
                   {"labels", w.labels},
                   {"length", w.length},
                   {"emfRms", sqrt(eA / n) * omega},
                   {"ripple", range(wave[1])},
                   {"cogging", range(wave[2])},
                   {"statorStack", d.stack},
                   {"rotorStack", d.rotorStack},
                   {"overlap", d.overlap() * 1000},
                   {"saturation", c.saturation}}));
  auto& warn = r["warnings"];
  if (number(r["volts"]) > d.bus)
    warn.push("Required line voltage exceeds bus voltage. Current is imposed.");
  if (!d.nonlinear && c.peak > d.knee)
    warn.push("Linear field exceeds the steel knee. Enable nonlinear steel.");
  int minimum = 6 * (1 + (4 * std::lcm(d.slots, d.poles) / d.poles) / 6);
  if (d.kind == "buried" && !d.nonlinear)
    warn.push("Bridge leakage is sensitive to saturation. Check nonlinear steel.");
  if (d.kind != "switched" && d.kind != "reluctance" && n < minimum)
    warn.push("Use at least " + std::to_string(minimum) + " samples to resolve cogging.");
  if (d.current / w.wire > 10) warn.push("Current density exceeds 10 A/mm². Check cooling and duty.");
  if (!g.gapResolved)
    warn.push("Air gap overlay hidden. Refine the mesh or use the analytical Air gap plot.");
  if (g.frames.size() != size_t(n)) warn.push("Playback subsampled to bound field memory.");
  if ((d.kind == "surface" || d.kind == "buried") && d.magTemp > d.magLimit)
    warn.push("Magnet temperature exceeds its rating.");
  r["frames"] = list();
  for (auto& frame : g.frames)
    r["frames"].push(object({{"index", frame.index}, {"angle", frame.angle}}));
  double hyst = c.loss[2] * (1 - share) * freq / 50, eddy = c.loss[2] * share * sq(freq * gauge / 50);
  r["ironLoss"] = object({{"hysteresis", hyst},
                          {"eddy", eddy},
                          {"total", hyst + eddy},
                          {"specific", (hyst + eddy) / c.mass},
                          {"activeMass", c.mass},
                          {"frequency", freq},
                          {"laminated", d.laminated},
                          {"thickness", d.lamination}});
  double id = mean(c.direct), iq = mean(c.quadrature);
  auto constants = object({{"kt", kt},
                           {"ktRms", kt / sqrt(conduct / 3)},
                           {"km", kt / sqrt(conduct * resistance)},
                           {"km20", kt / sqrt(conduct * w.resistance)},
                           {"ke", ke},
                           {"kePeak", peak},
                           {"keKrpm", ke * rpmUnit * 1000},
                           {"kePhase", sqrt(ePhase / (3 * n))},
                           {"phaseRms", d.current * sqrt(conduct / 3)},
                           {"resistance20", w.resistance},
                           {"frequency", freq}});
  if (peak > 1e-10) constants["kv"] = 1 / (rpmUnit * peak);
  if (d.drive != "pulse") {
    constants["terminalR20"] = 2 * w.resistance;
    constants["terminalR"] = 2 * resistance;
    constants["idMean"] = id;
    constants["iqMean"] = iq;
    if (std::abs(iq) > 1e-9) constants["ktQ"] = torque[2] / iq;
    constants["ktQOnly"] = d.current ? mean(c.qTorque) / d.current : ktQ0 / n;
  }
  if (d.current) {
    L /= conduct * d.current * n;
    constants["inductance"] = L;
    constants["tau"] = L / resistance;
  }
  constants["currentDensity"] = d.current / w.wire;
  r["constants"] = constants;
  for (auto& [key, v] : constants.asObject()) {
    std::string label = key == "ktQ"         ? "Kt · torque / Iq"
                        : key == "ktQOnly"   ? "Kt · Iq only"
                        : key == "idMean"    ? "Mean Id"
                        : key == "iqMean"    ? "Mean Iq"
                        : key == "frequency" ? "Electrical frequency"
                                             : key;
    std::string unit = key == "currentDensity"                               ? "A/mm²"
                       : key == "tau"                                        ? "s"
                       : key == "frequency"                                  ? "Hz"
                       : key == "kv"                                         ? "rpm/V"
                       : key == "inductance"                                 ? "H"
                       : key == "keKrpm"                                     ? "V/krpm"
                       : key.find("ke") == 0                                 ? "V·s/rad"
                       : key.find("kt") == 0                                 ? "N·m/A"
                       : key.find("km") == 0                                 ? "N·m/√W"
                       : key.find("terminalR") == 0 || key == "resistance20" ? "Ω"
                                                                             : "A";
    out.constants.push(list({label, v, unit}));
  }
  r["calculatedTerminal"] = 2000 * w.calculated;
  const char* signals[] = {"degrees",  "torque",   "cogging",  "emfA",  "emfB",  "emfC",
                           "currentA", "currentB", "currentC", "linkA", "linkB", "linkC"};
  for (size_t i = 0; i < wave.size(); i++) r["waveform"][signals[i]] = arrayOf(wave[i]);
  if (d.drive != "pulse") {
    r["waveform"]["currentD"] = arrayOf(c.direct);
    r["waveform"]["currentQ"] = arrayOf(c.quadrature);
    r["waveform"]["torqueQOnly"] = arrayOf(c.qTorque);
  }
  for (int side = 0; side < 2; ++side) {
    std::string label = side ? "rotor" : "stator";
    r["waveform"][label + "PeakT"] = arrayOf(c.peaks[side]);
    r["waveform"][label + "AboveKneePct"] = arrayOf(c.aboveKnee[side]);
  }
  chart(out, "Torque", "N·m", "° electrical", {"Loaded", "Cogging"}, {wave[0], wave[1], wave[2]}, true);
  chart(out, "Back EMF", "V", "° electrical", {"A", "B", "C"}, {wave[0], wave[3], wave[4], wave[5]},
        true);
  chart(out, "Phase currents", "A", "° electrical", {"A", "B", "C"},
        {wave[0], wave[6], wave[7], wave[8]}, true);
  chart(out, "Flux linkage", "mWb", "° electrical", {"A", "B", "C"},
        {wave[0], wave[9], wave[10], wave[11]}, true);
  if (d.drive != "pulse")
    chart(out, "Rotor currents", "A", "° electrical", {"Id", "Iq"}, {wave[0], c.direct, c.quadrature},
          true);
  if (d.drive != "pulse") {
    auto drive = wave[1];
    for (int i = 0; i < n; ++i) drive[i] -= wave[2][i];
    chart(out, "Q-axis torque", "N·m", "° electrical", {"Drive", "Iq only"}, {wave[0], drive, c.qTorque},
          true);
  }
  chart(out, "Steel above knee", "%", "° electrical", {"Stator", "Rotor"},
        {wave[0], c.aboveKnee[0], c.aboveKnee[1]}, true);
  chart(out, "Steel flux density", "T", "° electrical", {"Stator", "Rotor"},
        {wave[0], c.peaks[0], c.peaks[1]}, true);
  Samples harmonic(2);
  for (int k = 1; k < n / 2; k++) {
    Complex h = 0;
    for (int j = 0; j < n; j++) h += std::polar(1., -tau * j * k / n) * c.link[0][j][0];
    harmonic[0].push_back(k);
    harmonic[1].push_back(2. * abs(h) * omega * cycles * k / n);
  }
  chart(out, "EMF harmonics", "V", "Order", {"Peak"}, harmonic, false);
  if (d.laminated) {
    Samples curve(4);
    for (int k = 0; k <= 120; k++) {
      double t = .005 + k * std::max(.65, d.lamination * 1.25) / 120;
      curve[0].push_back(t);
      curve[1].push_back(hyst + eddy * sq(t / d.lamination));
      curve[2].push_back(eddy * sq(t / d.lamination));
      curve[3].push_back(hyst);
    }
    chart(out, "Iron loss vs sheet", "W", "mm", {"Total", "Eddy", "Hysteresis"}, curve, false);
  }
  Samples speed(5);
  double voltageScale = peak;
  if (d.current) {
    voltageScale = 0;
    for (int j = 0; j < n; ++j) {
      double emf =
          d.drive == "sine" ? induced[2][j].maxCoeff() - induced[2][j].minCoeff() : std::abs(line[2][j]);
      voltageScale = std::max(voltageScale, emf * cycles);
    }
  }
  double maxRpm =
      std::min(200000., std::max(d.rpm * 1.25, 1.35 * d.bus / std::max(1.e-9, voltageScale * rpmUnit)));
  for (int k = 0; k <= 60; k++) {
    double rpm = k * maxRpm / 60;
    Value row = list(), best;
    for (int l = 0; l <= 20; l++) {
      Value v = operating(rpm, l * .05);
      if (number(v["volts"]) > d.bus)
        row.push(nullptr);
      else {
        row.push(v["efficiency"]);
        if (best.isNull() || number(best["torque"]) < number(v["torque"])) best = v;
      }
    }
    r["map"].push(row);
    speed[0].push_back(rpm);
    int j = 1;
    for (auto key : {"torque", "amps", "shaft", "efficiency"})
      speed[j++].push_back(best.isNull() ? std::numeric_limits<double>::quiet_NaN() : number(best[key]));
  }
  curves(out, speed);
  double factor = d.drive == "sine" ? sqrt(conduct / 2) : 1;
  r["kt"] = kt / factor;
  r["xml"] = nullptr;
  if ((d.kind == "surface" || d.kind == "buried") && d.current && d.advance == 0 && kt > 0) {
    r["xml"] = actuator(d, 2 * resistance, kt / factor, d.bus, torque[2]);
    double J = 0;
    for (auto& cell : g.rotor.cells) {
      double density = cell.tag == Iron                         ? d.ironDensity
                       : cell.tag == North || cell.tag == South ? d.magDensity
                                                                : 0;
      XY sum = XY::Zero();
      double v = 0;
      for (int id : cell.id) {
        auto& p = g.rotor.nodes[id];
        sum += p;
        v += p.squaredNorm();
      }
      J += density * cell.area * (v + sum.squaredNorm()) * d.rotorStack * .001 / 12;
    }
    startup(out, d, 2 * resistance, 2 * L, kt / factor, d.current * factor, J);
  }
  if (d.magnetic3D) {
    if (progress) progress(.91, "3D magnetic field");
    r["magnetic3D"] = volume(d, g, progress);
    auto& profile = r["magnetic3D"]["profile"];
    chart(out, "3D air gap", "T", "mm", {"Radial RMS", "Axial RMS"},
          {read<std::vector<double>>(profile["z_mm"]), read<std::vector<double>>(profile["radial_T"]),
           read<std::vector<double>>(profile["axial_T"])},
          false);
  }
  if (!d.cad.isNull()) {
    r["cad"] = true;
    r["outer"] = d.outer;
    r["clearance"] = d.gap;
    r["warnings"].push("CAD assumes a constant section and radial magnets. Thermal study unavailable.");
  } else if (heat) {
    if (progress) progress(.95, "Thermal study");
    for (const auto& row : d.duty.asArray())
      if (number(operating(number(row.at(1)), number(row.at(2)))["volts"]) > d.bus) {
        r["warnings"].push("Duty exceeds bus voltage. Temperatures assume imposed current.");
        break;
      }
    r["thermal"] = thermal(d, g, copper, iron);
    if (number(r["thermal"]["peak"]) > d.limit)
      r["warnings"].push("Peak stator temperature exceeds the winding limit.");
    auto history = read<Samples>(r["thermal"]["history"]);
    chart(out, "Temperature", "°C", "s", {"Winding", "Steel", "Peak"}, history, false);
  }
  return out;
}
}
