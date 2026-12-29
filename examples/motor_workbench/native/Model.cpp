#include "Model.hpp"
namespace motor {
Value defaults() {
  auto p = object({{"kind", "surface"},
                   {"outer", false},
                   {"drive", "sine"},
                   {"laminated", true},
                   {"nonlinear", false},
                   {"magnetic3D", false},
                   {"round_wire", false},
                   {"packing", "Staggered"},
                   {"wireShape", "Round"},
                   {"layers", "Left first"},
                   {"duty", list()},
                   {"template", ""},
                   {"section", ""},
                   {"section_source", ""},
                   {"cad", nullptr}});
  for (auto& [key, f] : fields.asObject()) p[key] = f.at(2);
  return p;
}
Value example(const std::string& name, bool interactive) {
  auto p = defaults();
  auto& def = get(examples, name);
  merge(p, def);
  p["template"] = name;
  auto kind = text(p["kind"]);
  if (kind != "dc" && kind != "switched" && kind != "induction") {
    double depth = number(p["depth"]), r = number(p["radius"]) - depth;
    if (!def.contains("mouth")) p["mouth"] = flag(p["outer"]) ? 34. : 38.;
    p["tip"] = 9.;
    p["shoulder"] = 16.;
    p["fillet"] =
        std::nearbyint(std::min(12 * depth, .65 * pi * r * number(p["width"]) / number(p["slots"]))) /
        100.;
  }
  if (interactive) {
    bool sat = flag(p["nonlinear"]);
    p["samples"] = sat ? 72 : 180;
    p["mesh"] = sat || std::max(number(p["slots"]), number(p["poles"])) > 36 ? 1 : 2;
  }
  return p;
}
void useSection(Value& p, const std::string& name) {
  auto& set = get(sections, name);
  for (auto& [k, v] : set.asObject())
    if (k != "rounding") p[k] = v;
  double h = number(p["depth"]), r = number(p["radius"]) + (flag(p["outer"]) ? -h : h);
  p["fillet"] = std::max(0., std::min(.3 * h, .009 * pi * r * number(p["floor"]) / number(p["slots"]))) *
                .01 * number(get(set, "rounding"));
  p["section"] = name;
}
Value normalize(const Value& data) {
  auto p = defaults();
  for (auto& [k, v] : data.asObject()) {
    if (materials.contains(k)) {
      merge(p, get(get(materials, k), text(v)));
      if (k == "iron") p["laminated"] = text(v) != "Soft magnetic composite";
    } else if (!p.contains(k))
      throw std::invalid_argument("Unknown motor parameter " + k);
  }
  for (auto& [k, v] : data.asObject())
    if (p.contains(k)) p[k] = v;
  if (data.contains("wireShape") && !data.contains("round_wire")) p["round_wire"] = true;
  auto known = [&](const char* key, const Value& catalog) {
    const auto& value = p[key];
    if (!value.isString() || (!text(value).empty() && !catalog.contains(text(value))))
      throw std::invalid_argument(std::string("Unknown motor ") + key + ".");
  };
  known("template", examples);
  known("section_source", sections);
  known("section", sections);
  if (!text(p["section"]).empty()) {
    if (!p["cad"].isNull() || text(p["kind"]) == "dc" || text(p["kind"]) == "induction")
      throw std::invalid_argument("Choose a parametric field model for stator sections.");
    useSection(p, text(p["section"]));
  }
  return p;
}
Design::Design(Value p) {
  for (auto& [k, f] : fields.asObject()) {
    double v = number(get(p, k));
    if (!std::isfinite(v) || v < number(f.at(3)) || v > number(f.at(4)) ||
        (f.at(2).isInteger() && v != std::floor(v)))
      throw std::invalid_argument(text(f.at(0)) + " is outside its allowed range.");
  }
  brSlope = (number(p["brSlope"]));
  magMu = (number(p["magMu"]));
  magDensity = (number(p["magDensity"]));
  magLimit = (number(p["magLimit"]));
  rho20 = (number(p["rho20"]));
  alpha = (number(p["alpha"]));
  wireK = (number(p["wireK"]));
  wireCapacity = (number(p["wireCapacity"]));
  ironK = (number(p["ironK"]));
  ironDensity = (number(p["ironDensity"]));
  floor = (number(p["floor"]));
  bow = (number(p["bow"]));
  tip = (number(p["tip"]));
  shoulder = (number(p["shoulder"]));
  fillet = (number(p["fillet"]));
  mouth = (number(p["mouth"]));
  root = (number(p["root"]));
  slots = int(number(p["slots"]));
  poles = int(number(p["poles"]));
  radius = (number(p["radius"]));
  stack = (number(p["stack"]));
  rotorStack = (number(p["rotorStack"]));
  gap = (number(p["gap"]));
  depth = (number(p["depth"]));
  width = (number(p["width"]));
  yoke = (number(p["yoke"]));
  back = (number(p["back"]));
  height = (number(p["height"]));
  arc = (number(p["arc"]));
  bridge = (number(p["bridge"]));
  turns = int(number(p["turns"]));
  span = int(number(p["span"]));
  diameter = (number(p["diameter"]));
  wireWidth = (number(p["wireWidth"]));
  wireHeight = (number(p["wireHeight"]));
  terminalR = (number(p["terminalR"]));
  terminalTemp = (number(p["terminalTemp"]));
  insulation = (number(p["insulation"]));
  liner = (number(p["liner"]));
  strands = int(number(p["strands"]));
  wireX = (number(p["wireX"]));
  wireY = (number(p["wireY"]));
  fill = (number(p["fill"]));
  end = (number(p["end"]));
  br = (number(p["br"]));
  magTemp = (number(p["magTemp"]));
  mu = (number(p["mu"]));
  knee = (number(p["knee"]));
  loss = (number(p["loss"]));
  lamination = (number(p["lamination"]));
  lossGauge = (number(p["lossGauge"]));
  eddyShare = (number(p["eddyShare"]));
  current = (number(p["current"]));
  advance = (number(p["advance"]));
  field = (number(p["field"]));
  fieldLoss = (number(p["fieldLoss"]));
  rpm = (number(p["rpm"]));
  bus = (number(p["bus"]));
  temp = (number(p["temp"]));
  drag = (number(p["drag"]));
  gear = (number(p["gear"]));
  load = (number(p["load"]));
  inertia = (number(p["inertia"]));
  duration = (number(p["duration"]));
  pwm = (number(p["pwm"]));
  armatureL = (number(p["armatureL"]));
  rotorJ = (number(p["rotorJ"]));
  ambient = (number(p["ambient"]));
  cooling = (number(p["cooling"]));
  ends = (number(p["ends"]));
  limit = (number(p["limit"]));
  seconds = (number(p["seconds"]));
  mesh = int(number(p["mesh"]));
  angle3D = (number(p["angle3D"]));
  grid3D = int(number(p["grid3D"]));
  samples = int(number(p["samples"]));
  resistance = (number(p["resistance"]));
  kt = (number(p["kt"]));
  brush = (number(p["brush"]));
  frequency = (number(p["frequency"]));
  line = (number(p["line"]));
  rr = (number(p["rr"]));
  ls = (number(p["ls"]));
  lr = (number(p["lr"]));
  lm = (number(p["lm"]));
  rc = (number(p["rc"]));
  kind = text(p["kind"]);
  drive = text(p["drive"]);
  wireShape = text(p["wireShape"]);
  layers = text(p["layers"]);
  packing = text(p["packing"]);
  outer = flag(p["outer"]);
  laminated = flag(p["laminated"]);
  nonlinear = flag(p["nonlinear"]);
  magnetic3D = flag(p["magnetic3D"]);
  round_wire = flag(p["round_wire"]);
  duty = p["duty"];
  cad = p["cad"];
  if (!rotorStack) rotorStack = stack;
  auto require = [](bool ok, const char* why) {
    if (!ok) throw std::invalid_argument(why);
  };
  if (!cad.isNull()) {
    require(cad.contains("original") && cad.contains("cuts"),
            "Reimport the original CAD geometry for this project.");
    const auto& measured = get(cad, "original");
    for (auto key : {"stack", "rotorStack", "radius", "depth", "height", "back", "gap", "yoke"})
      require(number(get(measured, key)) > 0, "Invalid CAD dimensions.");
    require(kind == "surface" && flag(get(measured, "outer")) == outer &&
                number(get(measured, "slots")) == slots && number(get(measured, "poles")) == poles,
            "Inconsistent CAD topology.");
    if (cad.contains("wireStack"))
      require(number(get(cad, "wireStack")) > 0 && number(get(cad, "wireStack")) < 1.e5 &&
                  std::abs(number(get(cad, "wireCenter"))) < 1.e5,
              "Invalid winding stack.");
    require(overlap() > 1.e-9, "The stator and rotor have no axial overlap.");
    require(get(cad, "path").isString(), "Invalid CAD source name.");
    require(get(cad, "cuts").isArray() && get(cad, "cuts").size() <= 4096, "Invalid CAD section.");
  }
  require(rotorStack >= 2, "Rotor length must be zero or at least 2 mm.");
  require(poles % 2 == 0, "Use an even pole count.");
  require(kind == "dc" || kind == "induction" || kind == "surface" || kind == "buried" ||
              kind == "switched" || kind == "wound" || kind == "reluctance",
          "Unknown machine type.");
  require(!terminalR || (kind != "switched" && kind != "dc" && kind != "induction"),
          "Terminal resistance requires a star winding.");
  require(wireShape == "Round" || wireShape == "Rectangular" || wireShape == "Square",
          "Unknown conductor profile.");
  require(duty.isArray() && duty.size() <= 20, "Use at most twenty duty segments.");
  for (auto& row : duty.asArray()) {
    require(row.size() == 3 && number(row.at(0)) >= .1 && number(row.at(0)) <= 86400 &&
                number(row.at(1)) >= 0 && number(row.at(1)) <= 120000 && number(row.at(2)) >= 0 &&
                number(row.at(2)) <= 1,
            "Invalid duty segment.");
  }
  require(packing == "Staggered" || packing == "Square", "Unknown wire packing.");
  require(layers == "Left first" || layers == "Right first" || layers == "Inner first" ||
              layers == "Outer first",
          "Unknown winding layer order.");
  if (kind == "dc" || kind == "induction") {
    require(!magnetic3D, "A 3D field requires a magnetic model.");
    require(kind != "dc" || brush < bus, "Brush drop exceeds bus voltage.");
    return;
  }
  if (magnetic3D) {
    double a = axialCenter(cad, false), b = axialCenter(cad, true);
    int steps = 6;
    for (double direction : {-1., 1.})
      if (std::abs(a - b + direction * .5 * (stack - rotorStack)) > 1.e-7) steps += 3;
    require(angularCells() * (7 + 18 * grid3D) * (8 + steps * grid3D) <= 1100000,
            "3D grid too large. Reduce grid level.");
  }
  require(samples % 6 == 0, "Cycle samples must be a multiple of six.");
  require((drive == "sine" || drive == "pulse" || drive == "six") &&
              ((kind == "switched") == (drive == "pulse")),
          "Choose a valid drive.");
  require(kind != "reluctance" || drive == "sine", "Use sine drive with reluctance machines.");
  require(kind != "switched" || (slots % 6 == 0 && slots * 2 == poles * 3 && span == 1),
          "Use multiples of 6/4 with a one-slot winding.");
  require(slots / std::gcd(slots, poles / 2) % 3 == 0 && span * 2 <= slots,
          "Select a balanced winding, even poles and a shorter span.");
  require(radius - (outer ? depth + yoke : gap + height + back + (kind == "buried" ? bridge : 0)) >= 1,
          "Leave a bore radius of at least 1 mm.");
  if (cad.isNull())
    require(fillet < depth * (1 - .01 * (tip + shoulder)), "Reduce fillet or tooth depth.");
  else
    prepareCad(*this);
}
double Design::slot(double z) const {
  auto clamp = [](double x) { return std::clamp(x, 0., 1.); };
  double a = depth * tip * .01, b = depth * shoulder * .01,
         t = clamp((z - a - b) / (depth - fillet - a - b));
  double f = (width * (1 + (mouth * .01 - 1) * (1 - clamp((z - a) / std::max(b, 1e-12)))) +
              ((floor ? floor : width) - width) * t + 4 * bow * t * (1 - t)) *
             .01;
  if (fillet > 0) {
    double h = std::clamp(z - depth + fillet, 0., fillet);
    f -= (fillet - sqrt(std::max(0., sq(fillet) - sq(h)))) * slots /
         (pi * (radius + (outer ? -1 : 1) * std::min(depth, z)));
  }
  return f;
}
Winding::Winding(const Design& d) {
  int n = d.slots;
  Complex sum = 0;
  out.resize(n);
  in.resize(n);
  labels = list({list(), list()});
  for (int j = 0; j < n; j++) {
    double a = pi * (j + .5 * d.span) * d.poles / n;
    int belt = int(floor(a * 3 / pi + .5 + 1e-9)) % 6;
    if (d.kind == "switched")
      out[j] = Vector::Unit(j % 3) * (j / 3 % 2 ? -1. : 1.);
    else
      out[j] = Vector::Unit(2 * belt % 3) * (belt % 2 ? -1. : 1.);
    in[(j + d.span) % n] = -out[j];
  }
  for (int j = 0; j < n; j++) {
    sum += std::polar(1., pi * (j + .5 * d.span) * d.poles / n) * (out[j] + in[j])[0];
    for (int l = 0; l < 2; l++) {
      auto& row = l ? in[j] : out[j];
      Eigen::Index i;
      row.cwiseAbs().maxCoeff(&i);
      labels.asArray()[l].push(std::string(1, "ABC"[i]) + (row[i] > 0 ? "+" : "−"));
    }
  }
  kw = std::abs(sum) * 1.5 / n;
  if (d.kind != "switched" && kw < .02)
    throw std::invalid_argument("This winding cancels the fundamental.");
  double area = d.slotArea, r = d.coilRadius;
  if (d.cad.isNull()) {
    double m = 0, z0 = d.depth * d.tip * .01;
    for (int i = 0; i <= 512; i++) {
      double z = z0 + (d.depth - z0) * i / 512., r = d.radius + (d.outer ? -z : z);
      double f = d.slot(z);
      if (f <= 0 || f >= 1) throw std::invalid_argument("Slot crosses a tooth boundary.");
      double weight = r * f * (i && i < 512 ? 1. : .5);
      area += weight;
      m += weight * r;
    }
    r = m / area;
    area *= tau * (d.depth - z0) / (512 * n);
    if (d.floor == 0 && d.bow == 0 && d.mouth == 100 && !d.tip && !d.fillet)
      r = d.radius + (d.outer ? -.5 : .5) * d.depth;
  }
  if (d.round_wire) {
    wire = d.strands * (d.wireShape == "Round"
                            ? pi * .25 * sq(d.diameter)
                            : d.wireWidth * (d.wireShape == "Square" ? d.wireWidth : d.wireHeight));
    fill = 200 * d.turns * wire / area;
  } else {
    fill = d.fill;
    wire = area * fill / (200 * d.turns);
  }
  length = .002 * (d.stack + 2 * r * sin(pi * d.span / n) + d.end) * d.turns * n / 3;
  calculated = .001 * d.rho20 * length / wire;
  resistance =
      d.terminalR ? .0005 * d.terminalR / (1 + .01 * d.alpha * (d.terminalTemp - 20)) : calculated;
}
}
