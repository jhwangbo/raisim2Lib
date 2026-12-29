#include "Session.hpp"
#include <raisim/PathUtils.hpp>
#include <filesystem>
#include <fstream>
#include <sstream>
namespace motor {
namespace fs = std::filesystem;
namespace {
double scaleFor(Value& p, const std::string& k) {
  double z = number(p["depth"]), r = number(p["radius"]), pitch = tau / number(p["slots"]),
         sign = flag(p["outer"]) ? -1 : 1;
  double shoulder = z * .01 * (number(p["tip"]) + number(p["shoulder"]));
  if (k == "pitch") return pitch;
  if (k == "shoulder" || k == "tip") return z * .01;
  if (k == "mouth") return r * pitch * number(p["width"]) * .0001;
  if (k == "width" || k == "floor" || k == "bow") {
    double h = k == "width" ? shoulder : k == "floor" ? z : (z - number(p["fillet"]) + shoulder) * .5;
    return (r + sign * h) * pitch * .01;
  }
  return 1;
}
Samples profile(const Design& d) {
  Samples rows;
  for (int i = 0; i <= 64; i++) {
    double z = i / 64.;
    rows.push_back({z, d.slot(z * d.depth)});
  }
  return rows;
}
std::vector<double> metrics(const Design& d) {
  double symmetry = std::gcd(d.slots, d.poles);
  return {double(d.slots),
          double(d.poles),
          double(d.span),
          d.kind == "switched" ? 0. : Winding(d).kw,
          d.rpm * d.cycles() / 60,
          d.kind == "surface" || d.kind == "buried" ? double(std::lcm(d.slots, d.poles)) : 0.,
          symmetry,
          double(std::gcd(d.slots, d.poles / 2))};
}
std::string format(double x) {
  std::ostringstream s;
  s.precision(4);
  s << x;
  return s.str();
}
Value profileData(const Samples& v) {
  auto a = list();
  for (auto& r : v) a.push(arrayOf(r));
  return a;
}
}
void Draft::edit(Value& p, const char* key, double mm) {
  auto name = text(p["section_source"]);
  std::string k = key;
  auto v = mm / scaleFor(p, k);
  if (k == "pitch") k = "radius";
  edits[name][k] = v;
}
Row Draft::preview(const std::string& name, int slots, int poles, int span, bool outer, double rpm,
                   int mesh) {
  auto p = base;
  merge(p, object({{"slots", slots},
                   {"poles", poles},
                   {"span", span},
                   {"outer", outer},
                   {"rpm", rpm},
                   {"mesh", mesh}}));
  useSection(p, name);
  p["section_source"] = name;
  if (edits.contains(name) && edits[name].size()) {
    merge(p, edits[name]);
    p["section"] = "";
  }
  auto info = object({{"dimensions", object()}, {"points", list()}, {"valid", false}, {"note", ""}});
  for (std::string key : {"pitch", "radius", "stack", "rotorStack", "yoke", "depth", "back", "gap",
                          "bow", "floor", "mouth", "width", "tip", "shoulder", "fillet"}) {
    auto k = key == "pitch" ? "radius" : key;
    auto& f = get(fields, k);
    double s = std::max(1e-8, scaleFor(p, key));
    info["dimensions"][key] = list({s * number(p[k]), s * number(f.at(3)), s * number(f.at(4))});
  }
  try {
    Design d(p);
    info["points"] = profileData(profile(d));
    info["metrics"] = arrayOf(metrics(d));
    info["valid"] = true;
    info["note"] = "Balanced three-phase winding.";
  } catch (std::exception& e) {
    info["note"] = e.what();
  }
  return {p, info};
}
std::vector<Samples> sectionThumbnails() {
  std::vector<Samples> data;
  for (auto& name : keys(sections)) {
    auto p = defaults();
    useSection(p, name);
    data.push_back(profile(Design(p)));
  }
  return data;
}
std::vector<double> sectionTips() {
  std::vector<double> data;
  for (auto& [k, s] : sections.asObject()) data.push_back(.01 * number(get(s, "tip")));
  return data;
}
Session::Session(Value p, bool thermal) : project(normalize(p)), heat(thermal) {
  for (auto& [k, group] : materials.asObject()) {
    std::string fields;
    for (auto& name : keys(group.asObject().front().second)) fields += " " + name;
    properties[k] = fields;
  }
  start();
  poll();
  if (!revision) throw std::runtime_error(message);
}
void Session::start(const std::string& key, const std::vector<double>& points) {
  if (busy) return;
  opening = false;
  pending = project;
  parameter = key;
  values = points;
  busy = true;
  stop = false;
  message = "Preparing mesh";
  progress = 0.;
}
void Session::poll() {
  if (!busy) return;
  auto begin = std::chrono::steady_clock::now(), last = begin;
  size_t index = 0;
  auto update = [&](double f, const std::string& label) {
    progress = (index + f) / std::max(size_t(1), values.size());
    message = label;
    auto now = std::chrono::steady_clock::now();
    if (redraw && now - last > std::chrono::milliseconds(120)) {
      redraw();
      last = std::chrono::steady_clock::now();
    }
    if (stop) throw std::runtime_error("Cancelled");
  };
  try {
    update(0, "Preparing mesh");
    if (!values.empty()) {
      Samples rows;
      if (parameter == "lamination") {
        auto base = analyze(pending, false, update);
        auto& r = base.data;
        if (!r.contains("ironLoss") || !flag(pending["laminated"]))
          throw std::invalid_argument("A sheet sweep requires laminated steel and a field model.");
        auto& iron = r["ironLoss"];
        double hyst = number(iron["hysteresis"]), eddy = number(iron["eddy"]);
        double other = number(r["input"]) - eddy, shaft = number(r["shaft"]);
        auto& field = get(fields, parameter);
        for (double v : values) {
          if (!std::isfinite(v) || v < number(field.at(3)) || v > number(field.at(4)))
            throw std::invalid_argument("Sheet thickness is outside its allowed range.");
          double loss = eddy * sq(v / number(pending["lamination"])), input = other + loss;
          rows.push_back({v, hyst + loss, loss, hyst, shaft > 0 && input > 0 ? 100 * shaft / input : 0});
          ++index;
        }
      } else {
        for (double v : values) {
          Value p = pending;
          p[parameter] = v;
          auto result = analyze(p, false, update);
          auto& r = result.data;
          rows.push_back(
              {v, number(r["torque"]), number(r["shaft"]), number(r["efficiency"]), number(r["volts"])});
          ++index;
        }
      }
      update(0, "Finishing sweep");
      sweep = std::move(rows);
      sweep_key = parameter;
    } else {
      pending = normalize(pending);
      auto fresh = analyze(pending, heat, update);
      update(1, "Finishing solve");
      if (fresh.geometry) fresh.charts["Air gap"] = list();
      if (opening || !preview.isNull()) edited();
      project = pending;
      if (!preview.isNull()) {
        sourcePreview = std::move(preview);
        previousSolids.clear();
      } else if (opening || project["cad"].isNull()) {
        sourcePreview = nullptr;
        solids.clear();
      }
      preview = nullptr;
      prior = nullptr;
      output = std::move(fresh);
      solved = std::move(pending);
      ++revision;
    }
    elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    message.clear();
  } catch (const std::exception& e) {
    message = e.what();
  }
  busy = false;
  opening = false;
  pending = nullptr;
  progress = nullptr;
}
void Session::select(int index) {
  if (busy || !preview.isNull()) return;
  auto next = example(names.at(index));
  start();
  pending = std::move(next);
  opening = true;
}
std::string Session::title() {
  auto name = text(solved["template"]);
  return name.empty() ? text(solved["kind"]) : name;
}
const Value& Session::plot(const std::string& name, int frame) {
  if (name == "Air gap") {
    auto& gap = output.geometry->frames.at(frame).gap;
    std::vector<double> x;
    for (size_t j = 0; j < gap.size(); j++) x.push_back(360. * j / gap.size());
    gapChart = list({"T", "° mechanical", list({"Radial B"}), list({arrayOf(x), arrayOf(gap)}), false});
    return gapChart;
  }
  return get(output.charts, name);
}
void Session::edited() {
  message.clear();
  sweep.clear();
  sweep_key.clear();
}
void Session::resize_section(bool slotsChanged) {
  auto name = text(project["section"]);
  if (!name.empty()) useSection(project, name);
  if (slotsChanged) {
    int n = read<int>(project["slots"]);
    if (number(project["span"]) > n / 2) project["span"] = n / 2;
  }
}
bool Session::resize_core(const std::string& key, double value) {
  if (key.empty()) {
    if (!project["cad"].isNull()) {
      const auto& original = project["cad"]["original"];
      for (auto name : {"stack", "rotorStack", "radius", "depth", "height", "back", "gap", "yoke"})
        project[name] = get(original, name);
    }
  } else
    project[key] = value;
  resize_section();
  return true;
}
Row Session::core_dimensions() {
  double a = number(project["stack"]), b = number(project["rotorStack"]);
  return {project["cad"].isNull() ? object() : project["cad"]["original"],
          overlapMm(project["cad"], a, b)};
}
Value Session::section_base() {
  auto kind = text(project["kind"]);
  return kind == "dc" || kind == "induction" || !project["cad"].isNull() ? example(names.front())
                                                                         : project;
}
void Session::apply_section(Value p, bool solve) {
  project = std::move(p);
  edited();
  if (solve) start();
}
Value Session::calculated_terminal() {
  try {
    Design d(project);
    return 2000 * Winding(d).calculated *
           (1 + (d.terminalR ? d.alpha * .01 * (d.terminalTemp - 20) : 0));
  } catch (std::invalid_argument&) {
    return {};
  }
}
Row Session::wire_preview() {
  Value lines = list(), points = list();
  std::string note;
  try {
    Design d(project);
    auto slot = slotOutline(d);
    double r = .5 * (slot.lo.x() + slot.hi.x());
    for (const auto& edge : slot.edges) lines.push(list({edge[1], edge[0] - r, edge[3], edge[2] - r}));
    auto wires = packWires(d);
    for (auto& p : wires) points.push(list({p.y(), p.x() - r}));
    note = std::to_string(points.size()) + " insulated conductors per slot.";
  } catch (std::exception& e) {
    note = e.what();
  }
  return {lines, points, note};
}
Strings Session::options(const std::string& key) {
  if (key == "wireShape") return {"Round", "Square", "Rectangular"};
  if (key == "packing") return {"Staggered", "Square"};
  return {"Left first", "Right first", "Inner first", "Outer first"};
}
std::string Session::identify(Value& p, const char* key) {
  for (auto& [name, v] : get(materials, key).asObject()) {
    bool same = true;
    for (auto& [k, x] : v.asObject())
      if (number(p[k]) != number(x)) same = false;
    if (same) return name;
  }
  return "Custom";
}
void Session::apply_material(const char* key, const std::string& name) {
  merge(project, get(get(materials, key), name));
  if (std::string(key) == "iron") project["laminated"] = name != "Soft magnetic composite";
}
std::string Session::winding_label(double angle) {
  auto& label = output.data["labels"];
  int count = int(label.at(0).size()), i = (int(std::round(angle * count / tau)) + count) % count;
  if (output.geometry && !output.geometry->slotAngles.empty()) {
    const auto& angles = output.geometry->slotAngles;
    auto delta = [angle](double a) { return std::abs(std::remainder(angle - a, tau)); };
    i = int(std::min_element(angles.begin(), angles.end(),
                             [&](double a, double b) { return delta(a) < delta(b); }) -
            angles.begin());
  }
  return "Slot " + std::to_string(i + 1) + "  " + text(label.at(0).at(i)) + "  " +
         text(label.at(1).at(i));
}
Row Session::describe(Value& p) {
  try {
    Design d(p);
    auto row = metrics(d);
    return {list({list({"Hz", format(row[4]) + " Hz"}), list({"Order", "Order " + format(row[5])}),
                  list({"Symmetry", format(row[6]) + " sectors"})}),
            "Balanced three-phase winding."};
  } catch (std::exception& e) {
    return {list(), e.what()};
  }
}
Table Session::pole_display(Value& p) {
  if (cacheKey == p) return table;
  cacheKey = p;
  table = Table{};
  struct Candidate {
    std::vector<double> row;
    double score;
    std::string reason;
  };
  std::vector<Candidate> choices;
  auto trial = p;
  for (int poles = 2; poles <= 64; poles += 2) {
    trial["poles"] = poles;
    try {
      Design d(trial);
      auto row = metrics(d);
      double score = row[3] - .002 * std::abs(d.slots - poles) + .002 * row[6];
      choices.push_back({row, score, ""});
    } catch (std::exception& e) {
      choices.push_back(
          {{number(p["slots"]), double(poles), number(p["span"]), NAN, 0, 0, 0, 0}, -1, e.what()});
    }
  }
  std::stable_sort(choices.begin(), choices.end(), [](auto& a, auto& b) { return a.score > b.score; });
  for (auto& v : choices) {
    if (v.reason.empty() && table.recommended < 4) table.recommended++;
    table.reasons.push_back(v.reason);
    for (double x : v.row) table.rows.values.push_back(float(x));
  }
  return table;
}
Strings Session::pole_help(Value& p, const char* topic, int poles) {
  std::string name = topic;
  int count = poles ? poles : read<int>(p["poles"]), slots = read<int>(p["slots"]);
  std::string help = "The number of rotor poles sets the number of electrical cycles per turn.";
  if (name == "Symmetry")
    help = "The greatest common divisor of slots and poles gives the number of equal geometric sectors.";
  if (name == "Winding factor")
    help =
        "The magnitude of the fundamental winding phasor divided by the sum of individual coil sides. A "
        "higher value couples more strongly to the fundamental.";
  if (name == "Winding repeats")
    help = "The winding repeats after an integer number of pole pairs and slots.";
  if (name == "Order")
    help =
        "The least common multiple of slots and poles gives the number of cogging periods per "
        "revolution.";
  if (name == "Span") help = "The coil span counts slot pitches between the two sides of a coil.";
  if (name == "Hz")
    help =
        "Electrical frequency equals shaft speed in revolutions per second times pole pairs for "
        "synchronous operation.";
  return {name, help, std::to_string(std::gcd(slots, count)) + " geometric sectors",
          std::to_string(std::lcm(slots, count)) + " slot and pole alignments per turn."};
}
Row Session::sweep_limits(const std::string& key) {
  auto& f = get(fields, key);
  double x = number(project[key]);
  return {std::max(number(f.at(3)), x * .7), std::min(number(f.at(4)), x ? 1.3 * x : 10.)};
}
Value Session::browse(std::string dir) {
  try {
    const char* home = std::getenv("HOME");
    if (!home) home = std::getenv("USERPROFILE");
    auto path = dir.empty() || dir == "~" ? (home ? fs::path(home) : fs::current_path())
                                          : raisim::pathFromUtf8(dir);
    if (dir.empty() && fs::is_directory(path / "Downloads")) path /= "Downloads";
    Strings folders, files;
    for (auto& e : fs::directory_iterator(path)) {
      auto name = raisim::pathUtf8(e.path().filename());
      if (name.empty() || name[0] == '.') continue;
      if (e.is_directory())
        folders.push_back(name);
      else
        files.push_back(name);
    }
    std::sort(folders.begin(), folders.end());
    std::sort(files.begin(), files.end());
    return list({raisim::pathUtf8(path), raisim::pathUtf8(path.parent_path()), arrayOf(folders),
                 arrayOf(files)});
  } catch (std::exception& e) {
    message = e.what();
    return {};
  }
}
}
