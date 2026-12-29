#include "../native/Session.hpp"
#ifdef MOTOR_UI_TESTS
#include "../native/Scene.hpp"
#endif

#include <raisim/PathUtils.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <set>

namespace {
using namespace motor;
void check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

namespace fs = std::filesystem;
struct Scratch {
  fs::path path = fs::temp_directory_path() / ("motor-test-" + std::to_string(std::random_device{}()));
  Scratch() { check(fs::create_directory(path), "Create test directory"); }
  ~Scratch() {
    std::error_code ignored;
    fs::remove_all(path, ignored);
  }
};
template <class F>
void rejects(F fn, const std::string& why) {
  try {
    fn();
  } catch (const std::exception&) {
    return;
  }
  throw std::runtime_error(why);
}
void testFiles() {
  Scratch scratch;
  auto file = raisim::pathUtf8(scratch.path / raisim::pathFromUtf8("모터.JSON"));
  auto p = defaults();
  p["samples"] = 12;
  Session s(p, false);
  s.file("Project", file);
  check(readProject(file).dump() == p.dump(), s.message);
  rejects(
      [&] {
        saveFile(file, true, [](const fs::path& temp) {
          std::ofstream(temp) << "partial contents";
          return false;
        });
      },
      "Write failure was ignored");
  check(readProject(file).dump() == p.dump(), "Failed replacement corrupted previous project");
  s.project["poles"] = 13;
  s.file("Project", file, true);
  check(!s.message.empty() && readProject(file).dump() == p.dump(), "Bad draft replaced a good project");
  s.project = example("PMSM · traction");
  s.project["magnetic3D"] = true;
  s.project["grid3D"] = 3;
  s.file("Project", file, true);
  check(readProject(file).dump() == p.dump() && s.message.find("grid too large") != std::string::npos,
        "Saved a configuration beyond the 3D solver budget");
  s.project = p;
  merge(s.project, object({{"slots", 63}, {"poles", 62}, {"span", 1}, {"mesh", 3}}));
  s.file("Project", file, true);
  check(readProject(file).dump() == p.dump() && s.message.find("Air gap matrix") != std::string::npos,
        "Saved a configuration beyond the 2D solver budget: " + s.message);
  s.project = p;
  s.project["stack"] = 26;
  s.file("Project", file);
  check(readProject(file).dump() == p.dump(), "Overwrite without confirmation");
  s.file("Project", file, true);
  check(readProject(file).dump() == s.project.dump(), "Valid replacement failed");
  s.sweep_key = "current";
  s.sweep = {{1, 2, 3, 4, 5}};
  s.project["stack"] = 39;
  auto draft = s.project.dump();
  auto preserved = [&]() {
    check(s.project.dump() == draft && s.solved.dump() == p.dump() && !s.busy && s.revision == 1 &&
              !s.sweep.empty() && !s.message.empty(),
          "Failed open discarded working state");
  };
  s.select(0);
  s.cancel();
  s.poll();
  preserved();
  s.file("Open", file);
  check(s.busy && s.project.dump() == draft, "Replaced draft before solve");
  s.cancel();
  s.poll();
  preserved();
  auto bad = p;
  merge(bad, object({{"round_wire", true}, {"turns", 500}, {"strands", 128}}));
  writeFile(file, bad.dump(), true);
  s.file("Open", file);
  s.poll();
  preserved();
  for (auto invalid : {R"({"template":null})", R"({"section_source":false})", R"({"packing":"random"})",
                       R"({"template":"missing"})", R"({"layers":"random"})", R"({"slots":"12"})"}) {
    writeFile(file, invalid, true);
    s.file("Open", file);
    s.poll();
    preserved();
  }
  p["stack"] = 40;
  writeFile(file, p.dump(), true);
  s.file("Open", file);
  s.poll();
  check(s.revision == 2 && s.project.dump() == p.dump() && s.sweep.empty() && s.sweep_key.empty(),
        "Opening a valid project left stale sweep results");
  rejects([&] { exportData("Sweep", s); }, "Exported a stale sweep");
  check(std::distance(fs::directory_iterator(scratch.path), fs::directory_iterator{}) == 1,
        "Save left a staging file behind");
  std::string table = exportData("Tables", s);
  check(table.find("Motor constants,,phaseRms (A)") != std::string::npos &&
            table.find("Iron loss,,total,") != std::string::npos,
        "Incomplete CSV tables");
  check(table.find("Q-axis torque") != std::string::npos &&
            table.find("Steel above knee") != std::string::npos &&
            table.find("Steel flux density") != std::string::npos,
        "Missing torque or steel curves");
  auto solution = exportData("Solution", s);
  s.plot("Air gap", 1);
  check(exportData("Tables", s) == table && exportData("Solution", s) == solution,
        "Looking at one frame changes exported results");
  Session dc(example("Brushed PMDC"), false);
  check(dc.output.constants.size() == 5 &&
            exportData("Tables", dc).find("Electrical time constant") != std::string::npos,
        "Missing brushed motor constants");
  auto custom = raisim::pathUtf8(scratch.path / "smaller.motor");
  dc.file("Project", custom);
  dc.file("Open", custom);
  dc.poll();
  check(dc.revision == 2, "Failed to reopen custom project extension");
  s.start("lamination", {.1, .2, .4});
  s.poll();
  check(s.sweep.size() == 3 && std::abs(s.sweep[2][2] - 16 * s.sweep[0][2]) < 1e-8,
        "Sheet sweep did not scale eddy losses");
  p["lamination"] = .4;
  auto full = analyze(p, false);
  check(std::abs(s.sweep[2][4] - number(full.data["efficiency"])) < 1e-8, "Sheet efficiency");
  s.apply_section(p, false);
  check(s.sweep.empty(), "Section edit left stale sweep");
  useSection(s.project, "Classic shoe");
  s.project["depth"] = 1.;
  s.start();
  s.poll();
  check(s.revision == 3 && s.solved.dump() == s.project.dump() && Design(s.solved).fillet < 1.,
        "Section changed between solve and display " + s.message);
}

void testFields() {
  auto p = defaults();
  merge(p, object({{"samples", 12},
                   {"mesh", 1},
                   {"radius", 32.5},
                   {"round_wire", true},
                   {"layers", "Inner first"},
                   {"turns", 12}}));
  auto wires = packWires(Design(p));
  check(wires.size() == 24, "Wire count");
  for (size_t i = 0; i < wires.size(); ++i)
    for (size_t j = 0; j < i; ++j)
      check((wires[i] - wires[j]).norm() + 1e-8 >= 1.27, "Insulated wires overlap");
  for (auto key : {"wireX", "wireY"}) {
    p[key] = 20.;
    rejects([&] { packWires(Design(p)); }, "Shifted wires leave the slot");
    p[key] = 0.;
  }
  merge(p, object({{"rpm", 100}, {"limit", 26}, {"bus", 24}, {"duty", list({list({60., 6000., 1.})})}}));
  auto packed = p;
  packed["magnetic3D"] = true;
  auto inner = analyze(packed, false);
  packed["layers"] = "Outer first";
  auto outer = analyze(packed, false);
  check(std::abs(number(inner.data["magnetic3D"]["peak"]) - number(outer.data["magnetic3D"]["peak"])) >
            1.e-6,
        "3D solve lost conductor layer placement");
  auto result = analyze(p, true);
  auto messages = result.data["warnings"].dump();
  check(number(result.data["volts"]) < number(p["bus"]) &&
            messages.find("Duty exceeds") != std::string::npos &&
            messages.find("winding limit") != std::string::npos,
        "Missing duty or temperature warning");
  check(result.data["curve"]["torque"].at(60).isNull() &&
            result.charts["Torque vs speed"].at(3).at(1).at(60).isNull(),
        "Infeasible speed reported as zero torque");
  p["current"] = 0.;
  auto zero = analyze(p, false);
  check(number(zero.data["constants"]["ktQOnly"]) > 0, "Missing no-load projection");
  for (auto signal :
       {"torqueQOnly", "statorPeakT", "rotorPeakT", "statorAboveKneePct", "rotorAboveKneePct"})
    check(zero.data["waveform"][signal].size() == 12, std::string("Missing waveform ") + signal);
  auto rel = analyze(example("Synchronous reluctance"), false);
  check(number(rel.data["speed"].at(60)) < 200000, "Unusable reluctance speed range");
  for (auto name : {"Cage induction", "Brushed PMDC"}) {
    auto circuit = example(name);
    circuit["magnetic3D"] = true;
    rejects([&] { analyze(circuit, false); }, "Circuit model silently ignored 3D request");
  }
  p = defaults();
  merge(p, object({{"magnetic3D", true},
                   {"stack", 100},
                   {"rotorStack", 2},
                   {"gap", .05},
                   {"radius", 150},
                   {"samples", 12},
                   {"mesh", 1},
                   {"grid3D", 1}}));
  for (double angle : {0., 90., 360.}) {
    p["angle3D"] = angle;
    auto out = analyze(p, false);
    auto& g = *out.geometry;
    double degrees = number(out.data["magnetic3D"]["degrees"]);
    check(std::abs(degrees - (angle == 90 ? 105. : 15.)) < 1.e-8, "Wrong 3D angle");
    auto& wave = out.data["waveform"];
    check(std::abs(number(wave["degrees"].at(g.snapshot.index)) - degrees) < 1.e-8 &&
              std::abs(number(wave["currentA"].at(g.snapshot.index)) - g.snapshotCurrent.x()) < 1.e-8,
          "Rotor and stator excitations came from different samples");
    int layers = 0;
    for (int k = 0; k < g.nz; ++k) {
      bool north = false, south = false;
      for (int i = 0; i < g.nr; ++i)
        for (int j = 0; j < g.nt; ++j) {
          int tag = g.tags[(k * g.nr + i) * g.nt + j];
          north |= tag == North;
          south |= tag == South;
          double radius = .5 * (g.radii[i] + g.radii[i + 1]);
          if (radius > g.rotor.radius && radius < g.stator.radius)
            check(tag == Air, "3D cell filled the air gap");
        }
      check(north == south, "Lost a polarity");
      if (north) ++layers;
    }
    check(layers >= 4, "The short rotor was not resolved");
  }
  bool cancelled = false;
  try {
    analyze(p, false, [&](double, const std::string& phase) {
      if (phase.find("3D magnetic iteration") == 0) throw std::runtime_error("Stopped");
    });
  } catch (const std::runtime_error& e) {
    cancelled = std::string(e.what()) == "Stopped";
  }
  check(cancelled, "3D solve did not poll for cancellation");
  p = example("Wound-field synchronous");
  merge(p, object({{"magnetic3D", true},
                   {"samples", 12},
                   {"mesh", 1},
                   {"grid3D", 1},
                   {"slots", 12},
                   {"poles", 10},
                   {"span", 1},
                   {"arc", 97.},
                   {"root", 100.}}));
  rejects([&] { analyze(p, false); }, "3D grid silently lost the field winding");
}

void testConvergence() {
  auto p = example("BLDC · external rotor", false);
  double previous = 0;
  for (int level = 1; level <= 3; ++level) {
    p["mesh"] = level;
    auto result = analyze(p, true);
    auto& r = result.data;
    double peak = number(r["thermal"]["peak"]);
    double t = number(r["torque"]);
    if (level == 1) check(std::abs(t - 2.2647529695735584) < 1e-7, "Baseline torque changed");
    if (level == 3) check(std::abs(previous - peak) < .3, "Thermal mesh did not converge");
    check(peak > 96 && peak < 102 && number(r["thermal"]["balance"]) < 1e-6, "Thermal balance or peak");
    previous = peak;
  }
  auto active = analyze(example("BLDC · external rotor"), true);
  check(std::abs(number(active.data["torque"]) - 2.252440338368612) < 1e-7,
        "Interactive torque changed");
  check(active.geometry->frames.size() == 180, "Interactive frames");
}

void testSession() {
  auto p = defaults();
  merge(p, object({{"slots", 12}, {"poles", 14}, {"stack", 24}, {"rotorStack", 18}, {"samples", 12}}));
  Session s(p, false);
  auto solution = Value::parse(exportData("Solution", s));
  check(solution["frames"].size() == 12 && solution["waveform"]["torque"].size() == 12,
        "Missing fields");
  check(std::abs(number(solution["torque"]) - .83153254163) < 1e-7, "Project torque");
  check(Value::parse(exportData("Project", s)).dump() == p.dump(), "Project round trip");
  check(exportData("Actuator", s).find("<actuator_model") != std::string::npos, "Missing actuator");
  check(exportData("Tables", s).find("Torque") != std::string::npos, "Missing CSV torque");
  s.start("current", {6, 9, 12});
  s.poll();
  check(s.sweep.size() == 3 && s.sweep[0][1] < s.sweep[2][1], "Sweep failed " + s.message);
  s.project["poles"] = 13;
  s.start();
  s.poll();
  check(s.revision == 1 && !s.message.empty() && !s.busy, "Invalid input replaced the solution");
  s.project = p;
  s.project["nonlinear"] = true;
  s.project["magnetic3D"] = true;
  s.project["current"] = 22;
  s.project["knee"] = 1.35;
  s.start();
  s.poll();
  check(s.revision == 2, s.message);
  auto& r = s.output.data;
  check(number(r["magnetic3D"]["cells"]) > 20000 && number(r["saturation"]["stator"]["maxPct"]) > 0,
        "Nonlinear volume study");
  check(s.plot("3D air gap", 0).at(3).size() == 3, "3D profile missing");
  check(s.plot("Torque vs speed", 0).at(3).size() == 2, "Speed curve missing");
}

void testPresets() {
  struct Reference {
    const char* name;
    double torque;
    double voltage;
    double peakTemperature;
  };
  const Reference baseline[] = {
      {"BLDC · external rotor", 2.26475296957, 51.3943837716, 98.0854},
      {"BLDC · internal rotor", 2.01807561252, 45.0013288527, 48.1514},
      {"Surface PMSM", 1.6457739769, 40.7883277976, 43.342},
      {"Buried arc PMSM", 1.35187020855, 35.3237799001, 38.8715},
      {"Synchronous reluctance", 0.385617844773, 23.7442412892, 49.5396},
      {"Wound-field synchronous", 1.93365559476, 87.9065715905, 52.6857},
      {"Switched reluctance", 0.312192907495, 17.799957571, 46.7376},
      {"Cage induction", 48.4829577102, 400, 0},
      {"Brushed PMDC", 1.08, 36.4671194745, 0},
      {"BLDC · micro outrunner", 0.0174851590312, 5.91231031574, 95.6697},
      {"BLDC · compact fan", 0.0930094659959, 12.2753013553, 97.9297},
      {"BLDC · aerial 12/14", 0.118993098117, 11.9552600519, 106.994},
      {"BLDC · gimbal", 0.231079119815, 7.19957570425, 43.6114},
      {"BLDC · pancake", 1.68114635601, 25.7664589905, 83.6923},
      {"BLDC · wheel hub", 8.18992288259, 35.3036689687, 36.2315},
      {"BLDC · direct drive", 12.0243854835, 31.4891225286, 31.372},
      {"BLDC · thin ring", 2.40167028444, 20.6069817342, 43.9078},
      {"BLDC · pump", 1.4273772433, 47.6052651359, 47.8396},
      {"BLDC · spindle", 0.248101926914, 83.3773751776, 70.4329},
      {"BLDC · power tool", 0.109234356612, 26.0954682595, 47.9944},
      {"BLDC · robot joint", 1.12992044318, 31.1236468621, 53.2475},
      {"BLDC · servo", 3.00170587498, 82.3827454894, 56.2617},
      {"BLDC · long stack", 4.8981681647, 80.9996561141, 43.9745},
      {"PMSM · short pitch", 5.92477912227, 185.484796115, 47.4444},
      {"PMSM · high speed", 1.35290477235, 127.799615445, 63.168},
      {"PMSM · traction", 11.89356827, 410.203097061, 55.9181},
      {"PMSM · ring servo", 3.32347120878, 41.1921940594, 58.9271},
      {"Buried arc · compact", 0.126757444144, 10.2797851526, 30.3763},
      {"Buried arc · distributed", 1.28606862059, 58.5556042308, 28.7389},
      {"Reluctance · 6 pole", 0.284082387525, 27.0639924904, 46.9605},
      {"Wound field · 8 pole", 1.90812800525, 91.9438606348, 48.1724},
      {"Switched reluctance · 12/8", 0.176182887941, 10.0195585533, 38.8231},
      {"Switched reluctance · 18/12", 0.115845189372, 7.3674679454, 36.7006},
  };
  check(std::size(baseline) == examples.size(), "Missing example reference");
  for (const auto& ref : baseline) {
    auto result = analyze(example(ref.name, false), true);
    auto& r = result.data;
    auto near = [&](const std::string& key, double value) {
      check(std::abs(number(r[key]) - value) < 1e-6, std::string(ref.name) + " " + key);
    };
    near("torque", ref.torque);
    near("volts", ref.voltage);
    if (ref.peakTemperature) {
      auto& thermal = r["thermal"];
      check(number(thermal["balance"]) < 1e-6, std::string(ref.name) + " thermal balance");
      check(std::abs(number(thermal["peak"]) - ref.peakTemperature) < 5.,
            std::string(ref.name) + " thermal estimate");
    } else {
      check(!r.contains("thermal"), "Circuit models have no thermal mesh");
    }
  }
  for (const auto& name : keys(sections)) {
    auto p = example("BLDC · external rotor", false);
    useSection(p, name);
    auto result = analyze(p, false);
    check(number(result.data["torque"]) > 0, name);
  }
}

void writeRing(const fs::path& path, int count, double inner, double outer, double fraction,
               double offset, double mid) {
  std::ofstream file(path, std::ios::binary);
  auto write = [&](const auto& data) { file.write(reinterpret_cast<const char*>(&data), sizeof(data)); };
  write(std::array<char, 80>{});
  write(uint32_t(count * 12));
  constexpr int faces[][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                              {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
  for (int i = 0; i < count; ++i) {
    double t = tau * i / count + offset, h = pi * fraction / count;
    XY points[] = {polar(inner, t - h), polar(outer, t - h), polar(outer, t + h), polar(inner, t + h)};
    for (const auto& face : faces)
      for (int k : {1, 2}) {
        write(std::array<float, 3>{});
        for (int j : {face[0], face[k], face[k + 1]}) {
          auto p = points[j % 4];
          write(float(p.x()));
          write(float(p.y()));
          write(float(mid + (j < 4 ? -10.5 : 10.5)));
        }
        write(uint16_t(0));
      }
  }
  check(file.good(), "Cannot write test drawing");
}
void makeDrawing(const fs::path& root, bool rotated) {
  fs::create_directories(root);
  writeRing(root / "Stator_Iron.stl", 12, 34, 40, .98, 0, -5);
  writeRing(root / "Rotor_Iron.stl", 10, 15, 21, .98, 0, rotated ? 5 : -5);
  writeRing(root / "Stator_Slot_Winding.STL", 12, 27, 32.5, .55, rotated ? pi / 12 : 0, -5);
  writeRing(root / "Rotor_Magnet.stl", 10, 22, 25, .75, rotated ? pi / 10 : 0, rotated ? 5 : -5);
  std::ofstream(root / "Unrelated.stl") << "ignored";
}
void testDrawing(const char* path) {
  Session session(defaults(), false);
  session.import_cad(path);
  check(!session.preview.isNull(), session.message);
  check(number(session.project["poles"]) == 10 && number(session.project["stack"]) == 21,
        session.preview.dump());
  session.sweep = {{1, 2, 3, 4, 5}};
  session.project["wireShape"] = "Rectangular";
  session.project["terminalR"] = 200.;
  session.solve_cad();
  session.poll();
  check(session.revision == 2, "Drawing solve failed " + session.message);
  check(session.sweep.empty(), "Imported project retained the old sweep");
  auto& constants = session.output.data["constants"];
  check(number(constants["currentDensity"]) == 20 && number(constants["terminalR20"]) == .2,
        "Wire and terminal resistance");
  auto saved = Value::parse(exportData("Project", session));
  saved["samples"] = 12;
  auto result = analyze(saved, false);
  check(number(result.data["torque"]) != 0, "Saved CAD project");
  session.project["cad"]["original"]["section"] = nullptr;
  session.resize_core("", 0.);
  check(session.project["section"].isString(), "Reset imported unrelated metadata");
  auto before = session.project.dump();
  auto preview = session.sourcePreview.dump();
  auto original = session.solids.front().points.front();
  session.import_cad(path);
  check(!session.preview.isNull(), "Reimport failed");
  session.solids.front().points.front().x() += 10;
  session.discard_cad();
  check(session.project.dump() == before && session.sourcePreview.dump() == preview &&
            session.solids.front().points.front() == original,
        "Discard lost the original CAD preview");
}
#ifdef MOTOR_UI_TESTS
void testViews() {
  auto p = defaults();
  p["samples"] = 12;
  p["magnetic3D"] = true;
  Session session(p, false);
  Scene scene;
  Array data, lines(3);
  auto draw = [&]() {
    lines.values.clear();
    buildGeometry(session, scene, data, lines);
    check(data.shape(0) && data.shape(0) % 3 == 0, "Empty or partial motor geometry");
    for (float v : data.values) check(std::isfinite(v), "Invalid vertex");
    return data.shape(0);
  };
  scene.mode = Field;
  scene.section = true;
  auto flat = draw();
  using Triple = std::array<float, 3>;
  std::map<Triple, Triple> iron;
  auto xyz = [&](size_t i) -> Triple { return {data(i, 0), data(i, 1), data(i, 2)}; };
  auto rgb = [&](size_t i) -> Triple { return {data(i, 6), data(i, 7), data(i, 8)}; };
  for (size_t i = 0; i < flat; ++i) {
    if (int(data(i, 10)) != Iron) continue;
    auto inserted = iron.emplace(xyz(i), rgb(i));
    check(inserted.first->second == rgb(i), "Smoothed steel colors disagree at a shared node");
  }
  bool boundary = false;
  for (size_t i = 0; i < flat; ++i) {
    if (int(data(i, 10)) != Coil) continue;
    auto other = iron.find(xyz(i));
    if (other != iron.end() && other->second != rgb(i)) boundary = true;
  }
  check(boundary, "Smoothing mixed steel and copper across a material boundary");
  auto& geometry = *session.output.geometry;
  const size_t rim = geometry.stator.theta.size() + geometry.rotor.theta.size();
  for (int frame : {0, 1, 7}) {
    scene.frame = frame;
    scene.rotor = false;
    auto stator = draw();
    scene.rotor = true;
    scene.stator = false;
    auto rotor = draw();
    scene.stator = true;
    check(draw() == stator + rotor + 3 * rim, "Section missing the interpolated air gap strip");
    size_t span = 0;
    double area = 0.;
    for (size_t i = 0; i < data.shape(0); i += 3) {
      if (int(data(i, 10)) != Air) continue;
      auto radius = [&](size_t j) { return std::hypot(data(j, 0), data(j, 1)); };
      double lo = std::min({radius(i), radius(i + 1), radius(i + 2)});
      double hi = std::max({radius(i), radius(i + 1), radius(i + 2)});
      if (std::abs(lo - 1000 * std::min(geometry.stator.radius, geometry.rotor.radius)) < 1.e-4 &&
          std::abs(hi - 1000 * std::max(geometry.stator.radius, geometry.rotor.radius)) < 1.e-4) {
        ++span;
        auto edge = [&](size_t j) -> XY { return XY(data(j, 0) - data(i, 0), data(j, 1) - data(i, 1)); };
        XY a = edge(i + 1), b = edge(i + 2);
        area += .5 * std::abs(a.x() * b.y() - a.y() * b.x());
      }
    }
    check(span == rim, "Air gap triangles do not connect the rotor to the stator");
    auto rimArea = [](const Domain& side) {
      double area = 0.;
      double previous = side.theta.back() - tau;
      for (double angle : side.theta) {
        area += .5 * sq(1000 * side.radius) * std::sin(angle - previous);
        previous = angle;
      }
      return area;
    };
    double expected = std::abs(rimArea(geometry.stator) - rimArea(geometry.rotor));
    check(std::abs(area - expected) < 1.e-4 * expected, "Folded or overlapping gap triangles");
    flat = stator + rotor;
  }
  scene.frame = 0;
  auto narrow = defaults();
  merge(narrow, object({{"radius", 300.}, {"gap", .05}, {"samples", 18}, {"mesh", 1}}));
  Session coarse(narrow, false);
  check(coarse.output.geometry && !coarse.output.geometry->gapResolved &&
            coarse.output.data["warnings"].dump().find("Air gap overlay hidden") != std::string::npos,
        "Unresolvable gap was not flagged");
  auto coarseCount = [&](bool rotor, bool stator) {
    Scene view;
    view.mode = Field;
    view.section = true;
    view.rotor = rotor;
    view.stator = stator;
    Array points, edges(3);
    buildGeometry(coarse, view, points, edges);
    return points.shape(0);
  };
  check(coarseCount(true, true) == coarseCount(true, false) + coarseCount(false, true),
        "Air gap overlay folded across the coarse rotor mesh");
  scene.section = false;
  for (bool smooth : {false, true}) {
    scene.smooth = smooth;
    check(draw() > 2 * flat, "Field Section toggle ignored");
    using Sample = std::array<float, 8>;
    std::set<Sample> caps;
    auto sample = [&](size_t i) -> Sample {
      return {data(i, 0), data(i, 1), data(i, 2), data(i, 6),
              data(i, 7), data(i, 8), data(i, 9), data(i, 10)};
    };
    for (size_t i = 0; i < data.shape(0); ++i)
      if (std::abs(data(i, 5)) > .5f) caps.insert(sample(i));
    bool steelField = false;
    for (size_t i = 0; i < data.shape(0); ++i) {
      if (std::abs(data(i, 5)) > .5f) continue;
      check(caps.count(sample(i)), "Sidewall color or probe disagrees with its adjacent field cell");
      if (int(data(i, 10)) == Iron && data(i, 9) > 0) steelField = true;
    }
    check(steelField, "No field on extruded steel walls");
  }
  scene.mode = Volume;
  scene.slice = true;
  for (int layer : {0, session.output.geometry->nz - 1}) {
    scene.layer = layer;
    draw();
    for (size_t i = 0; i < data.shape(0); ++i)
      check(int(data(i, 10)) == Air, "Exterior slice has solid matter");
  }
  Scratch source;
  makeDrawing(source.path, false);
  writeRing(source.path / "Stator_Slot_Winding.STL", 12, 27, 32.5, .55, 0, -3);
  session.import_cad(raisim::pathUtf8(source.path));
  check(!session.preview.isNull(), session.message);
  session.project["wireShape"] = "Rectangular";
  session.project["samples"] = 12;
  scene.mode = Assembly;
  scene.preview = true;
  scene.coils = true;
  auto withStrands = draw();
  check(text(session.preview["wire_error"]).empty(), text(session.preview["wire_error"]));
  scene.coils = false;
  auto hidden = draw();
  check(hidden < withStrands, "CAD coil toggle did not hide the conductors");
  session.preview["page"] = 3;
  check(draw() > hidden, "Original winding blocks not visible in Solids");
  session.solve_cad();
  session.poll();
  check(session.revision == 2, session.message);
  scene.preview = false;
  scene.coils = true;
  auto before = draw();
  scene.section = true;
  draw();
  bool cutWires = false;
  for (size_t i = 0; i < data.shape(0); ++i) {
    if (data(i, 10) >= 8) cutWires = true;
    check(data(i, 2) == 0, "An offset winding floated above the section plane");
  }
  check(cutWires, "Winding absent from the CAD section");
  scene.section = false;
  scene.liveWires = true;
  session.project["turns"] = 4;
  check(draw() < before && number(session.solved["turns"]) == 12,
        "Live wire preview overwrote or ignored the last solve");
}
#endif

void testGeneratedDrawing() {
  Scratch scratch;
  auto parent = scratch.path / "folder", root = parent / "drawing";
  makeDrawing(root, false);
  std::ofstream(parent / "assembly.step") << "Ignored when all STL groups are present";
  testDrawing(raisim::pathUtf8(parent).c_str());
  makeDrawing(root, true);
  Session s(defaults(), false);
  s.import_cad(raisim::pathUtf8(parent));
  check(!s.project["cad"].isNull(), s.preview.dump());
  auto p = s.project;
  p["samples"] = 12;
  p["round_wire"] = false;
  Design d(p);
  check(std::abs(d.overlap() - .011) < 1e-10 && std::abs(number(s.core_dimensions()[1]) - 11) < 1e-8,
        "Overlapping stack length ignores axial offsets");
  double expected = .5 * (sq(32.5) - sq(27)) * std::sin(.55 * tau / 12);
  check(std::abs(d.slotArea - expected) < .001, "Imported winding area");
  check(std::abs(Winding(d).wire - expected * d.fill / (200 * d.turns)) < 1e-5,
        "Fill used a synthetic slot width");
  Geometry g(d);
  check(std::abs(g.stator.edge - .040) < 1e-7 &&
            std::abs(g.rotor.edge - .015 * std::cos(.98 * pi / 10)) < 1e-7,
        "CAD mesh clipped a steel boundary");
  for (int rotor = 0; rotor < 2; ++rotor) {
    const auto& domain = rotor ? g.rotor : g.stator;
    for (const auto& contour : d.cuts[rotor]) {
      if (contour.tag <= 2) continue;
      int hits = 0;
      for (const auto& c : domain.cells) {
        XY p = XY::Zero();
        for (int id : c.id) p += domain.nodes[id] * (1000. / 3.);
        if (!contour.contains(p)) continue;
        int expectedTag = rotor ? (contour.group % 2 ? South : North) : Coil;
        check(c.group == contour.group && c.tag == expectedTag,
              "One rotated magnet or winding was split across groups");
        ++hits;
      }
      check(hits > 0, "A rotated slot or magnet was lost");
    }
  }
  p["magnetic3D"] = true;
  auto shifted = analyze(p, false);
  auto& volume = *shifted.geometry;
  for (int k = 0; k < volume.nz; ++k) {
    double z = 500 * (volume.levels[k] + volume.levels[k + 1]);
    auto begin = volume.tags.begin() + k * volume.nr * volume.nt;
    auto end = begin + volume.nr * volume.nt;
    check((std::find(begin, end, Coil) != end) == (std::abs(z + 5) < 10.5), "Stator axial offset");
    check((std::find(begin, end, North) != end) == (std::abs(z - 5) < 10.5), "Rotor axial offset");
  }
  p["magnetic3D"] = false;
  p["cad"]["statorCenter"] = 0.;
  p["cad"]["rotorCenter"] = 0.;
  auto centered = analyze(p, false);
  check(std::abs(number(centered.data["torque"]) * 11 - number(shifted.data["torque"]) * 21) < 1.e-6,
        "2D torque ignored the measured overlap");
  fs::create_directory(parent / "other");
  fs::rename(root / "Rotor_Iron.stl", parent / "other/Rotor_Iron.stl");
  rejects([&] { readSolids(raisim::pathUtf8(parent)); }, "Mixed two drawing folders");
  fs::rename(parent / "other/Rotor_Iron.stl", root / "Rotor_Iron.stl");
  fs::copy_file(root / "Rotor_Iron.stl", root / "Rotor_Core.stl");
  rejects([&] { readSolids(raisim::pathUtf8(parent)); }, "Duplicate role allowed");
}
}

int main(int argc, char** argv) {
  try {
    int role = 0;
    for (const auto& file : drawingFiles) {
      ++role;
      check(drawingRole(file.filename) == role && drawingRole(file.alternate) == role, file.role);
    }
    if (argc == 3 && std::string(argv[1]) == "--drawing") {
      testDrawing(argv[2]);
      return 0;
    }
#ifdef MOTOR_UI_TESTS
    if (argc == 2 && std::string(argv[1]) == "--views") {
      testViews();
      return 0;
    }
#endif
    if (argc == 2 && std::string(argv[1]) == "--drawing") {
      testGeneratedDrawing();
      return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--files") {
      testFiles();
      return 0;
    }
    if (argc == 2 && std::string(argv[1]) == "--fields") {
      testFields();
      return 0;
    }
    if (argc == 2) {
      std::string dir = argv[1];
      check(motor::readSolids(dir + "/two_blocks.step").size() == 2, "STEP import");
      check(motor::readSolids(dir + "/block_mm.iges").size() == 1, "IGES import");
      return 0;
    }
    testSession();
    testConvergence();
    testPresets();
    check(sectionThumbnails().size() == 30, "Section library");
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
