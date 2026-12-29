#include "Session.hpp"
#include <raisim/PathUtils.hpp>
#include <fstream>
#include <sstream>
#include <iomanip>
#ifndef __EMSCRIPTEN__
#include <random>
#ifdef _WIN32
#include <windows.h>
#endif
#endif

namespace motor {
bool hasExtension(const std::string& path, const std::string& extension) {
  auto ext = raisim::pathUtf8(raisim::pathFromUtf8(path).extension());
  for (char& c : ext)
    if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  return ext == extension;
}
bool isProject(const std::string& path) {
  std::error_code ec;
  if (std::filesystem::is_directory(raisim::pathFromUtf8(path), ec)) return false;
  for (auto ext : {".stp", ".step", ".igs", ".iges", ".rfs", ".stl"})
    if (hasExtension(path, ext)) return false;
  return true;
}
#ifndef __EMSCRIPTEN__
void saveFile(const std::string& path, bool replace,
              const std::function<bool(const std::filesystem::path&)>& writer) {
  namespace fs = std::filesystem;
  auto target = raisim::pathFromUtf8(path);
  auto existing = fs::symlink_status(target);
  if (fs::exists(existing)) {
    if (!replace) throw std::runtime_error("File exists. Enable replacement or change path.");
    if (!fs::is_regular_file(existing)) throw std::runtime_error("Choose a regular output file.");
  }
  auto dir = target.parent_path() / (".motor-save-" + std::to_string(std::random_device{}()));
  if (!fs::create_directory(dir)) throw std::runtime_error("Could not create a temporary save folder.");
  struct Cleanup {
    fs::path folder, file;
    ~Cleanup() {
      std::error_code ignored;
      fs::remove(file, ignored);
      fs::remove(folder, ignored);
    }
  } tmp{dir, dir / "contents"};
  if (!writer(tmp.file)) throw std::runtime_error("Could not write " + path);
#ifdef _WIN32
  if (!MoveFileExW(tmp.file.c_str(), target.c_str(), replace ? MOVEFILE_REPLACE_EXISTING : 0))
    throw std::system_error(GetLastError(), std::system_category(), "Could not save " + path);
#else
  if (fs::exists(existing)) fs::permissions(tmp.file, existing.permissions() & fs::perms::all);
  if (replace)
    fs::rename(tmp.file, target);
  else
    fs::create_hard_link(tmp.file, target);
#endif
}
void writeFile(const std::string& path, const std::string& bytes, bool replace) {
  saveFile(path, replace, [&](const std::filesystem::path& target) {
    std::ofstream file(target, std::ios::binary);
    file.write(bytes.data(), std::streamsize(bytes.size()));
    file.close();
    return bool(file);
  });
}
#endif
Value readProject(const std::string& name) {
  auto path = raisim::pathFromUtf8(name);
  if (std::filesystem::file_size(path) > 64 * 1024 * 1024)
    throw std::invalid_argument("Project exceeds 64 MiB.");
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("Cannot open " + name);
  std::ostringstream data;
  data << file.rdbuf();
  auto p = normalize(Value::parse(data.str()));
  Design check(p);
  return p;
}
std::string exportData(const std::string& action, Session& s) {
  auto& out = s.output;
  if (action == "Project") {
    auto project = normalize(s.project);
    Design check(project);
    if (check.kind != "induction" && check.kind != "dc") {
      Winding winding(check);
      if (check.round_wire) packWires(check);
      magneticSectors(check, winding, Geometry(check));
    }
    auto bytes = project.dump();
    if (bytes.size() > 64 * 1024 * 1024) throw std::invalid_argument("Project exceeds 64 MiB.");
    return bytes;
  }
  if (action == "Actuator") {
    if (out.data["xml"].isNull())
      throw std::invalid_argument("Actuator export requires a positive torque PM drive.");
    return text(out.data["xml"]);
  }
  std::ostringstream buffer;
  buffer.imbue(std::locale::classic());
  buffer << std::setprecision(12);
  if (action == "Solution") {
    auto root = out.data;
    root["project"] = s.solved;
    root["charts"] = out.charts;
    if (out.geometry) {
      auto& g = *out.geometry;
      for (int i = 0; i < 2; i++) {
        auto& side = i ? g.rotor : g.stator;
        auto obj = object();
        for (auto& p : side.nodes) obj["nodes"].push(list({p.x() * 1000, p.y() * 1000}));
        for (auto& c : side.cells) {
          obj["triangles"].push(arrayOf(c.id));
          obj["material"].push(c.tag);
        }
        obj["radius"] = side.radius * 1000;
        obj["edge"] = side.edge * 1000;
        obj["boundary"] = side.theta.size();
        root[i ? "rotor" : "stator"] = std::move(obj);
      }
      if (root.contains("thermal")) {
        for (auto& p : g.thermalNodes)
          root["thermal"]["nodes"].push(list({1000 * p.x(), 1000 * p.y(), 1000 * p.z()}));
        for (auto& f : g.thermalFaces) root["thermal"]["faces"].push(arrayOf(f));
        root["thermal"]["temperature"] = arrayOf(g.temperature);
      }
      if (!g.flux.empty()) {
        auto& v = root["magnetic3D"];
        v["shape"] = list({g.nz, g.nr, g.nt});
        for (double x : g.radii) v["radii"].push(x * 1000);
        for (double x : g.levels) v["z"].push(x * 1000);
        v["material"] = arrayOf(g.tags);
        for (auto& x : g.flux) {
          v["radial"].push(x.x());
          v["tangent"].push(x.y());
          v["axial"].push(x.z());
          v["magnitude"].push(x.norm());
        }
      }
      buffer << "{";
      for (auto& [key, v] : root.asObject())
        if (key != "frames") buffer << Value(key).dump() << ":" << v.dump() << ",";
      buffer << "\"frames\":[";
      for (size_t i = 0; i < g.frames.size(); i++) {
        auto& f = g.frames[i];
        if (i) buffer << ',';
        buffer << "{\"index\":" << f.index << ",\"angle\":" << f.angle
               << ",\"gap\":" << arrayOf(f.gap).dump();
        for (int j = 0; j < 2; j++) {
          auto& x = j ? f.r : f.s;
          buffer << (j ? ",\"rotor\":[" : ",\"stator\":[");
          for (int k = 0; k < x.size(); k++) {
            if (k) buffer << ',';
            buffer << 1000 * x[k];
          }
          buffer << ']';
        }
        buffer << '}';
      }
      buffer << "]}";
      return buffer.str();
    }
    return root.dump();
  }
  if (action == "Sweep") {
    if (s.sweep.empty()) throw std::invalid_argument("Run a sweep before exporting results.");
    buffer << s.sweep_key
           << (s.sweep_key == "lamination" ? ",iron_W,eddy_W,hysteresis_W,efficiency_pct"
                                           : ",torque_Nm,shaft_W,efficiency_pct,volts_V")
           << '\n';
    for (auto& row : s.sweep) {
      for (size_t i = 0; i < row.size(); i++) {
        if (i) buffer << ',';
        buffer << row[i];
      }
      buffer << '\n';
    }
  } else if (action == "Tables") {
    buffer << "table,x,series,value\n";
    for (const auto& item : out.constants.asArray())
      buffer << "Motor constants,," << text(item.at(0)) << " (" << text(item.at(2)) << "),"
             << number(item.at(1)) << '\n';
    if (out.data.contains("ironLoss"))
      for (const auto& [key, v] : out.data["ironLoss"].asObject())
        if (v.isNumber()) buffer << "Iron loss,," << key << ',' << number(v) << '\n';
    for (auto& [title, chart] : out.charts.asObject()) {
      if (chart.size() != 5) continue;
      auto& series = chart.at(3);
      for (size_t j = 1; j < series.size(); j++)
        for (size_t i = 0; i < series.at(j).size(); i++) {
          buffer << title << ',' << number(series.at(0).at(i)) << ',' << text(chart.at(2).at(j - 1))
                 << ',';
          if (!series.at(j).at(i).isNull()) buffer << number(series.at(j).at(i));
          buffer << '\n';
        }
    }
  } else
    throw std::invalid_argument("Unknown export.");
  return buffer.str();
}
void Session::file(const std::string& action, const std::string& path, bool replace) {
  try {
    if (action == "Open") {
      if (busy || !preview.isNull())
        throw std::invalid_argument("Finish the current operation before opening a project.");
      if (isProject(path)) {
        auto next = readProject(path);
        start();
        pending = std::move(next);
        opening = true;
      } else
        import_cad(path);
      return;
    }
    if (action == "Project" && !isProject(path))
      throw std::invalid_argument("Choose a project name distinct from a CAD source.");
    auto bytes = exportData(action, *this);
#ifdef __EMSCRIPTEN__
    auto name = action == "Project" && !hasExtension(path, ".json") ? path + ".json" : path;
    EM_ASM(
        { globalThis["raisimMotor"]["download"](UTF8ToString($0), HEAPU8.slice($1, $1 + $2)); },
        name.c_str(), bytes.data(), bytes.size());
#else
    writeFile(path, bytes, replace);
#endif
    message = "Saved " + path;
  } catch (std::exception& e) {
    message = e.what();
  }
}
void Session::publish(size_t vertices, int frame) {
#ifdef __EMSCRIPTEN__
  auto& r = output.data;
  Value state = object({{"revision", revision},
                        {"pending", busy},
                        {"message", message},
                        {"progress", progress},
                        {"orthographic", orthographic},
                        {"rulerMm", ruler_mm},
                        {"rulerDegrees", ruler_degrees},
                        {"preview", !preview.isNull()},
                        {"slots", project["slots"]},
                        {"poles", project["poles"]},
                        {"stack", project["stack"]},
                        {"lamination", project["lamination"]},
                        {"frame", frame},
                        {"vertices", vertices},
                        {"frames", output.geometry ? output.geometry->frames.size() : 0},
                        {"torque", r["torque"]},
                        {"heat", r.contains("thermal")}});
  if (!preview.isNull()) state["files"] = preview["source_details"];
  if (r.contains("calculatedTerminal")) state["calculatedTerminal"] = r["calculatedTerminal"];
  if (r.contains("constants")) state["constants"] = r["constants"];
  if (r.contains("saturation")) state["saturation"] = r["saturation"];
  if (r.contains("ironLoss")) state["ironLoss"] = r["ironLoss"]["total"];
  if (r.contains("magnetic3D")) state["volume"] = r["magnetic3D"]["cells"];
  auto data = state.dump();
  EM_ASM({ globalThis["raisimMotor"]["update"](UTF8ToString($0)); }, data.c_str());
#endif
}
}
