#include "Session.hpp"
#include <Eigen/Geometry>
#include <raisim/PathUtils.hpp>
#include <filesystem>
#include <fstream>
#include <map>
#include <cstring>
#include <random>
#include <sstream>
#ifndef __EMSCRIPTEN__
#ifdef _WIN32
#include <process.h>
#else
#include <spawn.h>
#include <sys/wait.h>
#include <cerrno>
extern char** environ;
#endif
#endif

namespace motor {
namespace fs = std::filesystem;
namespace {
using Path = fs::path;
void require(bool ok, const char* why) {
  if (!ok) throw std::invalid_argument(why);
}
std::string lower(std::string s) {
  for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
  return s;
}
std::vector<Solid> surface(Path file) {
  std::ifstream stream(file);
  stream.imbue(std::locale::classic());
  std::string header;
  int version, n, m;
  require(bool(stream >> header >> version >> n >> m) && header == "RAISIM_FEM_SURFACE" &&
              version == 2 && n > 0 && n <= 1000000 && m > 0 && m <= 1000000,
          "Invalid CAD surface.");
  std::vector<Vector> xyz(n);
  for (auto& p : xyz) {
    require(bool(stream >> p.x() >> p.y() >> p.z()) && p.allFinite(), "Invalid CAD coordinates.");
    p *= 1000;
  }
  std::map<int, Solid> map;
  for (int i = 0; i < m; i++) {
    int a, b, c, id, face;
    require(
        bool(stream >> a >> b >> c >> id >> face) && std::min({a, b, c}) >= 0 && std::max({a, b, c}) < n,
        "Invalid triangle index.");
    auto& s = map[id];
    s.points.insert(s.points.end(), {xyz[a], xyz[b], xyz[c]});
  }
  std::vector<Solid> out;
  for (auto& [id, s] : map) {
    s.name = "Solid " + std::to_string(id);
    out.push_back(std::move(s));
  }
  return out;
}
#ifndef __EMSCRIPTEN__
std::vector<Solid> convert(Path file) {
  auto exe = fs::path(RAISIM_MOTOR_SDK) / "raisim" / "bin" / "raisim_fem_mesher";
#ifdef _WIN32
  exe += ".exe";
#endif
  if (auto path = std::getenv("RAISIM_SDK"))
    exe = raisim::pathFromUtf8(path) / "raisim" / "bin" / exe.filename();
  if (auto path = std::getenv("RAISIM_FEM_MESHER")) exe = raisim::pathFromUtf8(path);
  require(fs::is_regular_file(exe), "Set RAISIM_FEM_MESHER to the SDK mesher executable.");
  auto dir = fs::temp_directory_path() / ("motor-" + std::to_string(std::random_device{}()));
  require(fs::create_directory(dir), "Unable to create temporary CAD directory.");
  struct Clean {
    Path dir;
    ~Clean() {
      std::error_code error;
      fs::remove_all(dir, error);
    }
  } cleanup{dir};
  Path target = dir / "assembly.rfs";
#ifdef _WIN32
  auto quote = [](const Path& p) { return L"\"" + p.wstring() + L"\""; };
  auto name = quote(exe), input = quote(file), output = quote(target);
  auto status = _wspawnl(_P_WAIT, exe.c_str(), name.c_str(), L"--input", input.c_str(), L"--output",
                         output.c_str(), L"--surface-only", L"--edge-length", L".001",
                         L"--surface-tolerance", L".00001", L"--deterministic", nullptr);
#else
  Strings args{exe.string(),          "--input",        file.string(),    "--output",
               target.string(),       "--surface-only", "--edge-length",  ".001",
               "--surface-tolerance", ".00001",         "--deterministic"};
  std::vector<char*> argv;
  for (auto& arg : args) argv.push_back(arg.data());
  argv.push_back(nullptr);
  pid_t child;
  int status = 0;
  require(!posix_spawn(&child, exe.c_str(), nullptr, nullptr, argv.data(), environ),
          "Could not launch SDK mesher.");
  while (waitpid(child, &status, 0) < 0)
    if (errno != EINTR) throw std::runtime_error("CAD process failed.");
#endif
  require(status == 0, "Could not tessellate the assembly.");
  return surface(target);
}
#endif
int roleFor(const Path& file) {
  auto name = lower(raisim::pathUtf8(file.stem()));
  std::string letters;
  for (char c : name)
    if (c >= 'a' && c <= 'z') letters += c;
  auto ends = [&](const std::string& key) {
    return letters.size() >= key.size() &&
           letters.compare(letters.size() - key.size(), key.size(), key) == 0;
  };
  if (ends("statorlamination") || ends("statorcore") || ends("statoriron")) return 1;
  if (ends("rotorlamination") || ends("rotorcore") || ends("rotoriron")) return 2;
  if (ends("slotarea") || ends("slotareas") || ends("windingarea") || ends("statorslotwinding"))
    return 3;
  if (ends("rotormagnet") || ends("rotormagnets")) return 4;
  return 0;
}
void readStl(const Path& file, int role, std::vector<Solid>& out) {
  std::ifstream in(file, std::ios::binary);
  in.seekg(80);
  uint32_t n = 0;
  in.read(reinterpret_cast<char*>(&n), 4);
  require(n && n <= 1000000 && fs::file_size(file) == 84 + size_t(n) * 50,
          "Expected a binary STL in mm.");
  std::vector<int> parent(n);
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](int j) {
    while (parent[j] != j) {
      parent[j] = parent[parent[j]];
      j = parent[j];
    }
    return j;
  };
  std::map<std::array<float, 3>, int> nodes;
  std::vector<Vector> points;
  for (int i = 0; i < int(n); i++) {
    in.ignore(12);
    for (int j = 0; j < 3; j++) {
      std::array<float, 3> p{};
      in.read(reinterpret_cast<char*>(p.data()), 12);
      Vector v(p[0], p[1], p[2]);
      require(in.good() && v.allFinite(), "Invalid STL coordinates.");
      points.push_back(v);
      auto [it, inserted] = nodes.emplace(p, i);
      if (!inserted) parent[root(i)] = root(it->second);
    }
    in.ignore(2);
  }
  std::map<int, size_t> groups;
  for (int j = 0; j < int(n); j++) {
    auto [it, fresh] = groups.emplace(root(j), out.size());
    if (fresh)
      out.push_back(
          {raisim::pathUtf8(file.filename()) + " #" + std::to_string(groups.size()), role, {}});
    auto& v = out[it->second].points;
    v.insert(v.end(), points.begin() + 3 * j, points.begin() + 3 * j + 3);
  }
}
Value section(const std::vector<Solid>& solids, Value& preview) {
  auto& origin = preview["center"];
  Vector center(number(origin.at(0)), number(origin.at(1)), number(origin.at(2)));
  auto cuts = list();
  double lo[5] = {}, hi[5] = {}, z0[5] = {}, z1[5] = {};
  for (int i = 0; i < 5; i++) {
    lo[i] = z0[i] = 1e100;
    z1[i] = -1e100;
  }
  int slots = 0, poles = 0;
  for (auto& s : solids) {
    int k = s.role;
    if (!k) continue;
    auto edges = list();
    double bottom = 1e100, top = -1e100;
    for (size_t j = 0; j < s.points.size(); j += 3) {
      XY hits[3];
      int count = 0;
      for (int i = 0; i < 3; i++) {
        Vector a = s.points[j + i] - center, b = s.points[j + (i + 1) % 3] - center;
        bottom = std::min(bottom, a.z());
        top = std::max(top, a.z());
        if ((a.z() < 0) == (b.z() < 0)) continue;
        XY x = (a + (b - a) * (a.z() / (a.z() - b.z()))).head<2>();
        hits[count++] = x;
      }
      if (count == 2 && (hits[0] - hits[1]).squaredNorm() > 1e-16) {
        XY a = hits[0], b = hits[1], v = b - a;
        lo[k] = std::min(lo[k], (a + v * std::clamp(-a.dot(v) / v.squaredNorm(), 0., 1.)).norm());
        hi[k] = std::max({hi[k], a.norm(), b.norm()});
        edges.push(list({a.x(), a.y(), b.x(), b.y()}));
      }
    }
    if (!edges.size()) continue;
    z0[k] = std::min(z0[k], bottom);
    z1[k] = std::max(z1[k], top);
    slots += k == 3;
    poles += k == 4;
    cuts.push(list({k, edges}));
  }
  require(hi[1] && hi[2] && slots >= 3 && poles >= 2,
          "Assign both cores, slots and magnets at a shared axial section.");
  bool outer = lo[2] > lo[1];
  double radius = outer ? std::max(hi[1], hi[3]) : std::min(lo[1], lo[3]);
  double gap = outer ? std::min(lo[2], lo[4]) - radius : radius - std::max(hi[2], hi[4]);
  require(gap > .049, "Check rotor/stator assignments and center. No positive radial gap.");
  double face = radius + (outer ? gap : -gap);
  double depth = outer ? radius - lo[3] : hi[3] - radius;
  double height = outer ? hi[4] - face : face - lo[4];
  double yoke = outer ? lo[3] - lo[1] : hi[1] - hi[3];
  double back = outer ? hi[2] - hi[4] : lo[4] - lo[2];
  require(depth > 0 && height > 0 && yoke > 0 && back > 0,
          "Check the radial order of the two cores, winding slots and magnets.");
  auto original = object({{"outer", outer},
                          {"slots", slots},
                          {"poles", poles},
                          {"radius", radius},
                          {"gap", gap},
                          {"stack", z1[1] - z0[1]},
                          {"rotorStack", z1[2] - z0[2]},
                          {"height", height},
                          {"depth", depth},
                          {"back", back},
                          {"yoke", yoke}});
  return object({{"path", preview["path"]},
                 {"radial", true},
                 {"statorCenter", .5 * (z0[1] + z1[1])},
                 {"rotorCenter", .5 * (z0[2] + z1[2])},
                 {"wireCenter", .5 * (z0[3] + z1[3])},
                 {"wireStack", z1[3] - z0[3]},
                 {"original", original},
                 {"cuts", std::move(cuts)}});
}
}
int drawingRole(const std::string& name) { return roleFor(raisim::pathFromUtf8(name)); }
std::vector<Solid> readSolids(const std::string& name) {
  Path path = raisim::pathFromUtf8(name);
  if (fs::is_directory(path)) {
    std::vector<Solid> out;
    std::array<Path, 5> groups;
    Path parent, assembly;
    size_t bytes = 0, entries = 0, assemblies = 0;
    for (fs::recursive_directory_iterator it(path), end; it != end; ++it) {
      const auto& e = *it;
      require(++entries <= 10000, "Choose a smaller folder containing one motor drawing.");
      auto name = raisim::pathUtf8(e.path().filename());
      if (name.empty() || name.front() == '.' || e.is_symlink()) {
        it.disable_recursion_pending();
        continue;
      }
      if (it.depth() >= 3) it.disable_recursion_pending();
      if (!e.is_regular_file()) continue;
      auto ext = lower(raisim::pathUtf8(e.path().extension()));
      if (ext == ".step" || ext == ".stp" || ext == ".iges" || ext == ".igs") {
        assembly = e.path();
        ++assemblies;
      }
      if (ext != ".stl") continue;
      int role = drawingRole(name);
      if (!role) continue;
      require(parent.empty() || parent == e.path().parent_path(), "Choose a single STL drawing folder.");
      parent = e.path().parent_path();
      require(groups[role].empty(), "Duplicate STL part group.");
      groups[role] = e.path();
      require(e.file_size() <= (128u << 20) - bytes, "STL folder exceeds 128 MB.");
      bytes += size_t(e.file_size());
    }
    if (parent.empty() && assemblies == 1) return readSolids(raisim::pathUtf8(assembly));
    for (int role = 1; role <= 4; ++role)
      require(!groups[role].empty(), "Incomplete STL drawing folder.");
    for (int role = 1; role <= 4; ++role) readStl(groups[role], role, out);
    return out;
  }
  auto ext = lower(raisim::pathUtf8(path.extension()));
  if (ext == ".rfs") return surface(path);
#ifndef __EMSCRIPTEN__
  if (ext == ".step" || ext == ".stp" || ext == ".iges" || ext == ".igs") {
    require(fs::file_size(path) <= (256u << 20), "CAD file exceeds 256 MB.");
    return convert(path);
  }
#endif
  throw std::invalid_argument("Choose a STEP or IGES assembly or STL folder.");
}
void Contour::add(const XY& a, const XY& b) {
  require(a.allFinite() && b.allFinite() && a.norm() < 1.e5 && b.norm() < 1.e5,
          "Invalid CAD section coordinates.");
  lo = lo.cwiseMin(a).cwiseMin(b);
  hi = hi.cwiseMax(a).cwiseMax(b);
  edges.emplace_back(a.x(), a.y(), b.x(), b.y());
}
bool Contour::contains(const XY& p) const {
  if ((p.array() < lo.array()).any() || (p.array() > hi.array()).any()) return false;
  bool inside = false;
  for (const auto& e : edges)
    if ((e[1] > p.y()) != (e[3] > p.y()) &&
        p.x() < e[0] + (p.y() - e[1]) * (e[2] - e[0]) / (e[3] - e[1]))
      inside = !inside;
  return inside;
}
double Contour::area() const {
  std::vector<std::pair<double, size_t>> events;
  for (size_t i = 0; i < edges.size(); ++i) {
    const auto& e = edges[i];
    if (e[0] == e[2]) continue;
    events.emplace_back(e[0], i);
    events.emplace_back(e[2], i);
  }
  std::sort(events.begin(), events.end());
  std::vector<size_t> active;
  std::vector<double> hits;
  double sum = 0, last = lo.x();
  for (const auto& [x, i] : events) {
    if (x - last > 1e-8) {
      double mid = .5 * (x + last);
      hits.clear();
      for (size_t j : active) {
        const auto& e = edges[j];
        hits.push_back(e[1] + (mid - e[0]) * (e[3] - e[1]) / (e[2] - e[0]));
      }
      require(hits.size() % 2 == 0, "The winding section is not closed.");
      std::sort(hits.begin(), hits.end());
      for (size_t k = 0; k < hits.size(); k += 2) sum += (x - last) * (hits[k + 1] - hits[k]);
    }
    last = x;
    auto it = std::find(active.begin(), active.end(), i);
    if (it == active.end())
      active.push_back(i);
    else
      active.erase(it);
  }
  require(std::isfinite(sum) && sum > 1e-8, "Empty winding section.");
  return sum;
}
void prepareCad(Design& d) {
  const auto& orig = get(d.cad, "original");
  for (int rotor = 0; rotor < 2; ++rotor) {
    RadialTransform transform(orig, rotor, d.outer, d.radius, d.gap, rotor ? d.height : d.depth,
                              rotor ? d.back : d.yoke);
    auto& cuts = d.cuts[rotor];
    int count = rotor ? d.poles : d.slots;
    double pitch = tau / count;
    std::vector<std::pair<double, size_t>> order;
    for (const auto& item : get(d.cad, "cuts").asArray()) {
      require(item.size() == 2 && item.at(0).isInteger() && number(item.at(0)) >= 1 &&
                  number(item.at(0)) <= 4,
              "Unknown CAD assignment.");
      int tag = read<int>(item.at(0));
      if (bool(rotor) != (tag == 2 || tag == 4)) continue;
      auto& cut = cuts.emplace_back();
      cut.tag = tag;
      XY center = XY::Zero();
      double length = 0;
      for (const auto& e : item.at(1).asArray()) {
        require(e.size() == 4, "Malformed CAD section edge.");
        XY a = transform(XY(number(e.at(0)), number(e.at(1))));
        XY b = transform(XY(number(e.at(2)), number(e.at(3))));
        cut.add(a, b);
        double weight = (a - b).norm();
        center += .5 * weight * (a + b);
        length += weight;
      }
      require(length > 1e-8 && std::isfinite(length), "Empty CAD section.");
      if (tag <= 2) continue;
      center /= length;
      require(center.norm() > 1e-8 && center.allFinite(), "Invalid slot or magnet center.");
      if (!rotor) d.coilRadius += center.norm() / count;
      double angle = std::atan2(center.y(), center.x());
      order.emplace_back(std::fmod(angle + .5 * pitch + tau, tau) - .5 * pitch, cuts.size() - 1);
    }
    require(int(order.size()) == count, "CAD winding or magnet count changed.");
    std::sort(order.begin(), order.end());
    for (int i = 0; i < count; ++i) {
      auto [angle, index] = order[i];
      double next = i + 1 < count ? order[i + 1].first : order.front().first + tau;
      require(std::abs(next - angle - pitch) <= .04 * pitch,
              "Check the rotation axis and use evenly spaced slots and magnets.");
      auto& cut = cuts[index];
      cut.group = i;
      if (rotor) continue;
      d.slotAngles.push_back(angle);
      auto& profile = d.slotProfiles.emplace_back();
      Eigen::Rotation2Dd rotate(-angle);
      for (const auto& e : cut.edges) profile.add(rotate * e.head<2>(), rotate * e.tail<2>());
      double area = profile.area();
      d.slotArea = i == 0 ? area : std::min(d.slotArea, area);
    }
  }
}
void importGeometry(Domain& side, const Design& d, bool rotor) {
  std::vector<int> active(rotor ? d.poles : d.slots);
  for (auto& cell : side.cells) {
    XY p = XY::Zero();
    for (int id : cell.id) p += side.nodes[id] * (1000. / 3.);
    cell.tag = Air;
    if (*std::max_element(cell.id.begin(), cell.id.end()) >= side.size) continue;
    for (const auto& cut : d.cuts[rotor]) {
      if (!cut.contains(p)) continue;
      if (cut.tag <= 2)
        cell.tag = Iron;
      else {
        cell.group = cut.group;
        cell.tag = rotor ? (cell.group % 2 ? South : North) : Coil;
        active[cell.group]++;
        break;
      }
    }
  }
  require(*std::min_element(active.begin(), active.end()) > 0,
          "Mesh missed a slot or magnet. Check alignment or increase mesh level.");
}
void Session::assign(int role, bool similar) {
  auto index = read<int>(preview["index"]);
  auto& part = solids.at(index);
  auto signature = [&](const Solid& s) {
    Vector center = Vector::Zero();
    for (int i = 0; i < 3; i++) center[i] = number(preview["center"].at(i));
    double area = 0, lo = 1e100, hi = 0, a = 1e100, b = -1e100;
    for (size_t j = 0; j < s.points.size(); j++) {
      Vector v = s.points[j] - center;
      double r = v.head<2>().norm();
      lo = std::min(lo, r);
      hi = std::max(hi, r);
      a = std::min(a, v.z());
      b = std::max(b, v.z());
      if (j % 3 == 0)
        area += .5 * (s.points[j + 1] - s.points[j]).cross(s.points[j + 2] - s.points[j]).norm();
    }
    return Eigen::Vector4d(area, lo, hi, b - a);
  };
  auto ref = signature(part);
  auto matches = [&](const Solid& s) {
    return ((signature(s) - ref).array().abs() <= .001 * (1. + ref.array().abs())).all();
  };
  for (size_t i = 0; i < solids.size(); i++)
    if (int(i) == index || (similar && matches(solids[i]))) {
      solids[i].role = role;
      preview["data"]["roles"].asArray().at(i) = role;
    }
  recenter();
}
void Session::recenter() {
  try {
    auto cad = section(solids, preview);
    merge(project, cad["original"]);
    project["cad"] = std::move(cad);
    preview["measurement"] = std::to_string(project["slots"].asInteger()) + " slots, " +
                             std::to_string(project["poles"].asInteger()) + " poles";
  } catch (std::exception& e) {
    preview["measurement"] = e.what();
    project["cad"] = nullptr;
  }
}
void Session::discard_cad() {
  project = prior;
  prior = nullptr;
  if (!previousSolids.empty())
    solids = std::move(previousSolids);
  else if (sourcePreview.isNull())
    solids.clear();
  else
    for (size_t i = 0; i < solids.size(); i++)
      solids[i].role = read<int>(sourcePreview["data"]["roles"].at(i));
  preview = nullptr;
  message.clear();
}
void Session::solve_cad() {
  if (project["cad"].isNull()) {
    message = text(preview["measurement"]);
    return;
  }
  start();
}
void Session::import_cad(const std::string& path) {
  try {
    require(!busy && preview.isNull(), "Finish the current operation before importing.");
    auto items = readSolids(path);
    require(!items.empty() && items.size() <= 4096, "Choose a smaller assembly with active components.");
    Value parts = list(), roles = list();
    Vector lo = Vector::Constant(1e100), hi = -lo;
    for (auto& s : items) {
      parts.push(s.name);
      roles.push(s.role);
      for (auto& p : s.points) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
      }
    }
    Vector c = (lo + hi) * .5;
    bool folder = items.front().role != 0;
    preview =
        object({{"path", path},
                {"name", raisim::pathUtf8(raisim::pathFromUtf8(path).filename())},
                {"measurement", ""},
                {"folder", folder},
                {"source_note", "Confirm the center, current and winding settings before solving."},
                {"source_details", parts},
                {"index", 0},
                {"parts", parts},
                {"page", folder ? 0 : 3},
                {"isolate", false},
                {"wire_error", ""},
                {"roles", list({"Ignore", "Stator iron", "Rotor iron", "Stator slot", "Rotor magnet"})},
                {"center", list({c.x(), c.y(), c.z()})},
                {"data", object({{"roles", roles}})}});
    prior = project;
    previousSolids = std::move(solids);
    solids = std::move(items);
    project = defaults();
    if (folder) {
      project["drive"] = "six";
      project["samples"] = 360;
      project["round_wire"] = true;
      project["diameter"] = 1.4;
    }
    project["mouth"] = 100.;
    project["tip"] = 0.;
    project["fillet"] = 0.;
    recenter();
    message.clear();
  } catch (std::exception& e) {
    message = e.what();
  }
}
}
