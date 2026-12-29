#pragma once
#include "Model.hpp"
#include <filesystem>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#endif
namespace motor {
#ifdef __EMSCRIPTEN__
namespace browser {
inline void chooseFile(int folder) {
  EM_ASM({ globalThis["raisimMotor"]["open"](!!$0); }, folder);
}
inline void screenshot(const char* path) {
  EM_ASM({ globalThis["raisimMotor"]["screenshot"](UTF8ToString($0)); }, path);
}
}
#endif
struct Array {
  explicit Array(size_t columns = 11) : columns(columns) {}
  size_t columns;
  std::vector<float> values;
  size_t shape(int i) const { return i ? columns : values.size() / columns; }
  float operator()(size_t i, size_t j) const { return values[i * columns + j]; }
  const float* data() const { return values.data(); }
};
using Row = std::vector<Value>;
struct Draft {
  Value base, edits = object();
  void edit(Value& project, const char* key, double value);
  void reset(const std::string& name) { edits[name] = object(); }
  Row preview(const std::string& name, int slots, int poles, int span, bool outer, double rpm, int mesh);
};
struct Table {
  Array rows{8};
  Strings reasons;
  int recommended = 0;
};
std::vector<Samples> sectionThumbnails();
std::vector<double> sectionTips();
int drawingRole(const std::string& name);
struct DrawingFile {
  const char* role;
  const char* filename;
  const char* alternate;
};
inline constexpr DrawingFile drawingFiles[] = {
    {"Stator iron", "Stator_Lamination.stl", "Stator_Core.stl"},
    {"Rotor iron", "Rotor_Lamination.stl", "Rotor_Core.stl"},
    {"Slots", "Stator_Stator_Slot_Area.stl", "Winding_Area.stl"},
    {"Magnets", "Rotor_Magnet.stl", "Rotor_Magnets.stl"}};

struct Session {
  Value project, solved, preview, prior, sourcePreview, properties = object();
  Result output;
  int revision = 0;
  bool busy = false, stop = false, heat = true, orthographic = true;
  double elapsed = 0, ruler_mm = 0, ruler_degrees = -1;
  Value progress;
  std::string message, sweep_key;
  Samples sweep;
  Strings names = keys(examples);
  std::vector<Solid> solids;
  std::function<void()> redraw;
  Session(Value p, bool thermal);
  void select(int index);
  void start(const std::string& key = "", const std::vector<double>& values = {});
  void cancel() { stop = true; }
  void poll();
  void publish(size_t vertices, int frame);
  void edited();
  void resize_section(bool slotsChanged = false);
  bool resize_core(const std::string& key, double value);
  Row core_dimensions();
  Value section_base();
  void apply_section(Value p, bool solve);
  Value calculated_terminal();
  Row wire_preview();
  std::string identify(Value& p, const char* key);
  void apply_material(const char* key, const std::string& name);
  std::string winding_label(double angle);
  const Value& plot(const std::string& name, int frame);
  std::string title();
  Row describe(Value& p);
  Strings options(const std::string& key);
  Table pole_display(Value& p);
  Strings pole_help(Value& p, const char* topic, int poles);
  Row sweep_limits(const std::string& key);
  Value browse(std::string dir);
  void file(const std::string& action, const std::string& path, bool replace = false);
  void import_cad(const std::string& path);
  void solve_cad();
  void assign(int role, bool similar);
  void recenter();
  void discard_cad();

 private:
  bool opening = false;
  std::vector<Solid> previousSolids;
  Value pending, cacheKey, gapChart;
  Table table;
  std::string parameter;
  std::vector<double> values;
};
inline const std::string& text(const std::string& s) { return s; }
inline bool flag(bool b) { return b; }
inline double number(double x) { return x; }
std::vector<Solid> readSolids(const std::string& path);
bool hasExtension(const std::string& path, const std::string& extension);
bool isProject(const std::string& path);
Value readProject(const std::string& path);
#ifndef __EMSCRIPTEN__
void saveFile(const std::string& path, bool replace,
              const std::function<bool(const std::filesystem::path&)>& writer);
void writeFile(const std::string& path, const std::string& bytes, bool replace);
#endif
std::string exportData(const std::string& action, Session& s);
}
