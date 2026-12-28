#pragma once

#include <sstream>

#include "Catalog.hpp"

namespace motor {
inline bool tab(const char* label, bool selected, float width) {
  ImGui::PushStyleColor(ImGuiCol_Button, selected ? ImVec4(.22, .23, .28, 1)
                                                  : ImVec4(.13, .14, .17, 1));
  ImGui::PushStyleColor(ImGuiCol_Text, selected ? bright : muted);
  bool hit = ImGui::Button(label, {width, 31});
  ImGui::PopStyleColor(2);
  if (selected) {
    auto a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    ImGui::GetWindowDrawList()->AddRectFilled({a.x, b.y - 2}, b,
                                              ImGui::GetColorU32(pink));
  }
  return hit;
}

inline void metric(const char* label, double value, const char* unit) {
  ImGui::TextDisabled("%s", label);
  ImGui::SameLine(166);
  ImGui::Text("%.5g  %s", value, unit);
}

struct Panel {
  nb::object session;
  nb::dict project, result, fields;
  Strings names;
  std::string name;
  bool changed = false;
  bool refreshWires = false;
  int page = 0, revision = -1;
  std::string parameter;
  double from = 0, to = 0;
  int steps = 5;
  std::string file = "Project";
  char path[1024] = "motor.json";
  bool replace = false;
  std::string snapshot;
  bool busy() const { return !session.attr("process").is_none(); }
  explicit Panel(nb::object s) : session(s) {
    fields = nb::cast<nb::dict>(session.attr("fields"));
    names = nb::cast<Strings>(session.attr("examples"));
  }

  void sync(Scene& scene, Plot& plot) {
    session.attr("poll")();
    project = nb::cast<nb::dict>(session.attr("project"));
    const int next = nb::cast<int>(session.attr("revision"));
    if (revision == next) return;
    revision = next;
    changed = false;
    scene.rotor = scene.stator = true;
    result = nb::cast<nb::dict>(session.attr("result"));
    name = text(session.attr("title")());
    if (result.contains("fieldLimit"))
      scene.fieldScale = float(number(result["fieldLimit"]) /
                               std::max(1.e-12, number(result["peak"])));
    scene.frame = 0;
    scene.layer = result.contains("magnetic3D")
                      ? int(number(result["magnetic3D"]["z"].attr("shape")[0])) / 2
                      : 0;
    scene.dirty = scene.fit = true;
    if (!result.contains("frames"))
      scene.mode = Curves;
    else if (scene.mode == Curves ||
             (scene.mode == Volume && !result.contains("magnetic3D")) ||
             (scene.mode == Thermal && !result.contains("thermal")))
      scene.mode = Assembly;
    plot.names.clear();
    for (auto [key, value] : dictionaryItems(nb::cast<nb::dict>(session.attr("plots"))))
      plot.names.push_back(text(key));
    if (std::find(plot.names.begin(), plot.names.end(), plot.name) ==
        plot.names.end())
      plot.name = plot.names.front();
    plot.last = -1;
  }

  void markEdited() {
    if (previewing() || result.contains("cad")) refreshWires = true;
    if (previewing()) {
      session.attr("message") = "";
      return;
    }
    changed = true;
    session.attr("edited")();
  }

  void edit(const char* keys) {
    std::istringstream list(keys);
    std::string key;
    while (list >> key) {
      auto k = nb::str(key.c_str());
      auto f = nb::cast<nb::tuple>(fields[k]);
      auto unit = text(f[1]);
      ImGui::PushID(key.c_str());
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(text(f[0]).c_str());
      ImGui::SameLine(170);
      ImGui::SetNextItemWidth(96);
      double low = number(f[3]), high = number(f[4]);
      if (nb::isinstance<nb::int_>(f[2])) {
        int v = nb::cast<int>(project[k]);
        bool edited;
        if (key == "span" || key == "poles")
          edited = countDropdown("##input", v, int(low), int(high),
                                 key == "poles" ? 2 : 1);
        else
          edited = ImGui::InputInt("##input", &v, key == "samples" ? 6 : 1, 0);
        if (edited) {
          project[k] = std::clamp(v, int(low), int(high));
          if (key == "strands") project["round_wire"] = true;
          markEdited();
        }
      } else {
        double v = number(project[k]);
        if (ImGui::InputDouble("##input", &v, 0, 0, "%.6g")) {
          project[k] = std::clamp(v, low, high);
          if (key == "diameter" || key == "insulation" || key == "wireWidth" || key == "wireHeight")
            project["round_wire"] = true;
          if (key == "radius" || key == "depth")
            session.attr("resize_section")();
          if (key == "width" || key == "floor" || key == "bow" ||
              key == "tip" || key == "fillet" || key == "mouth" ||
              key == "shoulder") {
            if (!text(project["section"]).empty())
              project["section_source"] = project["section"];
            project["section"] = "";
          }
          markEdited();
        }
      }
      ImGui::SameLine();
      ImGui::TextDisabled("%s", unit.c_str());
      ImGui::PopID();
    }
  }

  void check(const char* label, const char* key) {
    bool v = flag(project[key]);
    if (ImGui::Checkbox(label, &v)) {
      project[key] = v;
      markEdited();
    }
  }

  void duty() {
    auto schedule = nb::cast<nb::list>(project["duty"]);
    ImGui::SeparatorText("Duty cycle");
    ImGui::TextDisabled("Seconds          rpm                 Load (0-1)");
    for (size_t i = 0; i < nb::len(schedule); ++i) {
      ImGui::PushID(int(i));
      auto row = nb::cast<nb::list>(schedule[i]);
      for (int j = 0; j < 3; ++j) {
        ImGui::PushID(j);
        if (j) ImGui::SameLine();
        ImGui::SetNextItemWidth(81);
        double v = number(row[j]);
        if (ImGui::InputDouble("##value", &v, 0, 0, "%.5g")) {
          row[j] = std::clamp(v, j == 0 ? .1 : 0.,
                              j == 2   ? 1.
                              : j == 1 ? 120000.
                                       : 86400.);
          markEdited();
        }
        ImGui::PopID();
      }
      ImGui::SameLine();
      const bool remove = ImGui::Button(" - ");
      ImGui::PopID();
      if (remove) {
        schedule.attr("pop")(i);
        markEdited();
        break;
      }
    }
    if (nb::len(schedule) < 20 && ImGui::Button("+ Add segment")) {
      schedule.append(
          nb::cast(std::vector<double>{60., number(project["rpm"]), 1.}));
      markEdited();
    }
    if (nb::len(schedule))
      ImGui::TextWrapped("The schedule replaces the run time above.");
  }

  Catalog catalog;
  bool similar = true;
  bool previewing() const { return !session.attr("preview").is_none(); }

  bool coreDimensions(bool imported) {
    auto info = session.attr("core_dimensions")();
    auto original = nb::cast<nb::dict>(info[0]);
    if (imported && (!original.contains("rotorStack") || !original.contains("stack"))) {
      ImGui::TextWrapped("Assign both iron cores to edit their dimensions.");
      return false;
    }
    ImGui::SeparatorText("Dimensions   /   mm");
    const float width = (ImGui::GetContentRegionAvail().x - 10) * .5f;
    bool edited = false;
    auto entry = [&](const char* key, const char* label, const char* help,
                     float speed, bool second) {
      if (second) ImGui::SameLine(0, 10);
      ImGui::BeginGroup();
      ImGui::AlignTextToFramePadding();
      ImGui::TextDisabled("%s", label);
      ImGui::SetNextItemWidth(width);
      auto field = fields[key];
      double low = number(field[3]), high = number(field[4]);
      double value = number(project[key]);
      if (std::string(key) == "rotorStack") {
        low = 2.;
        if (value == 0) value = number(project["stack"]);
      }
      ImGui::PushID(key);
      if (ImGui::DragScalar("##size", ImGuiDataType_Double, &value, speed,
                            &low, &high, "%.3f", ImGuiSliderFlags_AlwaysClamp))
        edited |= flag(session.attr("resize_core")(key, value));
      if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
        if (ImGui::BeginTooltip()) {
          ImGui::PushTextWrapPos(330);
          ImGui::TextColored(recommendedColor, "%s", label);
          ImGui::TextWrapped("%s", help);
          if (original.contains(key))
            ImGui::Text("From file   %.4g mm", number(original[key]));
          ImGui::TextDisabled("Drag or Ctrl+click to type millimetres.");
          ImGui::PopTextWrapPos();
          ImGui::EndTooltip();
        }
      }
      ImGui::PopID();
      ImGui::EndGroup();
    };
    entry("stack", "Stator stack", "Axial length of stator iron and the "
          "straight winding sides.", .1f, false);
    entry("rotorStack", "Rotor stack", "Axial length of rotor iron and "
          "magnets. Inertia includes the overhang.", .1f, true);
    if (!imported || original.contains("yoke")) {
      entry("yoke", "Stator yoke", "Radial iron behind the slots. The slot "
            "and air gap stay fixed.", .025f, false);
      entry("back", "Rotor back iron", "Radial iron behind the poles. The "
            "pole faces and air gap stay fixed.", .025f, true);
      entry("radius", "Stator gap radius", "Stator radius at the air gap. "
            "Adjusts both sides while keeping the gap.", .1f, false);
      entry("gap", "Nominal air gap", "Radial distance to the rotor. The "
            "minimum clearance also depends on the surface facets.", .005f, true);
      entry("depth", "Slot depth", "Radial depth from the stator face to "
            "the slot floor. Check wire fit after reducing this.", .05f, false);
      entry("height", imported ? "Magnet thickness" : "Rotor pole layer",
            "Radial pole depth. The back iron moves with the pole base.", .025f, true);
    } else {
      ImGui::TextWrapped("Radial edits need concentric iron, winding blocks "
                         "and surface magnets with distinct radial layers.");
    }
    if (imported) {
      if (ImGui::Button("Reset to file"))
        edited |= flag(session.attr("resize_core")("", 0.));
    } else {
      bool linked = number(project["rotorStack"]) == 0.;
      if (ImGui::Checkbox("Match stacks", &linked))
        edited |= flag(session.attr("resize_core")(
            "rotorStack", linked ? 0. : number(project["stack"])));
    }
    ImGui::SameLine();
    ImGui::TextColored(recommendedColor, "Overlap %.4g mm", number(info[1]));
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("The 2D field solve uses the common axial length.\n"
                        "End fringing is excluded.");
    ImGui::TextDisabled("Drag dimensions or Ctrl+click to type.");
    if (edited && !previewing()) {
      changed = true;
      if (imported) refreshWires = true;
    }
    return edited;
  }

  void assignments(Scene& scene) {
    nb::object cad = session.attr("preview");
    auto parts = nb::cast<Strings>(cad.attr("parts"));
    auto roles = nb::cast<Strings>(cad.attr("roles"));
    auto values = nb::cast<std::vector<int>>(cad.attr("data")["roles"]);
    int selected = nb::cast<int>(cad.attr("index"));
    ImGui::TextColored(pink, "\uf500   %s", text(cad.attr("name")).c_str());
    auto measurement = [&]() {
      ImGui::PushTextWrapPos(0.f);
      ImGui::TextColored(recommendedColor, "%s", text(cad.attr("measurement")).c_str());
      ImGui::PopTextWrapPos();
    };
    const bool folder = flag(cad.attr("folder"));
    project = nb::cast<nb::dict>(cad.attr("inputs"));
    if (folder) {
      measurement();
      ImGui::Text("%d slots    /    %d poles",
                  int(std::count(values.begin(), values.end(), 3)),
                  int(std::count(values.begin(), values.end(), 4)));
      ImGui::TextWrapped("%s", text(cad.attr("source_note")).c_str());
    }
    if (ImGui::Button("Discard import")) {
      session.attr("discard_cad")();
      return;
    }
    int view = nb::cast<int>(cad.attr("page"));
    const char* tabs[] = {"Setup", "Wire size", "Materials", "Solids"};
    const int count = folder ? 4 : 2;
    const float width = (ImGui::GetContentRegionAvail().x - 4 * (count - 1)) / count;
    for (int i = 0; i < count; ++i) {
      const int page = !folder && i == 0 ? 3 : i;
      if (i) ImGui::SameLine(0, 4);
      if (tab(tabs[page], view == page, width)) {
        cad.attr("page") = view = page;
        scene.dirty = true;
        scene.fit |= flag(cad.attr("isolate"));
      }
    }
    if (view == 1) {
      wireSettings();
      return;
    }
    if (folder) {
      if (view == 0) {
        if (coreDimensions(true)) scene.dirty = scene.fit = true;
        if (ImGui::CollapsingHeader("Detected files and dimensions")) {
          for (const auto& line : nb::cast<Strings>(cad.attr("source_details")))
            ImGui::TextWrapped("%s", line.c_str());
        }
        ImGui::SeparatorText("Three-phase star");
        edit("turns span end");
        commutation();
        edit("current rpm bus advance temp magTemp drag");
        ImGui::SeparatorText("Resolution");
        edit("mesh samples");
        magnetics();
        ImGui::TextWrapped("Choose cross-section, placement and terminal R in Wire size. "
                           "Solids lists the active parts at the axial section.");
        return;
      }
      if (view == 2) {
        substance("magnet", "Permanent magnets");
        substance("copper", "Wire material");
        ironSettings();
        return;
      }
    }
    ImGui::TextWrapped(
        "Radial PM assembly   /   Z axis. Assign iron on both sides, one "
        "winding block per slot and one magnet per pole. Ignore inactive "
        "solids.");
    ImGui::BeginChild("solids", {0, ImGui::GetContentRegionAvail().y * .36f},
                      true);
    for (int i = 0; i < int(parts.size()); ++i) {
      if (ImGui::Selectable(parts[i].c_str(), selected == i)) {
        cad.attr("index") = selected = i;
        scene.dirty = true;
        scene.fit |= flag(cad.attr("isolate"));
      }
      ImGui::SameLine(205);
      ImGui::TextDisabled("%s", roles[values[i]].c_str());
    }
    ImGui::EndChild();
    auto role = roles[values[selected]];
    bool isolated = flag(cad.attr("isolate"));
    if (ImGui::Checkbox("Isolate", &isolated)) {
      cad.attr("isolate") = isolated;
      scene.dirty = scene.fit = true;
    }
    ImGui::SameLine();
    ImGui::Checkbox("Assign similar solids", &similar);
    if (combo("##role", roles, role, -1)) {
      cad.attr("assign")(
          int(std::find(roles.begin(), roles.end(), role) - roles.begin()),
          similar);
      scene.dirty = true;
    }
    const int slots = int(std::count(values.begin(), values.end(), 3));
    const int poles = int(std::count(values.begin(), values.end(), 4));
    ImGui::Text("%d slot%s    %d pole%s", slots, slots == 1 ? "" : "s", poles,
                poles == 1 ? "" : "s");
    ImGui::SeparatorText("Axis and section (mm)");
    auto center = nb::cast<nb::list>(cad.attr("center"));
    for (int i = 0; i < 3; ++i) {
      if (i) ImGui::SameLine();
      ImGui::SetNextItemWidth(79);
      double v = number(center[i]);
      if (ImGui::InputDouble(i == 0   ? "X"
                             : i == 1 ? "Y"
                                      : "Z",
                             &v, 0, 0, "%.6g")) {
        center[i] = std::clamp(v, -1.e7, 1.e7);
        cad.attr("recenter")();
        scene.dirty = scene.fit = true;
      }
    }
    if (!folder) {
      measurement();
      if (coreDimensions(true)) scene.dirty = scene.fit = true;
      edit("span");
      commutation();
    }
  }

  void substance(const char* group, const char* title) {
    ImGui::PushID(group);
    ImGui::SeparatorText(title);
    const auto current = text(session.attr("identify")(project, group));
    std::string value = current;
    if (combo("##grade", nb::cast<Strings>(session.attr("materials")[group]),
              value, -1) &&
        value != current) {
      session.attr("apply_material")(group, value);
      markEdited();
    }
    if (ImGui::TreeNode("Edit properties")) {
      ImGui::Unindent();
      edit(text(session.attr("properties")[group]).c_str());
      ImGui::Indent();
      ImGui::TreePop();
    }
    ImGui::PopID();
  }

  void ironSettings() {
    substance("iron", "Stator and rotor iron");
    ImGui::SeparatorText("Stator iron loss");
    check("Laminated steel", "laminated");
    if (flag(project["laminated"])) {
      edit("lamination");
      ImGui::TextWrapped("Enter one steel sheet's thickness. Stack length stays fixed.");
    }
    if (ImGui::TreeNode("Iron loss data")) {
      ImGui::Unindent();
      edit("loss");
      if (flag(project["laminated"])) edit("lossGauge");
      edit("eddyShare");
      ImGui::TextWrapped("Use the steel datasheet loss at 1 T and 50 Hz. "
                         "Eddy share is the percentage of that loss due to eddy currents.");
      if (flag(project["laminated"]))
        ImGui::TextWrapped("Reference sheet is the thickness tested for that rating. "
                           "Only the eddy component scales with thickness squared.");
      ImGui::Indent();
      ImGui::TreePop();
    }
  }

  void commutation() {
    bool six = text(project["drive"]) == "six";
    if (ImGui::Checkbox("Six-step commutation", &six)) {
      project["drive"] = six ? "six" : "sine";
      markEdited();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("%s", six ? "BLDC" : "Sinusoidal");
  }

  void terminalResistance() {
    ImGui::SeparatorText("Terminal resistance override");
    edit("terminalR");
    const bool measured = number(project["terminalR"]) > 0;
    if (measured) edit("terminalTemp");
    auto calculated = session.attr("calculated_terminal")();
    if (!calculated.is_none()) {
      ImGui::TextColored(recommendedColor, "Calculated at %.4g °C    %.5g mΩ",
                         measured ? number(project["terminalTemp"]) : 20., number(calculated));
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Line-to-line resistance from the winding length, conducting area\n"
                          "and wire material. The measured override does not change this estimate.");
    } else {
      ImGui::TextWrapped("Calculated R needs valid winding geometry. Check the slot assignments or open Live preview.");
    }
    if (measured) {
      const double phase = .5 * number(project["terminalR"]) /
          (1 + .01 * number(project["alpha"]) * (number(project["terminalTemp"]) - 20));
      ImGui::TextColored(recommendedColor, "Phase R at 20 °C    %.5g mΩ", phase);
      if (ImGui::SmallButton("Use calculated resistance")) {
        project["terminalR"] = 0.;
        markEdited();
      }
    } else {
      ImGui::TextWrapped("0 uses the winding calculation. Enter a measured line-to-line value to override it.");
    }
  }

  void wireSettings() {
    ImGui::SeparatorText("Wire size");
    auto shapes = nb::cast<Strings>(session.attr("wire_shapes"));
    shapes.push_back("Slot fill");
    const auto current = flag(project["round_wire"]) ? text(project["wireShape"]) : "Slot fill";
    std::string choice = current;
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Cross-section");
    ImGui::SameLine(170);
    if (combo("##shape", shapes, choice, -1) && choice != current) {
      project["round_wire"] = choice != "Slot fill";
      if (choice != "Slot fill") project["wireShape"] = choice;
      markEdited();
    }
    const auto shape = text(project["wireShape"]);
    const bool round = shape == "Round";
    edit(round ? "diameter" : shape == "Square" ? "wireWidth" : "wireWidth wireHeight");
    edit("insulation strands");
    const auto kind = text(project["kind"]);
    if (kind != "switched") terminalResistance();
    const bool placed = flag(project["round_wire"]);
    if (placed) {
      const double coating = 2 * number(project["insulation"]);
      if (round) {
        ImGui::TextColored(recommendedColor, "Insulated diameter    %.4g mm",
                           number(project["diameter"]) + coating);
        ImGui::TextDisabled("Wire diameter is for one bare strand.");
      } else {
        const double width = number(project["wireWidth"]);
        const double height = shape == "Square" ? width : number(project["wireHeight"]);
        ImGui::TextColored(recommendedColor, "Insulated size    %.4g x %.4g mm", width + coating, height + coating);
        ImGui::TextDisabled("Width tangential, height radial. Bare sizes.");
      }
      wirePreview();
    } else {
      ImGui::TextWrapped("Slot fill is active. Select a shape or edit a size to place individual wires.");
      edit("fill");
    }
    ImGui::SeparatorText(kind == "switched" ? "Independent phases" : "Three-phase star");
    edit(kind == "switched" ? "turns end" : "turns span end");
    substance("copper", "Wire material");
    if (!placed) return;
    ImGui::SeparatorText("Slot placement");
    edit("liner");
    for (const char* key : {"packing", "layers"}) {
      if (!round && std::string(key) == "packing") continue;
      auto choice = text(project[key]);
      if (combo(key, nb::cast<Strings>(session.attr(key)), choice, 181) &&
          choice != text(project[key])) {
        project[key] = choice;
        markEdited();
      }
    }
    edit("wireX wireY");
  }

  void wirePreview() {
    auto layout = session.attr("wire_preview")();
    auto edges = nb::cast<Samples>(layout[0]);
    auto points = nb::cast<Samples>(layout[1]);
    ImGui::PushStyleColor(ImGuiCol_Text, points.empty() ? warningColor : recommendedColor);
    ImGui::TextWrapped("%s", text(layout[2]).c_str());
    ImGui::PopStyleColor();
    if (points.empty()) return;
    ImGui::TextColored({1, .65f, .29f, 1}, "Outgoing");
    ImGui::SameLine();
    ImGui::TextColored(recommendedColor, "Return");
    ImGui::SameLine();
    ImGui::TextDisabled("Outward at top");
    const auto pos = ImGui::GetCursorScreenPos();
    const float width = ImGui::GetContentRegionAvail().x;
    const float height = std::clamp(ImGui::GetContentRegionAvail().y - 200, 130.f, 186.f);
    auto* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(pos, {pos.x + width, pos.y + height}, pocketColor, 5);
    float scale = 1.e6f;
    for (const auto& e : edges)
      for (int j = 0; j < 4; ++j)
        scale = std::min(scale, ((j % 2 ? height : width) - 14) /
                                    std::max(.0001f, 2 * std::abs(float(e[j]))));
    auto map = [&](double x, double y) {
      return ImVec2(pos.x + width / 2 + scale * x, pos.y + height / 2 - scale * y);
    };
    for (const auto& e : edges)
      draw->AddLine(map(e[0], e[1]), map(e[2], e[3]), steelColor, 2);
    const auto shape = text(project["wireShape"]);
    const float rx = scale * number(project[shape == "Round" ? "diameter" : "wireWidth"]) / 2;
    const float ry = shape == "Rectangular" ? scale * number(project["wireHeight"]) / 2 : rx;
    const float jacket = scale * number(project["insulation"]);
    for (size_t i = 0; i < points.size(); ++i) {
      auto center = map(points[i][0], points[i][1]);
      auto strand = [&](float pad, ImU32 color) {
        if (shape == "Round")
          draw->AddCircleFilled(center, rx + pad, color);
        else
          draw->AddRectFilled({center.x - rx - pad, center.y - ry - pad},
                              {center.x + rx + pad, center.y + ry + pad}, color);
      };
      strand(jacket, IM_COL32(105, 114, 127, 255));
      strand(0, i < points.size() / 2 ? wireColor : ImGui::GetColorU32(recommendedColor));
    }
    ImGui::Dummy({width, height});
    ImGui::TextDisabled("One slot shown. Solve checks every slot.");
  }

  void magnetics() {
    check("Nonlinear steel", "nonlinear");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Recompute flux and torque with the steel knee model at every angle.\n"
                        "Linear solves report over-knee areas without modifying the field.");
    check("3D magnetic field", "magnetic3D");
    if (flag(project["magnetic3D"])) {
      edit("angle3D grid3D");
      ImGui::TextWrapped(
          "One loaded position at the nearest cycle sample. The 3D solve "
          "uses a constant section and idealized end turns. Torque and "
          "losses come from the 2D cycle.");
      if (flag(project["nonlinear"]))
        ImGui::TextWrapped("3D uses local permeability from the nonlinear 2D field.");
    }
  }

  void inputs() {
    const bool imported = !project["cad"].is_none();
    auto kind = text(project["kind"]);
    if (kind == "dc" || kind == "induction") {
      ImGui::SeparatorText("Equivalent circuit");
      if (kind == "dc") {
        edit(
            "resistance kt brush temp armatureL rotorJ bus current rpm drag "
            "gear");
        ImGui::SeparatorText("Averaged start");
        edit("load inertia duration pwm");
      } else
        edit("poles resistance rr ls lr lm rc temp line frequency rpm drag");
      return;
    }
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {4, 5});
    if (ImGui::BeginTabBar("design")) {
      if (ImGui::BeginTabItem("Shape")) {
        ImGui::SeparatorText("Machine");
        if (imported) {
          ImGui::TextWrapped("%s", name.c_str());
          if (result.contains("cad")) {
            ImGui::Text("%s   /   Solved gap %.4g mm",
                        flag(result["outer"]) ? "Outrunner" : "Inrunner",
                        number(result["clearance"]));
            ImGui::Text("%.0f slots   /   %.0f poles", number(project["slots"]),
                        number(project["poles"]));
          }
          coreDimensions(true);
          if (ImGui::Button("\uf6b5  Live preview and solids", {-1, 29}))
            session.attr("import_cad")(project["cad"]["path"]);
        } else {
          bool outer = flag(project["outer"]);
          if (layout(outer)) {
            project["outer"] = outer;
            project["template"] = "";
            session.attr("resize_section")();
            markEdited();
          }
          int slots = nb::cast<int>(project["slots"]);
          int span = nb::cast<int>(project["span"]);
          int level = nb::cast<int>(project["mesh"]);
          int poles = nb::cast<int>(project["poles"]);
          bool reset = windingControls(slots, span, level, kind == "switched");
          if (reset) {
            const bool resize = slots != nb::cast<int>(project["slots"]);
            project["slots"] = slots;
            project["span"] = span;
            project["mesh"] = level;
            markEdited();
            if (resize) session.attr("resize_section")(true);
          }
          if (poleTable(session, project, poles, false, reset)) {
            project["poles"] = poles;
            markEdited();
          }
          auto description = session.attr("describe")(project);
          bool first = true;
          for (auto entry : nb::cast<nb::list>(description[0])) {
            auto term = nb::cast<nb::tuple>(entry);
            if (!first) ImGui::SameLine(0, 12);
            ImGui::TextDisabled("%s", text(term[1]).c_str());
            windingHelp(session, project, text(term[0]).c_str());
            first = false;
          }
          ImGui::PushTextWrapPos();
          ImGui::TextColored(muted, "%s", text(description[1]).c_str());
          ImGui::PopTextWrapPos();
          coreDimensions(false);
          ImGui::SeparatorText("Stator");
          if (!text(project["section"]).empty())
            ImGui::TextColored(pink, "%s", text(project["section"]).c_str());
          else if (!text(project["section_source"]).empty())
            ImGui::TextColored(pink, "%s · Custom",
                               text(project["section_source"]).c_str());
          edit("width");
          if (ImGui::CollapsingHeader("Tooth shoe and root")) {
            edit("mouth tip shoulder floor bow fillet");
            ImGui::TextWrapped(
                "Floor 0 follows body width. Positive bow widens the middle of "
                "the pocket.");
          }
          ImGui::SeparatorText("Rotor");
          edit("arc root");
          if (kind == "buried") edit("bridge");
        }
        ImGui::SeparatorText("Resolution");
        edit(imported ? "mesh samples" : "samples");
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Wire size")) {
        wireSettings();
        if (kind == "surface" || kind == "buried") edit("magTemp");
        if (kind == "wound") edit("field fieldLoss");
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Materials")) {
        if (kind == "surface" || kind == "buried")
          substance("magnet", "Permanent magnets");
        substance("copper", "Wire material");
        ironSettings();
        check("Nonlinear steel", "nonlinear");
        ImGui::TextWrapped(
            "Starting estimates. Enter measured properties to match your "
            "material.");
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Drive")) {
        if (kind != "switched" && kind != "reluctance") commutation();
        edit("current advance rpm bus temp drag gear");
        if (kind == "surface" || kind == "buried") {
          ImGui::SeparatorText("Averaged start");
          edit("load inertia duration pwm");
          ImGui::TextWrapped(
              "Startup and actuator XML require zero advance and positive "
              "torque.");
        }
        ImGui::EndTabItem();
      }
      if (!imported && ImGui::BeginTabItem("Heat")) {
        bool heat = flag(session.attr("heat"));
        if (ImGui::Checkbox("3D thermal solve", &heat)) {
          session.attr("heat") = heat;
          markEdited();
        }
        edit("ambient cooling ends limit seconds");
        duty();
        ImGui::EndTabItem();
      }
      if (ImGui::BeginTabItem("Field")) {
        ImGui::SeparatorText("Magnetic study");
        magnetics();
        ImGui::SeparatorText("Steel model");
        edit("mu knee");
        ImGui::TextWrapped(
            "Inspect the iron area above the knee in Results or the Steel "
            "above knee chart. Use Flux density and enable Above knee to see where.");
        ImGui::EndTabItem();
      }
      ImGui::EndTabBar();
    }
    ImGui::PopStyleVar();
  }

  void windingMetric(const char* label, double value, const char* unit,
                     const char* topic) {
    ImGui::BeginGroup();
    metric(label, value, unit);
    ImGui::EndGroup();
    windingHelp(session, session.attr("solved"), topic);
  }

  void summary() {
    if (result.contains("saturation") &&
        ImGui::CollapsingHeader("Steel saturation · 2D", ImGuiTreeNodeFlags_DefaultOpen)) {
      auto s = result["saturation"];
      metric(flag(s["nonlinear"]) ? "Nonlinear knee" : "Linear check", number(s["knee"]), "T");
      for (auto key : {"stator", "rotor"}) {
        auto side = s[key];
        ImGui::Text("%s    %.3f T    %.2f %% above knee", key, number(side["peak"]),
                    number(side["maxPct"]));
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Peak flux density and largest fraction of steel area above the knee.\n"
                            "Cycle average %.3f %%   /   Maximum at %.2f electrical degrees.",
                            number(side["meanPct"]), number(side["degrees"]));
      }
      if (!flag(s["nonlinear"]))
        ImGui::TextDisabled("Enable nonlinear steel in Edit > Field.");
    }
    if (result.contains("ironLoss") &&
        ImGui::CollapsingHeader("Iron loss · stator", ImGuiTreeNodeFlags_DefaultOpen)) {
      auto iron = result["ironLoss"];
      metric("Total iron loss", number(iron["total"]), "W");
      metric("Hysteresis", number(iron["hysteresis"]), "W");
      metric("Eddy currents", number(iron["eddy"]), "W");
      metric("Specific loss", number(iron["specific"]), "W/kg");
      metric("Active steel mass", number(iron["activeMass"]), "kg");
      metric("Electrical frequency", number(iron["frequency"]), "Hz");
      if (flag(iron["laminated"])) {
        metric("Sheet thickness", number(iron["thickness"]), "mm");
        ImGui::TextDisabled("Chart > Iron loss vs sheet");
      }
      ImGui::TextWrapped("Estimated from the 2D cycle. Excludes rotor iron loss.");
    }
    if (result.contains("magnetic3D") &&
        ImGui::CollapsingHeader("3D magnetic field", ImGuiTreeNodeFlags_DefaultOpen)) {
      auto v = result["magnetic3D"];
      ImGui::Text("%s steel   /   %.0f cells", text(v["steelModel"]).c_str(), number(v["cells"]));
      metric("Electrical angle", number(v["degrees"]), "deg");
      metric("Peak steel field", number(v["peak"]), "T");
      metric("Peak axial field", number(v["axialPeak"]), "T");
      metric("Steel above knee", number(v["aboveKneePct"]), "% vol");
      ImGui::Text("Flux residual   %.2e", number(v["residual"]));
      ImGui::TextDisabled("Torque and loss use the 2D cycle.");
    }
    if (result.contains("constants") &&
        ImGui::CollapsingHeader("Motor constants",
                                ImGuiTreeNodeFlags_DefaultOpen)) {
      for (auto entry : nb::cast<nb::list>(session.attr("constants"))) {
        auto row = nb::cast<nb::tuple>(entry);
        if (text(row[0]) == "Electrical frequency")
          windingMetric("Electrical frequency", number(row[1]), "Hz", "Hz");
        else {
          const auto label = text(row[0]);
          ImGui::BeginGroup();
          metric(label.c_str(), number(row[1]), text(row[2]).c_str());
          ImGui::EndGroup();
          if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
            if (label == "Kt · torque / Iq")
              ImGui::SetTooltip("Mean electromagnetic torque divided by mean Iq.\n"
                                "Includes the selected current advance and commutation.");
            if (label == "Kt · Iq only")
              ImGui::SetTooltip("Sinusoidal FEM study with Id = 0 and Iq = commanded peak A.\n"
                                "Excludes cogging. At zero current, uses open-circuit flux.");
            if (label == "Mean Id" || label == "Mean Iq")
              ImGui::SetTooltip("Rotor-frame current averaged over one electrical cycle.\n"
                                "The 2/3 Park transform preserves sinusoidal peak current.\n"
                                "See Rotor currents in the chart for the waveforms.");
          }
        }
      }
      auto constants = nb::cast<nb::dict>(result["constants"]);
      if (constants.contains("ktQOnly") && !constants.contains("ktQ"))
        ImGui::TextWrapped("Torque / Iq unavailable at zero mean Iq.");
      if (result.contains("frames"))
        ImGui::TextWrapped(
            "Kt and Km use the selected drive and load. Line values are "
            "line-to-line, open circuit.");
    }
    ImGui::SeparatorText("Operating point");
    metric("Mean torque", number(result["torque"]), "N·m");
    metric("Shaft power", number(result["shaft"]), "W");
    metric("Input power", number(result["input"]), "W");
    metric("Efficiency", number(result["efficiency"]), "%");
    metric("Voltage", number(result["volts"]), "V");
    metric("Current", number(result["amps"]), "A");
    if (result.contains("frames") && nb::cast<nb::dict>(result["constants"]).contains("terminalR")) {
      metric("Terminal R", number(result["constants"]["terminalR"]) * 1000, "mΩ");
      metric("Phase R", number(result["resistance"]) * 1000, "mΩ");
    } else {
      metric("Resistance", number(result["resistance"]) * 1000, "mΩ");
    }
    if (result.contains("frames")) {
      metric("Peak steel field", number(result["peak"]), "T");
      metric("Ripple p-p", number(result["ripple"]), "N·m");
      metric("Cogging p-p", number(result["cogging"]), "N·m");
      metric("EMF RMS", number(result["emfRms"]), "V");
      if (!result["kw"].is_none())
        windingMetric("Winding factor", number(result["kw"]), "",
                      "Winding factor");
      metric("Stator stack", number(result["statorStack"]), "mm");
      metric("Rotor stack", number(result["rotorStack"]), "mm");
      metric("Axial overlap", number(result["overlap"]), "mm");
      metric("Wire area", number(result["wire"]), "mm²");
      metric("Conductor fill", number(result["fill"]), "%");
      metric("Phase length", number(result["length"]), "m");
      if (result.contains("thermal"))
        metric("Peak temperature", number(result["thermal"]["peak"]), "°C");
    } else if (result.contains("slip")) {
      metric("Slip", number(result["slip"]) * 100, "%");
      metric("Power factor", number(result["pf"]), "");
    } else
      metric("No-load speed", number(result["noLoad"]), "rpm");
    if (result.contains("startup")) {
      metric("Rotor inertia", number(result["startup"]["rotorInertia"]) * 1e4,
             "kg·cm²");
      metric("Equivalent L", number(result["startup"]["inductance"]) * 1e3,
             "mH");
    }
    if (ImGui::CollapsingHeader("Losses", ImGuiTreeNodeFlags_DefaultOpen)) {
      for (auto [key, v] : dictionaryItems(nb::cast<nb::dict>(result["losses"])))
        metric(text(key) == "steel" && result.contains("ironLoss") ? "Stator iron" : text(key).c_str(),
               number(v), "W");
    }
    if (result.contains("labels") &&
        ImGui::CollapsingHeader("Slot assignment")) {
      auto layers = nb::cast<std::vector<Strings>>(result["labels"]);
      for (size_t i = 0; i < layers[0].size(); ++i)
        ImGui::Text("Slot %2d          %s          %s", int(i + 1),
                    layers[0][i].c_str(), layers[1][i].c_str());
    }
    for (auto& warning : nb::cast<Strings>(result["warnings"]))
      ImGui::TextWrapped("%s", warning.c_str());
    if (result.contains("frames"))
      ImGui::TextWrapped(
          "Check mesh and angular convergence before using cogging or ripple.");
  }

  void sweep() {
    const auto kind = text(project["kind"]);
    Strings keys =
        kind == "dc" ? Strings{"rpm", "bus", "current", "resistance", "temp"}
        : kind == "induction"
            ? Strings{"rpm", "line", "frequency", "rr", "resistance"}
            : Strings{"current", "rpm",   "advance", "gap",  "height",
                      "arc",     "turns", "stack",   "fill", "depth"};
    if (!project["cad"].is_none()) {
      keys = {"rpm", "current", "advance", "turns", "fill", "stack", "rotorStack"};
      if (nb::cast<nb::dict>(project["cad"]).contains("radial"))
        keys.insert(keys.end(), {"radius", "gap", "depth", "height", "yoke", "back"});
    } else if (kind != "dc" && kind != "induction") {
      keys.insert(keys.end(), {"yoke", "back"});
      if (number(project["rotorStack"])) keys.push_back("rotorStack");
    }
    if (kind != "dc" && kind != "induction" && flag(project["laminated"]))
      keys.push_back("lamination");
    if (flag(project["round_wire"]) && std::find(keys.begin(), keys.end(), "fill") != keys.end()) {
      const auto shape = text(project["wireShape"]);
      std::replace(keys.begin(), keys.end(), std::string("fill"),
                   std::string(shape == "Round" ? "diameter" : "wireWidth"));
      if (shape == "Rectangular") keys.push_back("wireHeight");
    }
    bool reset = std::find(keys.begin(), keys.end(), parameter) == keys.end();
    if (reset) parameter = keys.front();
    if (combo("##parameter", keys, parameter, -1) || reset) {
      auto limits = session.attr("sweep_limits")(parameter);
      from = number(limits[0]);
      to = number(limits[1]);
    }
    auto f = fields[parameter.c_str()];
    ImGui::TextDisabled("%s  %s", text(f[0]).c_str(), text(f[1]).c_str());
    ImGui::InputDouble("From", &from, 0, 0, "%.5g");
    ImGui::InputDouble("To", &to, 0, 0, "%.5g");
    ImGui::SliderInt("Points", &steps, 2, 12, "%d",
                     ImGuiSliderFlags_AlwaysClamp);
    if (ImGui::Button("Run parameter sweep", {-1, 32})) {
      std::vector<double> values;
      for (int j = 0; j < steps; j++) {
        double v = from + (to - from) * j / (steps - 1);
        if (parameter == "turns") v = std::round(v);
        if (values.empty() || values.back() != v) values.push_back(v);
      }
      session.attr("start")(nb::make_tuple(parameter, values));
    }
    auto rows = nb::cast<Samples>(session.attr("sweep"));
    if (rows.empty()) return;
    std::string key = text(session.attr("sweep_key"));
    ImGui::SeparatorText(key.c_str());
    if (ImGui::BeginTable("sweep", 5, ImGuiTableFlags_RowBg)) {
      const Strings labels = key == "lamination" ? Strings{"mm", "Iron W", "Eddy W", "Hyst W", "%"}
                                                 : Strings{"Value", "N·m", "W", "%", "V"};
      for (const auto& label : labels) ImGui::TableSetupColumn(label.c_str());
      ImGui::TableHeadersRow();
      for (auto& row : rows) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        char label[40];
        std::snprintf(label, sizeof(label), "%.5g", row[0]);
        if (ImGui::Selectable(label, false,
                              ImGuiSelectableFlags_SpanAllColumns)) {
          project[key.c_str()] = row[0];
          changed = true;
          session.attr("start")();
        }
        for (int j = 1; j < 5; ++j) {
          ImGui::TableNextColumn();
          ImGui::Text("%.3g", row[j]);
        }
      }
      ImGui::EndTable();
    }
    ImGui::TextWrapped(
        "Select a row to apply and solve it. Export sweep CSV from File.");
  }

  void files() {
    const Strings operations{"Project",  "Open",  "Solution",  "Tables",
                             "Actuator", "Sweep", "Screenshot"};
    if (combo("##operation", operations, file, -1)) {
      const char* ext = file == "Screenshot"                  ? "png"
                        : file == "Actuator"                  ? "xml"
                        : file == "Tables" || file == "Sweep" ? "csv"
                                                              : "json";
      std::snprintf(
          path, sizeof(path), "%s.%s",
          file == "Open" || file == "Project" ? "motor" : file.c_str(), ext);
      replace = false;
    }
#ifdef __EMSCRIPTEN__
    if (file == "Open") {
      if (ImGui::Button("Choose project or assembly", {-1, 32})) browser::chooseFile(0);
      if (ImGui::Button("Choose drawing folder", {-1, 32})) catalog.showFolderGuide = true;
      return;
    }
    ImGui::TextDisabled("Download name");
#else
    if (file == "Open" && ImGui::Button("\uf6b5  Choose motor folder", {-1, 32}))
      catalog.showFolderGuide = true;
    ImGui::TextDisabled("Local file path");
#endif
    ImGui::SetNextItemWidth(-1);
    ImGui::InputText("##path", path, sizeof(path));
#ifndef __EMSCRIPTEN__
    if (file != "Open") ImGui::Checkbox("Replace existing file", &replace);
#endif
    bool available =
        path[0] &&
        !(changed && file != "Project" && file != "Open" && file != "Sweep") &&
        !(file == "Actuator" && result["xml"].is_none()) &&
        !(file == "Sweep" &&
          nb::cast<nb::list>(session.attr("sweep")).size() == 0);
    ImGui::BeginDisabled(!available);
    if (ImGui::Button(file == "Open" ? "Open and solve" : "Save file",
                      {-1, 32})) {
      if (file == "Screenshot") {
#ifdef __EMSCRIPTEN__
        browser::screenshot(path);
#else
        std::error_code error;
        if (!replace &&
            std::filesystem::exists(raisim::pathFromUtf8(path), error))
          session.attr("message") =
              "File exists. Enter another path or allow replacement.";
        else
          snapshot = path;
#endif
      } else {
        session.attr("file")(file, path, replace);
      }
      replace = false;
    }
    ImGui::EndDisabled();
    ImGui::TextWrapped(
        "Open a project, STEP/IGES file or STL drawing folder. Tables "
        "and sweeps use CSV. Actuator XML requires a positive-torque PM motor "
        "at zero advance or a brushed DC design.");
    ImGui::TextDisabled("Uicons by Flaticon · flaticon.com/uicons");
  }
};
}  // namespace motor
