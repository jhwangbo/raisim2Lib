#pragma once

#include <cmath>

#include "Plots.hpp"

namespace motor {
inline bool layout(bool& outer) {
  bool changed = false;
  for (int i = 0; i < 2; ++i) {
    if (i) ImGui::SameLine(0, 5);
    ImGui::PushStyleColor(ImGuiCol_Button, outer == bool(i)
                                               ? ImVec4(.60, .14, .34, 1)
                                               : ImVec4(.18, .19, .23, 1));
    if (ImGui::Button(i ? "\ufdb6  Outrunner" : "\uf309  Inrunner",
                      {144, 26}) &&
        outer != bool(i)) {
      outer = i;
      changed = true;
    }
    ImGui::PopStyleColor();
  }
  return changed;
}

constexpr auto steelColor = IM_COL32(139, 160, 184, 255);
constexpr auto wireColor = IM_COL32(246, 154, 80, 255);
constexpr auto pocketColor = IM_COL32(27, 31, 40, 255);

inline bool drawableSection(const Samples& curve) {
  return std::all_of(curve.begin(), curve.end(),
                     [](const auto& v) { return v[1] > 0 && v[1] < 1; });
}

inline void sectionSketch(const Samples& curve, double tip, ImVec2 pos, float w,
                          float h, float fraction = .79f) {
  if (!drawableSection(curve)) return;
  auto* draw = ImGui::GetWindowDrawList();
  draw->AddRectFilled(pos, {pos.x + w, pos.y + h}, steelColor, 2);
  auto point = [&](int i, float side) {
    return ImVec2(pos.x + w * (.5f + side * float(curve[i][1]) * .5f),
                  pos.y + h * (1 - fraction * float(curve[i][0])));
  };
  auto flags = draw->Flags;
  draw->Flags &= ~ImDrawListFlags_AntiAliasedFill;
  for (int i = 1; i < int(curve.size()); ++i) {
    bool air = curve[i][0] <= tip;
    draw->AddQuadFilled(point(i - 1, -1), point(i, -1), point(i, 1),
                        point(i - 1, 1), air ? pocketColor : wireColor);
  }
  draw->Flags = flags;
  if (w > 100) {
    for (int i = 1; i < int(curve.size()); ++i)
      for (int side : {-1, 1})
        draw->AddLine(point(i - 1, side), point(i, side), pocketColor, 1.4f);
    const int last = int(curve.size()) - 1;
    draw->AddLine(point(last, -1), point(last, 1), pocketColor, 1.4f);
  }
}

inline void sketch(nb::object p, const Samples& curve) {
  const int slots = nb::cast<int>(p["slots"]),
            poles = nb::cast<int>(p["poles"]);
  auto* draw = ImGui::GetWindowDrawList();
  auto center = ImGui::GetCursorScreenPos();
  center.x += 102;
  center.y += 102;
  const float sign = flag(p["outer"]) ? -1 : 1;
  const float r = number(p["radius"]), depth = number(p["depth"]);
  const float s = r + sign * (depth + number(p["yoke"]));
  const float gap = r - sign * number(p["gap"]);
  const auto kind = text(p["kind"]);
  const float bridge = kind == "buried" ? number(p["bridge"]) : 0;
  const float layer = gap - sign * bridge;
  const float root = layer - sign * number(p["height"]);
  const float back = root - sign * number(p["back"]);
  if (!drawableSection(curve)) {
    ImGui::TextColored(ImVec4(1, .72f, .32f, 1), "Check slot width and bow");
    return;
  }
  if (std::min(s, back) <= 0) {
    ImGui::TextDisabled("Check bore radius");
    return;
  }
  const float scale = 97 / std::max(s, back);
  const double tip = number(p["tip"]) / 100.;
  auto point = [&](float a, float radius) {
    return ImVec2(center.x + radius * scale * std::cos(a),
                  center.y + radius * scale * std::sin(a));
  };
  auto sector = [&](float a, float pitch, float span, float taper, float x,
                    float y, ImU32 color) {
    int steps = std::max(2, int(pitch * span * 36));
    for (int j = 0; j < steps; ++j) {
      float u = pitch * span * (float(j) / steps - .5f);
      float v = u + pitch * span / steps;
      draw->AddQuadFilled(point(a + u, x), point(a + v, x),
                          point(a + v * taper, y), point(a + u * taper, y),
                          color);
    }
  };
  const float tau = 6.2831853f;
  auto flags = draw->Flags;
  draw->Flags &= ~ImDrawListFlags_AntiAliasedFill;
  sector(0, tau, 1, 1, r, s, steelColor);
  for (int i = 0; i < slots; ++i) {
    for (size_t j = 1; j < curve.size(); ++j) {
      auto& a = curve[j - 1];
      auto& b = curve[j];
      sector(tau * i / slots, tau / slots, a[1], b[1] / a[1],
             r + sign * depth * a[0], r + sign * depth * b[0],
             b[0] <= tip ? pocketColor : wireColor);
    }
  }
  sector(0, tau, 1, 1, kind == "buried" ? gap : root, back, steelColor);
  if (kind == "wound") sector(0, tau, 1, 1, root, gap, wireColor);
  for (int i = 0; i < poles; ++i) {
    ImU32 color = kind == "surface" || kind == "buried"
                      ? (i % 2 ? IM_COL32(65, 142, 255, 255)
                               : IM_COL32(253, 74, 108, 255))
                      : steelColor;
    sector(tau * i / poles, tau / poles, number(p["arc"]) * .01,
           number(p["root"]) * .01, layer, root, color);
  }
  draw->Flags = flags;
  ImGui::Dummy({204, 204});
}

constexpr ImVec4 recommendedColor{.38f, .85f, .85f, 1};
constexpr ImVec4 warningColor{1, .72f, .32f, 1};

inline bool slotDropdown(int& slots, bool pulse) {
  ImGui::SetNextItemWidth(293);
  ImGui::SetNextWindowSizeConstraints({404, 0}, {404, 370});
  const auto title =
      "1.   Stator slots                 " + std::to_string(slots);
  if (!ImGui::BeginCombo("##statorSlots", title.c_str())) return false;
  ImGui::TextColored(recommendedColor, "%s",
                     pulse ? "Teal counts fit the 6/4 slot ratio"
                           : "Teal counts allow three-phase windings");
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, {5, 5});
  const float width = (ImGui::GetContentRegionAvail().x - 40) / 9;
  bool changed = false;
  for (int n = 3; n <= 72; ++n) {
    if ((n - 3) % 9) ImGui::SameLine();
    bool compatible = n % (pulse ? 6 : 3) == 0;
    ImGui::PushStyleColor(ImGuiCol_Text, n == slots   ? bright
                                         : compatible ? recommendedColor
                                                      : muted);
    if (n == slots)
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(.60f, .14f, .34f, 1));
    bool hit = ImGui::Button(std::to_string(n).c_str(), {width, 29});
    if (n == slots) ImGui::PopStyleColor();
    ImGui::PopStyleColor();
    if (hit) {
      changed = slots != n;
      slots = n;
      ImGui::CloseCurrentPopup();
    }
  }
  ImGui::PopStyleVar();
  ImGui::EndCombo();
  return changed;
}

inline bool countDropdown(const char* id, int& value, int first, int last,
                          int step = 1, const char* prefix = "") {
  bool changed = false;
  if (ImGui::BeginCombo(id, (prefix + std::to_string(value)).c_str(),
                        ImGuiComboFlags_HeightLarge)) {
    for (int n = first; n <= last; n += step) {
      if (ImGui::Selectable(std::to_string(n).c_str(), n == value) &&
          n != value) {
        value = n;
        changed = true;
      }
    }
    ImGui::EndCombo();
  }
  return changed;
}

inline bool windingControls(int& slots, int& span, int& level, bool pulse) {
  bool changed = slotDropdown(slots, pulse);
  ImGui::SetNextItemWidth(144);
  changed |=
      countDropdown("##span", span, 1, pulse ? 1 : 36, 1, "Coil span     ");
  ImGui::SameLine(0, 5);
  ImGui::SetNextItemWidth(144);
  changed |= countDropdown("##mesh", level, 1, 3, 1, "Mesh level   ");
  return changed;
}

inline void windingHelp(nb::object session, nb::object project,
                        const char* topic, int poles = 0,
                        const std::string& reason = {}) {
  if (!ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) return;
  auto help =
      nb::cast<Strings>(session.attr("pole_help")(project, topic, poles));
  const auto mouse = ImGui::GetMousePos();
  const auto size = ImGui::GetIO().DisplaySize;
  constexpr float width = 410;
  if (mouse.x < 360 && size.x >= 800)
    ImGui::SetNextWindowPos(
        {378, std::clamp(mouse.y - 60, 10.f, size.y - 335)});
  else {
    const bool above = mouse.y > size.y / 2;
    ImGui::SetNextWindowPos(
        {std::clamp(mouse.x - width / 2, 10.f, size.x - width - 10),
         mouse.y + (above ? -20 : 24)},
        ImGuiCond_Always, {0, above ? 1.f : 0.f});
  }
  ImGui::SetNextWindowSize({width, 0});
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {16, 14});
  ImGui::PushStyleColor(ImGuiCol_PopupBg, ImVec4(.085f, .10f, .135f, .99f));
  if (ImGui::BeginTooltip()) {
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(recommendedColor, "%s", help[0].c_str());
    ImGui::TextColored(muted, "%d slots   /   %d poles   /   span %d",
                       nb::cast<int>(project["slots"]),
                       poles ? poles : nb::cast<int>(project["poles"]),
                       nb::cast<int>(project["span"]));
    ImGui::Separator();
    ImGui::TextColored(bright, "%s", help[1].c_str());
    ImGui::Spacing();
    ImGui::TextColored(recommendedColor, "%s", help[2].c_str());
    ImGui::Spacing();
    ImGui::TextColored(bright, "%s", help[3].c_str());
    if (!reason.empty()) {
      ImGui::Separator();
      ImGui::TextColored(warningColor, "%s", reason.c_str());
    }
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
  }
  ImGui::PopStyleColor();
  ImGui::PopStyleVar();
}

inline bool poleTable(nb::object session, nb::object project, int& poles,
                      bool wide, bool reset) {
  auto table = session.attr("pole_display")(project);
  auto rows = nb::cast<Array>(table["rows"]);
  auto reasons = nb::cast<Strings>(table["reasons"]);
  const int recommended = nb::cast<int>(table["recommended"]);
  const bool pulse = text(project["kind"]) == "switched";
  ImGui::SeparatorText("2.   Pick rotor poles");
  ImGui::TextColored(
      recommended ? recommendedColor : muted, "%s",
      recommended ? "Teal = recommended" : "No recommended pair");
  ImGui::SameLine();
  ImGui::TextColored(pink, "    Selected    %d poles", poles);
  if (wide) {
    ImGui::SameLine();
    ImGui::TextDisabled(
        "    Hover over a heading or value for an explanation.");
  }
  ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, {7, 4});
  bool changed = false;
  constexpr auto flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                         ImGuiTableFlags_SizingStretchProp |
                         ImGuiTableFlags_BordersOuter;
  const int columns = wide ? 6 : 3;
  if (ImGui::BeginTable("##poleTable", columns, flags,
                        {0, wide ? 218.f : 194.f})) {
    if (reset || ImGui::IsWindowAppearing()) ImGui::SetScrollY(0);
    ImGui::TableSetupScrollFreeze(0, 1);
    constexpr const char* labels[] = {"Poles",    "Winding factor",
                                      "Symmetry", "Winding repeats",
                                      "Hz",       "Order"};
    constexpr float weights[] = {.8f, 1.35f, 1.1f, 1.4f, 1.f, .8f};
    for (int col = 0; col < columns; ++col)
      ImGui::TableSetupColumn(labels[col], ImGuiTableColumnFlags_WidthStretch,
                              weights[col]);
    ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
    int hovered = -1;
    for (int col = 0; col < columns; ++col) {
      ImGui::TableNextColumn();
      ImGui::TableHeader(labels[col]);
      windingHelp(session, project, labels[col]);
      if (ImGui::TableGetColumnFlags(col) & ImGuiTableColumnFlags_IsHovered)
        hovered = col;
    }
    for (int i = 0; i < int(rows.shape(0)); ++i) {
      const int p = int(rows(i, 1));
      const int symmetry = int(rows(i, 6));
      const bool blocked = !reasons[i].empty();
      const bool active = p == poles;
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      if (active)
        ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1,
                               IM_COL32(141, 35, 80, 165));
      ImGui::PushStyleColor(ImGuiCol_Text, blocked           ? warningColor
                                           : i < recommended ? recommendedColor
                                                             : bright);
      auto label = std::to_string(p) + (blocked ? "  !" : "");
      if (ImGui::Selectable(label.c_str(), false,
                            ImGuiSelectableFlags_SpanAllColumns |
                                ImGuiSelectableFlags_DontClosePopups) &&
          !active) {
        poles = p;
        changed = true;
      }
      if (hovered >= 0)
        windingHelp(session, project, labels[hovered], p, reasons[i]);
      ImGui::TableNextColumn();
      if (pulse || std::isnan(rows(i, 3)))
        ImGui::TextDisabled("-");
      else
        ImGui::Text("%.3f", rows(i, 3));
      ImGui::TableNextColumn();
      ImGui::Text("%d-fold", symmetry);
      if (wide)
        for (int j : {7, 4, 5}) {
          ImGui::TableNextColumn();
          if (j != 4 && !rows(i, j))
            ImGui::TextDisabled("-");
          else
            ImGui::Text(j == 4 ? "%.1f" : "%.0f", rows(i, j));
        }
      ImGui::PopStyleColor();
    }
    ImGui::EndTable();
  }
  ImGui::PopStyleVar();
  ImGui::TextDisabled("!   Geometry only. Hover for details.");
  return changed;
}

struct Catalog {
  Strings sections;
  std::vector<Samples> icons;
  std::vector<double> tips;
  int selected = 0, slots = 12, poles = 14, span = 1, level = 2;
  double rpm = 2400;
  bool outer = true, replacing = false;
  ImGuiTextFilter filter;
  char path[4096]{};
  Strings folders, assemblies;
  std::string directory, parent;
  bool showFolderGuide = false;
  std::vector<Strings> requiredFiles, referenceFiles;

  void folderGuide(nb::object session) {
    if (showFolderGuide) {
      showFolderGuide = false;
      auto guide = session.attr("folder_guide")();
      requiredFiles = nb::cast<std::vector<Strings>>(guide[0]);
      referenceFiles = nb::cast<std::vector<Strings>>(guide[1]);
      ImGui::OpenPopup("Open motor folder");
    }
    const auto size = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos({size.x * .5f, size.y * .5f}, ImGuiCond_Always, {.5f, .5f});
    ImGui::SetNextWindowSize({std::min(728.f, size.x - 24), std::min(726.f, size.y - 24)});
    bool open = true;
    if (!ImGui::BeginPopupModal("Open motor folder", &open,
                                ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove))
      return;
    ImGui::BeginChild("Folder contents", {0, -54});
    if (ImGui::IsWindowAppearing()) ImGui::SetScrollY(0);
    ImGui::TextWrapped("Choose one motor folder. Use either a Motor-CAD export or a single CAD assembly.");
    ImGui::SeparatorText("Motor-CAD export");
    ImGui::TextColored(recommendedColor, "\uf6b5   MyMotor/     ·     4 required files");
    ImGui::TextWrapped("Keep these four binary STL files together in one directory. Export in mm "
                       "with a shared origin and the shaft along Z.");
    const auto row = [](const std::string& filename, const char* role) {
      ImGui::Indent(16);
      ImGui::TextUnformatted(filename.c_str());
      if (ImGui::GetContentRegionAvail().x > 540) ImGui::SameLine(318);
      ImGui::PushTextWrapPos(0);
      ImGui::TextDisabled("%s", role);
      ImGui::PopTextWrapPos();
      ImGui::Unindent(16);
    };
    for (const auto& file : requiredFiles) row(file[1], file[0].c_str());
    ImGui::TextWrapped("Group all slots in the slot file and all magnets in the magnet file. "
                       "Space each group evenly. Keep the solids closed and separate so the workbench "
                       "can count them. All active solids must cross the same section plane.");
    if (ImGui::TreeNode("Other accepted filenames and export limits")) {
      ImGui::TextWrapped("Use only one filename per role. Case, spaces, dashes and repeated "
                         "underscores are interchangeable. A prefix such as model_ is allowed.");
      for (const auto& file : requiredFiles)
        ImGui::TextWrapped("%s   /   %s", file[1].c_str(), file[2].c_str());
      ImGui::TextWrapped("The four files together can contain up to 1 million triangles and 512 solids.");
      ImGui::TreePop();
    }
    ImGui::Spacing();
    ImGui::TextColored(recommendedColor, "Optional files in the same directory");
    row("motor.json", "Restores a matching saved project");
    for (const auto& file : referenceFiles) row(file[1], file[0].c_str());
    row("AnyName.dxf", "Drawing summary and units");
    ImGui::TextWrapped("The accessory STLs and DXF are for reference only. The field solver uses "
                       "the four required files. Review wire size, turns, materials, current and speed "
                       "before solving. Geometry alone cannot supply these settings.");
    ImGui::SeparatorText("Alternative · STEP or IGES");
    ImGui::TextColored(recommendedColor, "\uf6b5   MyMotor/     ·     1 required file");
    row("Motor.step", ".step, .stp, .iges or .igs");
    ImGui::TextWrapped("Use one assembly with separate solids for both cores, each slot and each "
                       "magnet. Assign them in Solids after opening. No STL files are needed.");
    ImGui::Spacing();
    ImGui::TextWrapped("The search includes three subfolder levels. A complete STL set takes priority "
                       "over an assembly. If there are several motors, select just one motor's folder.");
#ifdef __EMSCRIPTEN__
    ImGui::TextWrapped("The browser accepts up to 128 MB of selected files.");
#endif
    ImGui::EndChild();
    ImGui::Separator();
    if (ImGui::Button("Cancel", {92, 36}) || ImGui::IsKeyPressed(ImGuiKey_Escape))
      ImGui::CloseCurrentPopup();
    ImGui::SameLine(ImGui::GetWindowWidth() - 194);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(.72f, .15f, .34f, 1.f));
    const bool choose = ImGui::Button("\uf6b5   Choose folder", {180, 36});
    ImGui::PopStyleColor();
    if (choose) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
    if (!choose) return;
    session.attr("message") = "";
#ifdef __EMSCRIPTEN__
    browser::chooseFile(1);
#else
    if (!flag(session.attr("choose_folder")())) {
      browse(session, "");
      ImGui::OpenPopup("Import solids");
    }
#endif
  }

  void browse(nb::object session, const std::string& location) {
    auto entries = session.attr("browse")(location);
    if (entries.is_none()) return;
    directory = text(entries[0]);
    parent = text(entries[1]);
    folders = nb::cast<Strings>(entries[2]);
    assemblies = nb::cast<Strings>(entries[3]);
    std::snprintf(path, sizeof(path), "%s", directory.c_str());
  }

  nb::object draft;

  bool dimension(nb::object project, nb::object dimensions, const char* key,
                 const char* label, const char* hint, ImVec2 position,
                 float width) {
    auto values = nb::cast<std::vector<double>>(dimensions[key]);
    double value = values[0], low = values[1], high = values[2];
    ImGui::SetCursorScreenPos(position);
    ImGui::TextDisabled("%s", label);
    ImGui::SetCursorScreenPos({position.x, position.y + 18});
    ImGui::SetNextItemWidth(width);
    ImGui::PushID(key);
    ImGui::BeginDisabled(high <= low);
    const float speed = std::clamp(float((high - low) / 450.), .001f, .1f);
    bool edited =
        ImGui::DragScalar("##mm", ImGuiDataType_Double, &value, speed, &low,
                          &high, "%.3f", ImGuiSliderFlags_AlwaysClamp);
    if (edited) draft.attr("edit")(project, key, value);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort)) {
      if (ImGui::BeginTooltip()) {
        ImGui::PushTextWrapPos(340);
        ImGui::TextColored(recommendedColor, "%s   /   mm", label);
        ImGui::TextWrapped("%s", hint);
        ImGui::TextDisabled("Range %.4g to %.4g mm", low, high);
        ImGui::TextDisabled("Drag or Ctrl+click to enter a value.");
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
      }
    }
    ImGui::EndDisabled();
    ImGui::PopID();
    return edited;
  }

  bool drawing(nb::object project, nb::object info, ImVec2 origin,
               float width) {
    auto dimensions = info["dimensions"];
    auto curve = nb::cast<Samples>(info["points"]);
    auto* draw = ImGui::GetWindowDrawList();
    const float x = origin.x, y = origin.y;
    const float field = 75;
    const float left = x + field + 29, right = x + width - field - 29;
    const float center = (left + right) / 2;
    const float top = y + 41, bottom = y + 249;
    const float depth = number(project["depth"]);
    const float fraction = std::clamp(
        depth / (depth + float(number(project["yoke"]))), .46f, .92f);
    const float root = bottom - fraction * (bottom - top);
    const float tip = number(project["tip"]) / 100;
    const float shoe = bottom - (bottom - root) * tip;
    const float shoulder =
        shoe - (bottom - root) * number(project["shoulder"]) / 100;
    const float fillet =
        root + (bottom - root) * number(project["fillet"]) / depth;
    const float bodyHalf = (right - left) * number(project["width"]) / 200;
    const float floor = number(project["floor"]);
    const float floorHalf = floor ? (right - left) * floor / 200 : bodyHalf;
    const float mouthHalf = (right - left) * curve.front()[1] / 2;
    ImGui::SetCursorScreenPos(origin);
    ImGui::TextColored(recommendedColor, "Stator section    /    mm");
    sectionSketch(curve, tip, {left, top}, right - left, bottom - top,
                  fraction);
    constexpr ImU32 line = IM_COL32(74, 231, 244, 255);
    constexpr ImU32 edge = IM_COL32(22, 55, 66, 255);
    auto leader = [&](bool onRight, int row, ImVec2 point) {
      float sign = onRight ? 1 : -1;
      float start = onRight ? x + width - field - 3 : x + field + 3;
      float bend = (onRight ? right : left) + sign * 15;
      float height = y + 55 + row * 59;
      ImVec2 path[] = {{start, height}, {bend, height}, point};
      draw->AddPolyline(path, 3, edge, 0, 3.f);
      draw->AddPolyline(path, 3, line, 0, 1.2f);
      draw->AddCircleFilled(point, 3.4f, edge);
      draw->AddCircleFilled(point, 2.2f, line);
    };
    auto measure = [&](ImVec2 a, ImVec2 b) {
      draw->AddLine(a, b, edge, 3);
      draw->AddLine(a, b, line, 1);
      ImVec2 delta = a.x == b.x ? ImVec2{4, 0} : ImVec2{0, 4};
      for (auto p : {a, b})
        draw->AddLine({p.x - delta.x, p.y - delta.y},
                      {p.x + delta.x, p.y + delta.y}, line, 1.5f);
    };
    measure({left - 7, top}, {left - 7, root});
    measure({left - 7, root}, {left - 7, bottom});
    measure({center - bodyHalf, shoulder}, {center + bodyHalf, shoulder});
    measure({center - mouthHalf, bottom + 5}, {center + mouthHalf, bottom + 5});
    leader(false, 0, {left - 7, (top + root) / 2});
    leader(false, 1, {left - 7, (root + bottom) / 2});
    leader(false, 2,
           {center - (mouthHalf + bodyHalf) / 2, (shoe + shoulder) / 2});
    leader(false, 3, {center - mouthHalf, (bottom + shoe) / 2});
    leader(true, 0,
           {center + (right - left) * float(curve.back()[1]) * .5f, root});
    leader(true, 1, {center + floorHalf, fillet});
    leader(true, 2, {center + bodyHalf, shoulder});
    leader(true, 3, {center + mouthHalf, bottom + 5});
    bool edited = false;
    auto entry = [&](bool onRight, int row, const char* key, const char* label,
                     const char* hint) {
      edited |= dimension(project, dimensions, key, label, hint,
                          {onRight ? x + width - field : x, y + 24 + row * 59},
                          field);
    };
    entry(false, 0, "yoke", "Yoke",
          "Radial thickness of the stator iron behind the slot.");
    entry(false, 1, "depth", "Slot depth",
          "Distance from the air-gap face to the slot floor. Shoe and shoulder "
          "heights scale with this depth.");
    entry(false, 2, "shoulder", "Shoulder",
          "Radial height of the transition between the narrow opening and the "
          "slot body.");
    entry(false, 3, "tip", "Shoe",
          "Radial thickness of the tooth shoe at the air gap.");
    entry(true, 0, "fillet", "Fillet R",
          "Corner radius where the slot walls meet the floor. The available "
          "space limits this radius.");
    entry(true, 1, "floor", "Floor width",
          "Arc width at the slot floor before rounding the two corners.");
    entry(true, 2, "width", "Body width",
          "Arc width at the end of the shoulder. The opening scales with the "
          "body.");
    entry(true, 3, "mouth", "Mouth",
          "Opening between the tooth shoes measured along the stator air-gap "
          "surface.");
    edited |= dimension(project, dimensions, "bow", "Wall bow",
                        "Extra width at the midpoint of the slot body. "
                        "Negative values narrow the middle.",
                        {x, y + 263}, field);
    edited |=
        dimension(project, dimensions, "pitch", "Slot pitch",
                  "Arc between consecutive slots at the air gap. Editing pitch "
                  "changes the stator radius while keeping the slot count.",
                  {center - field / 2, y + 263}, field);
    return edited;
  }

  void open(nb::object session) {
    if (sections.empty()) {
      sections = nb::cast<Strings>(session.attr("sections"));
      icons =
          nb::cast<std::vector<Samples>>(session.attr("section_thumbnails")());
      tips = nb::cast<std::vector<double>>(session.attr("section_tips"));
    }
    draft = session.attr("section_draft")();
    nb::object p = session.attr("section_base")();
    replacing = !p.is(session.attr("project"));
    auto source = text(p["section_source"]);
    auto it = std::find(sections.begin(), sections.end(),
                        source.empty() ? text(p["section"]) : source);
    selected = it == sections.end() ? 0 : int(it - sections.begin());
    slots = nb::cast<int>(p["slots"]);
    poles = nb::cast<int>(p["poles"]);
    span = nb::cast<int>(p["span"]);
    level = nb::cast<int>(p["mesh"]);
    rpm = number(p["rpm"]);
    outer = flag(p["outer"]);
    filter.Clear();
    ImGui::OpenPopup("Stator section templates");
  }

  void browser() {
    ImGui::BeginChild("profiles", {218, 0});
    ImGui::TextColored(pink, "\ufbba  %d stator sections",
                       int(sections.size()));
    filter.Draw("##filter", -1);
    ImGui::BeginChild("shapes", {0, 0});
    for (int i = 0; i < int(sections.size()); ++i) {
      if (!filter.PassFilter(sections[i].c_str())) continue;
      auto start = ImGui::GetCursorScreenPos();
      ImGui::PushID(i);
      if (ImGui::Selectable("##shape", selected == i,
                            ImGuiSelectableFlags_DontClosePopups, {0, 46}))
        selected = i;
      if (ImGui::IsItemVisible()) {
        sectionSketch(icons[i], tips[i], {start.x + 6, start.y + 4}, 46, 38);
        ImGui::GetWindowDrawList()->AddText(
            {start.x + 66, start.y + 14},
            ImGui::GetColorU32(selected == i ? pink : bright),
            sections[i].c_str());
      }
      if (i == selected && ImGui::IsWindowAppearing())
        ImGui::SetScrollHereY(.5f);
      ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::EndChild();
  }

  bool controls(nb::object session) {
    ImGui::BeginGroup();
    ImGui::TextColored(pink, "%s", sections[selected].c_str());
    bool edited = layout(outer);
    bool pulse = text(session.attr("section_base")()["kind"]) == "switched";
    edited |= windingControls(slots, span, level, pulse);
    ImGui::SetNextItemWidth(132);
    if (ImGui::InputDouble("Speed (rpm)", &rpm, 0, 0, "%.0f")) {
      rpm = std::clamp(rpm, 0., 120000.);
    }
    ImGui::EndGroup();
    return edited;
  }

  bool draw(nb::object session, const Strings& examples) {
    const float w = (ImGui::GetContentRegionAvail().x - 12) / 4;
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, {3, 5});
    if (ImGui::Button("\ufae9 Templates", {w + 10, 27})) open(session);
    ImGui::SameLine(0, 4);
    if (ImGui::Button("\uf6b5 Folder", {w, 27})) showFolderGuide = true;
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Review required and optional files, then choose a motor folder.");
    ImGui::SameLine(0, 4);
    if (ImGui::Button("\uf500 CAD", {w - 17, 27})) {
      session.attr("message") = "";
#ifdef __EMSCRIPTEN__
      browser::chooseFile(0);
#else
      browse(session, "");
      ImGui::OpenPopup("Import solids");
#endif
    }
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Open a STEP or IGES assembly.");
    ImGui::SameLine(0, 4);
    if (ImGui::Button("\uf87c Examples", {w + 7, 27}))
      ImGui::OpenPopup("Motor examples");
    ImGui::PopStyleVar();
    bool applied = false;
    ImGui::SetNextWindowSize({310, std::min(445.f, ImGui::GetIO().DisplaySize.y - 24)});
    if (ImGui::BeginPopup("Motor examples")) {
      ImGui::TextColored(pink, "Complete motor examples");
      ImGui::TextWrapped("Choosing an example replaces the full project.");
      ImGui::Separator();
      for (int i = 0; i < int(examples.size()); ++i) {
        if (ImGui::Selectable(examples[i].c_str())) {
          session.attr("select")(i);
          applied = true;
        }
      }
      ImGui::EndPopup();
    }
    folderGuide(session);
#ifndef __EMSCRIPTEN__
    ImGui::SetNextWindowSize({632, 498});
    if (ImGui::BeginPopupModal("Import solids", nullptr,
                               ImGuiWindowFlags_NoResize)) {
      ImGui::TextColored(recommendedColor, "Motor-CAD drawing folder   /   STEP or IGES assembly");
      ImGui::TextWrapped(
          "Select the folder or assembly. "
          "Use a binary STL export in mm with both laminations, rotor magnets "
          "and stator slot areas. Rotation axis is Z.");
      ImGui::SetNextItemWidth(-1);
      ImGui::InputTextWithHint("##cad", "Folder or assembly path", path, sizeof(path));
      if (ImGui::Button("Home")) browse(session, "~");
      ImGui::SameLine();
      if (ImGui::Button("Downloads")) browse(session, "");
      ImGui::SameLine();
      if (ImGui::Button("Up")) browse(session, parent);
      ImGui::SameLine();
      if (ImGui::Button("Browse path")) browse(session, path);
      ImGui::BeginChild("folders", {0, 203}, true);
      std::string next;
      for (const auto& folder : folders) {
        ImGui::PushID(folder.c_str());
        if (ImGui::Selectable(("\uf6b5   " + folder).c_str()))
          next = directory + "/" + folder;
        ImGui::PopID();
      }
      for (const auto& file : assemblies) {
        const auto candidate = directory + "/" + file;
        ImGui::PushID(file.c_str());
        if (ImGui::Selectable(("\uf500   " + file).c_str(), candidate == path))
          std::snprintf(path, sizeof(path), "%s", candidate.c_str());
        ImGui::PopID();
      }
      if (folders.empty() && assemblies.empty())
        ImGui::TextDisabled("Choose Open selection to read this folder.");
      if (!next.empty()) {
        browse(session, next);
        ImGui::SetScrollY(0);
      }
      ImGui::EndChild();
      if (ImGui::Button("\uf6b5  Open selection", {176, 32})) {
        session.attr("import_cad")(path);
        ImGui::CloseCurrentPopup();
      }
      ImGui::SameLine();
      if (ImGui::Button("Close") || !session.attr("preview").is_none())
        ImGui::CloseCurrentPopup();
      ImGui::TextWrapped("%s", text(session.attr("message")).c_str());
      ImGui::EndPopup();
    }
#endif
    ImGui::SetNextWindowSize(
        {std::min(1240.f, ImGui::GetIO().DisplaySize.x - 20),
         std::min(850.f, ImGui::GetIO().DisplaySize.y - 20)});
    if (ImGui::BeginPopupModal("Stator section templates", nullptr,
                               ImGuiWindowFlags_NoResize)) {
      const int previous = selected;
      const bool stacked = ImGui::GetWindowWidth() < 1090;
      if (!stacked) {
        browser();
        ImGui::SameLine(0, 18);
      }
      ImGui::BeginChild("configuration", {0, 0});
      const float body = ImGui::GetContentRegionAvail().y - 53;
      ImGui::BeginChild("details", {0, body});
      if (replacing)
        ImGui::TextWrapped(
            "Starting a new radial BLDC design. The current study has no "
            "editable stator.");
      if (stacked) {
        ImGui::SetNextItemWidth(-1);
        if (ImGui::BeginCombo("##section", sections[selected].c_str())) {
          for (int i = 0; i < int(sections.size()); ++i) {
            auto pos = ImGui::GetCursorScreenPos();
            if (ImGui::Selectable(("             " + sections[i]).c_str(), selected == i, 0, {0, 36}))
              selected = i;
            if (ImGui::IsItemVisible())
              sectionSketch(icons[i], tips[i], {pos.x, pos.y + 2}, 40, 30);
          }
          ImGui::EndCombo();
        }
      }
      const auto origin = ImGui::GetCursorScreenPos();
      const float width = ImGui::GetContentRegionAvail().x;
      const float right = origin.x + (stacked ? (width - 296) / 2 : width - 296);
      const float center = stacked ? origin.x + (width - 204) / 2 : right - 222;
      const float sketchY = origin.y + (stacked ? 600 : 0);
      ImGui::SetCursorScreenPos({right, origin.y});
      bool reset = controls(session) || previous != selected;
      auto getPreview = [&]() {
        return draft.attr("preview")(sections[selected], slots, poles, span,
                                     outer, rpm, level);
      };
      auto choice = getPreview();
      nb::object project = choice[0], info = choice[1];
      auto dimensions = info["dimensions"];
      ImGui::PushID(selected);
      const ImVec2 drawingOrigin{origin.x, origin.y + (stacked ? 304.f : 0.f)};
      bool edited = drawing(project, info, drawingOrigin, stacked ? width : center - origin.x - 18);
      edited |= dimension(project, dimensions, "radius", "Stator radius",
                          "Radius of the stator at the air gap. Changing "
                          "radius changes the slot pitch.",
                          {right, origin.y + 152}, 139);
      edited |= dimension(project, dimensions, "gap", "Air gap",
                          "Radial clearance between the rotor and stator.",
                          {right + 153, origin.y + 152}, 139);
      edited |= dimension(project, dimensions, "stack", "Stator stack",
                          "Axial length of the stator and straight wire segments.",
                          {right, origin.y + 202}, 139);
      edited |= dimension(project, dimensions, "rotorStack", "Rotor stack",
                          "Axial rotor length. Follows stator length until edited.",
                          {right + 153, origin.y + 202}, 139);
      edited |= dimension(project, dimensions, "back", "Rotor back iron",
                          "Radial thickness behind the rotor poles.",
                          {right, origin.y + 252}, 139);
      ImGui::SetCursorScreenPos({right + 153, origin.y + 270});
      if (ImGui::Button("Reset dimensions", {139, 26})) {
        draft.attr("reset")(sections[selected]);
        edited = true;
      }
      ImGui::PopID();
      ImGui::SetCursorScreenPos({center, sketchY + 280});
      ImGui::TextDisabled(stacked ? "Drag a dimension to edit" : "Drag or Ctrl+click to type");
      if (edited) {
        choice = getPreview();
        project = choice[0];
        info = choice[1];
      }
      ImGui::SetCursorScreenPos({center, sketchY + 27});
      sketch(project, nb::cast<Samples>(info["points"]));
      ImGui::SetCursorScreenPos({center + 25, sketchY + 242});
      ImGui::TextDisabled("%d slots    /    %d poles", slots, poles);
      ImGui::SetCursorScreenPos({origin.x, sketchY + 319});
      ImGui::SeparatorText("Your winding");
      bool valid = flag(info["valid"]);
      if (valid) {
        auto m = nb::cast<std::vector<double>>(info["metrics"]);
        const char* topics[] = {"Slots", "Poles", "Span", "Hz"};
        const char* formats[] = {"%.0f slots", "%.0f poles", "Span %.0f",
                                 "%.1f Hz"};
        for (int j = 0; j < 4; ++j) {
          if (j) ImGui::SameLine(0, 18);
          ImGui::TextColored(recommendedColor, formats[j], m[j == 3 ? 4 : j]);
          windingHelp(session, project, topics[j]);
        }
        if (m[3]) {
          if (!stacked) ImGui::SameLine();
          ImGui::Text("    kw %.3f", m[3]);
          windingHelp(session, project, "Winding factor");
        }
        if (!stacked || m[3]) ImGui::SameLine();
        ImGui::Text("    %.0f sector%s", m[6], m[6] == 1 ? "" : "s");
        windingHelp(session, project, "Symmetry");
        if (m[5]) {
          ImGui::SameLine();
          ImGui::Text("    Order %.0f", m[5]);
          windingHelp(session, project, "Order");
        }
      } else {
        ImGui::TextColored(
            warningColor, "%d slots     %d poles     Span %d     Geometry only",
            slots, poles, span);
      }
      ImGui::PushStyleColor(ImGuiCol_Text,
                            valid ? muted : ImVec4(1, .72f, .32f, 1));
      ImGui::TextWrapped("%s", text(info["note"]).c_str());
      ImGui::PopStyleColor();
      poleTable(session, project, poles, width >= 690, reset || edited);
      ImGui::EndChild();
      ImGui::Separator();
      ImGui::BeginDisabled(!valid);
      ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(.82, .11, .38, 1));
      bool solve = ImGui::Button(stacked ? "\ufa9e  Solve" : "\ufa9e  Apply and solve",
                                  {stacked ? 110.f : 186.f, 33});
      ImGui::PopStyleColor();
      ImGui::EndDisabled();
      ImGui::SameLine();
      if (ImGui::Button(stacked ? "\ufa29  Apply" : "\ufa29  Apply to editor",
                        {stacked ? 110.f : 165.f, 33}) || solve) {
        session.attr("apply_section")(project, solve);
        applied = true;
        ImGui::CloseCurrentPopup();
      }
      ImGui::SameLine();
      if (ImGui::Button("Cancel", {95, 33})) ImGui::CloseCurrentPopup();
      ImGui::EndChild();
      ImGui::EndPopup();
    }
    return applied;
  }
};
}  // namespace motor
