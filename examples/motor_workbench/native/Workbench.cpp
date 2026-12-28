#include "Panel.hpp"

namespace motor {
namespace {
constexpr ImGuiWindowFlags kFixed =
    ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
    ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus;

void theme(const std::string& font) {
  auto& io = ImGui::GetIO();
  io.IniFilename = nullptr;
  if (std::filesystem::exists(raisim::pathFromUtf8(font))) {
    static const ImWchar glyphs[] = {0x20,   0xff,   0x370,  0x3ff, 0x2212,
                                     0x2212, 0x221a, 0x221a, 0};
    io.Fonts->AddFontFromFileTTF(font.c_str(), 16, nullptr, glyphs);
    auto icons = raisim::pathFromUtf8(font).parent_path().parent_path() /
                 "uicons" / "uicons-regular-rounded-fem.ttf";
    if (std::filesystem::exists(icons)) {
      static const ImWchar range[] = {0xf143, 0xfeb3, 0};
      ImFontConfig config;
      config.MergeMode = true;
      config.PixelSnapH = true;
      config.GlyphOffset.y = 2.f;
      io.Fonts->AddFontFromFileTTF(raisim::pathUtf8(icons).c_str(), 15, &config,
                                   range);
    }
    io.Fonts->AddFontFromFileTTF(font.c_str(), 21, nullptr, glyphs);
  }
  ImGui::StyleColorsDark();
  auto& s = ImGui::GetStyle();
  s.WindowPadding = {14, 12};
  s.FramePadding = {8, 5};
  s.ItemSpacing = {7, 6};
  s.FrameRounding = 4;
  s.WindowBorderSize = 0;
  s.ScrollbarSize = 11;
  auto* c = s.Colors;
  c[ImGuiCol_WindowBg] = {.092f, .097f, .118f, 1};
  c[ImGuiCol_PopupBg] = {.105f, .113f, .135f, 1};
  c[ImGuiCol_TitleBgActive] = {.21f, .20f, .265f, 1};
  c[ImGuiCol_ModalWindowDimBg] = {.025f, .027f, .038f, .62f};
  c[ImGuiCol_Text] = bright;
  c[ImGuiCol_TextDisabled] = muted;
  c[ImGuiCol_FrameBg] = {.17f, .18f, .217f, 1};
  c[ImGuiCol_Button] = c[ImGuiCol_Header] =
      c[ImGuiCol_Tab] = {.155f, .165f, .20f, 1};
  c[ImGuiCol_TabActive] = {.31f, .19f, .26f, 1};
  c[ImGuiCol_CheckMark] = c[ImGuiCol_SliderGrab] = c[ImGuiCol_ButtonActive] =
      pink;
  c[ImGuiCol_HeaderHovered] = c[ImGuiCol_ButtonHovered] =
      c[ImGuiCol_TabHovered] =
          c[ImGuiCol_FrameBgHovered] = {.45f, .21f, .34f, 1};
  c[ImGuiCol_Separator] = {.24f, .25f, .28f, 1};
}

void window(const char* label, float x, float y, float w, float h) {
  ImGui::SetNextWindowPos({x, y});
  ImGui::SetNextWindowSize({w, h});
  ImGui::Begin(label, nullptr, kFixed);
}

void solveProgress(const Panel& panel, const std::string& stage) {
  const float fraction = float(number(panel.session.attr("progress")));
  ImGui::TextUnformatted(stage.c_str());
  ImGui::SameLine(ImGui::GetWindowWidth() - 58);
  ImGui::Text("%.0f%%", fraction * 100);
  ImGui::PushStyleColor(ImGuiCol_PlotHistogram, pink);
  ImGui::ProgressBar(fraction, {-1, 9}, "");
  ImGui::PopStyleColor();
}

void sidebar(Panel& panel, Scene& scene, float width, float height, bool* open) {
  window("Inspector", 0, 0, width, height);
  auto* d = ImGui::GetWindowDrawList();
  d->AddRectFilledMultiColor({0, 0}, {width, 4}, IM_COL32(255, 169, 72, 255),
                             IM_COL32(132, 94, 241, 255),
                             IM_COL32(132, 94, 241, 255),
                             IM_COL32(255, 169, 72, 255));
  ImGui::SetCursorPos({15, 20});
  const bool fonts = ImGui::GetIO().Fonts->Fonts.Size > 1;
  if (fonts) ImGui::PushFont(ImGui::GetIO().Fonts->Fonts[1]);
  ImGui::TextColored(pink, "RaiSim");
  ImGui::SameLine();
  ImGui::TextUnformatted("Motor Workbench");
  if (fonts) ImGui::PopFont();
  if (open) {
    ImGui::SameLine(width - 108);
    if (ImGui::Button("View motor", {94, 32})) *open = false;
  }
  ImGui::Spacing();
  ImGui::BeginDisabled(panel.busy());
  if (scene.preview) {
    ImGui::BeginChild(
        "##assignment",
        {0, std::max(40.f, ImGui::GetContentRegionAvail().y - 117)});
    panel.assignments(scene);
    ImGui::EndChild();
  } else {
    if (panel.catalog.draw(panel.session, panel.names)) {
      panel.project = nb::cast<nb::dict>(panel.session.attr("project"));
      panel.changed = true;
      panel.page = 0;
    }
    ImGui::Spacing();
    const char* tabs[] = {"\ufa29  Edit", "\uf3a2  Results", "\uf5ea  Sweep",
                          "\uf56a  File"};
    const float w = (ImGui::GetContentRegionAvail().x - 12) / 4.f;
    for (int i = 0; i < 4; ++i) {
      if (i) ImGui::SameLine(0, 4);
      if (tab(tabs[i], panel.page == i, w)) panel.page = i;
    }
    ImGui::Spacing();
    const float body = std::max(40.f, ImGui::GetContentRegionAvail().y - 117);
    ImGui::BeginChild("##body", {0, body});
    if (panel.page == 0) panel.inputs();
    if (panel.page == 1) panel.summary();
    if (panel.page == 2) panel.sweep();
    if (panel.page == 3) panel.files();
    ImGui::EndChild();
  }
  ImGui::EndDisabled();
  ImGui::Separator();
  std::string message = text(panel.session.attr("message"));
  if (message.empty() && scene.preview && panel.previewing())
    message = text(panel.session.attr("preview").attr("wire_error"));
  const bool busy = panel.busy();
  ImGui::BeginChild("##message", {0, 48});
  if (busy && !panel.session.attr("progress").is_none())
    solveProgress(panel, message);
  else if (!message.empty())
    ImGui::TextWrapped("%s", message.c_str());
  else if (scene.preview)
    ImGui::TextWrapped(
        "Review wire and material settings before solving. Amber marks the selection in Solids.");
  else if (panel.changed)
    ImGui::TextColored(pink, "Inputs changed · showing previous solution");
  else {
    ImGui::TextDisabled("Solved in %.3g s",
                        number(panel.session.attr("elapsed")));
    auto warnings = nb::cast<Strings>(panel.result["warnings"]);
    if (!warnings.empty())
      ImGui::TextColored({1, .73f, .34f, 1}, "%d design warning%s in Results",
                         int(warnings.size()), warnings.size() == 1 ? "" : "s");
  }
  ImGui::EndChild();
  ImGui::PushStyleColor(ImGuiCol_Button, busy ? ImVec4(.31, .32, .36, 1)
                                              : ImVec4(.82, .11, .38, 1));
  if (ImGui::Button(busy            ? "\uf4f4   Cancel"
                    : scene.preview ? "\ufa9e  Solve CAD section"
                                    : "\ufa9e   Solve design",
                    {-1, 38})) {
    if (busy)
      panel.session.attr("cancel")();
    else if (scene.preview && panel.previewing())
      panel.session.attr("solve_cad")();
    else
      panel.session.attr("start")();
  }
  ImGui::PopStyleColor();
  ImGui::End();
}

struct Ruler {
  bool active = false;
  int count = 0, pressed = -1;
  std::array<glm::vec3, 3> points{};
  float degrees = -1.f;

  void clear(nb::object session) {
    if (count >= 2) session.attr("ruler_mm") = 0.;
    if (count == 3) session.attr("ruler_degrees") = -1.;
    count = 0;
    pressed = -1;
    degrees = -1.f;
  }

  void pick(glm::vec3 point, float scale, nb::object session) {
    if (count == 3) clear(session);
    if (count && glm::distance(point, points[count - 1]) <= 1e-6f) return;
    points[count++] = point;
    if (count == 2) {
      session.attr("ruler_mm") = double(glm::distance(points[0], points[1]) / scale);
    } else if (count == 3) {
      const auto ba = points[0] - points[1], bc = points[2] - points[1];
      degrees = glm::degrees(std::atan2(glm::length(glm::cross(ba, bc)), glm::dot(ba, bc)));
      session.attr("ruler_degrees") = double(degrees);
    }
  }

  static void angleArc(ImDrawList* draw, ImVec2 a, ImVec2 b, ImVec2 c, float degrees) {
    const float radius = std::min({38.f, .35f * std::hypot(a.x - b.x, a.y - b.y),
                                  .35f * std::hypot(c.x - b.x, c.y - b.y)});
    if (radius < 5) return;
    const float start = std::atan2(a.y - b.y, a.x - b.x);
    const float sweep = std::remainder(std::atan2(c.y - b.y, c.x - b.x) - start,
                                       glm::radians(360.f));
    const float mid = start + .5f * sweep;
    constexpr auto gold = IM_COL32(255, 210, 98, 255);
    constexpr auto ink = IM_COL32(22, 25, 34, 235);
    for (float width : {5.f, 2.f}) {
      draw->PathArcTo(b, radius, std::min(start, start + sweep),
                      std::max(start, start + sweep), 32);
      draw->PathStroke(width > 2 ? ink : gold, 0, width);
    }
    char label[24];
    std::snprintf(label, sizeof(label), "%.2f°", degrees);
    const auto size = ImGui::CalcTextSize(label);
    const ImVec2 pos(b.x + std::cos(mid) * (radius + 30.f) - .5f * size.x,
                     b.y + std::sin(mid) * (radius + 30.f) - .5f * size.y);
    draw->AddRectFilled({pos.x - 5, pos.y - 3}, {pos.x + size.x + 5, pos.y + size.y + 3}, ink, 4);
    draw->AddText(pos, gold, label);
  }

  void draw(ImDrawList* draw, const ExampleApp::Viewport& vp, const glm::mat4& transform,
            const Scene::Hit& hit, float scale, nb::object session) {
    const auto& io = ImGui::GetIO();
    if (vp.hovered && ImGui::IsMouseClicked(0)) pressed = 0;
    if (vp.hovered && ImGui::IsMouseClicked(1)) pressed = 1;
    if (pressed >= 0 && ImGui::IsMouseReleased(pressed)) {
      if (vp.hovered && io.MouseDragMaxDistanceSqr[pressed] < io.MouseDragThreshold * io.MouseDragThreshold) {
        if (pressed == 1) {
          active = false;
          clear(session);
          return;
        }
        if (hit.tag >= 0) pick(hit.point, scale, session);
      }
      pressed = -1;
    }

    const auto origin = vp.origin;
    const ImVec2 limit(origin.x + vp.size.x, origin.y + vp.size.y);
    draw->PushClipRect(origin, limit);
    const auto project = [&](glm::vec3 point, ImVec2& screen) {
      const auto p = transform * glm::vec4(point, 1.f);
      if (p.w <= 0 || std::abs(p.z) > p.w) return false;
      screen = {origin.x + (.5f + .5f * p.x / p.w) * vp.size.x,
                origin.y + (.5f - .5f * p.y / p.w) * vp.size.y};
      return true;
    };
    constexpr auto dark = IM_COL32(22, 25, 34, 235);
    constexpr auto color = IM_COL32(255, 91, 155, 255);
    const int shown = count + (count < 2 && hit.tag >= 0);
    ImVec2 screen[3];
    bool visible[3]{};
    for (int i = 0; i < shown; ++i) {
      visible[i] = project(i < count ? points[i] : hit.point, screen[i]);
      if (i && visible[i - 1] && visible[i]) {
        draw->AddLine(screen[i - 1], screen[i], dark, 5.f);
        draw->AddLine(screen[i - 1], screen[i], color, 2.f);
      }
    }
    if (visible[0] && visible[1] && visible[2])
      angleArc(draw, screen[0], screen[1], screen[2], degrees);
    constexpr ImU32 colors[] = {color, IM_COL32(43, 211, 203, 255), IM_COL32(255, 210, 98, 255)};
    for (int i = 0; i < shown; ++i) {
      if (!visible[i]) continue;
      const auto p = screen[i];
      draw->AddCircleFilled(p, 7, dark);
      draw->AddCircleFilled(p, 5, colors[i]);
      draw->AddCircleFilled(p, 2, IM_COL32_WHITE);
      const char label[] = {char('A' + i), 0};
      draw->AddRectFilled({p.x + 8, p.y - 10}, {p.x + 26, p.y + 10}, dark, 4);
      draw->AddText({p.x + 12, p.y - 8}, colors[i], label);
    }

    draw->PopClipRect();

    ImGui::SetNextWindowPos({origin.x + 12, origin.y + 12});
    ImGui::SetNextWindowSize({318, 56});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 6.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {12, 9});
    ImGui::PushStyleColor(ImGuiCol_WindowBg, dark);
    ImGui::Begin("Distance", nullptr, ImGuiWindowFlags_NoDecoration |
                 ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove |
                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing);
    if (count == 3) {
      ImGui::Text("3D angle at B    %.2f°", degrees);
      ImGui::SameLine();
      ImGui::TextDisabled("  ·   Pick A to restart");
      ImGui::Text("AB  %.3f mm     BC  %.3f mm",
                  glm::distance(points[0], points[1]) / scale,
                  glm::distance(points[1], points[2]) / scale);
    } else if (shown == 2) {
      const auto delta = ((count == 2 ? points[1] : hit.point) - points[0]) / scale;
      const auto component = [](float x) { return std::abs(x) < .0005f ? 0.f : x; };
      ImGui::Text("AB  %.3f mm", glm::length(delta));
      ImGui::SameLine();
      ImGui::TextDisabled("  ·   %s", count == 2 ? "Pick C for angle at B" : "Pick B to measure");
      ImGui::Text("ΔX %.3f    ΔY %.3f    ΔZ %.3f",
                  component(delta.x), component(delta.y), component(delta.z));
    } else {
      ImGui::TextUnformatted(count ? "Pick a different point for B" :
                                   "Pick A and B for distance, then C for angle");
      ImGui::TextDisabled("Drag to orbit   ·   Right-click to exit");
    }
    ImGui::End();
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(2);
  }
};

struct Workbench {
  ExampleApp& app;
  Panel panel;
  Plot plot;
  Scene scene;
  Ruler ruler;
  raisin::RayraiWindow viewer;
  bool playing = false, showPlot = true, inspector = false;
  double next = 0;

  Workbench(ExampleApp& app, nb::object session, const std::string& initial)
      : app(app),
        panel(session),
        viewer(std::make_shared<raisim::World>(), 1500, 940) {
    auto quality = raisin::RayraiWindow::defaultRenderQualitySettings(
        raisin::RayraiWindow::RenderQualityPreset::Balanced);
    quality.mainLightDirection = glm::normalize(glm::vec3(.38f, .46f, -1.f));
    quality.mainLightAmbient = glm::vec3(.30f);
    quality.fxaaEnabled = true;
    quality.screenSpaceAoEnabled = true;
    quality.screenSpaceAoStrength = .85f;
    quality.screenSpaceAoRadius = 14.f;
    quality.screenSpaceAoBias = .002f;
    quality.shadowCenterOffset = 4.3f;
    quality.shadowOrthoHalfSize = 2.2f;
    quality.shadowFar = 14.f;
    quality.shadowBias = .00032f;
    quality.shadowStrength = .8f;
    quality.shadowPcfRadius = 2.5f;
    quality.mainLightDiffuse = glm::vec3(1.24f);
    quality.mainLightSpecular = glm::vec3(.5f);
    quality.pbrEnvironmentIntensity = .22f;
    quality.addViewerFillLights = false;
    quality.proceduralSkyBackgroundEnabled = false;
    quality.backgroundColorRgb255 = {214, 218, 225, 255};
    quality.fogDensity = 0;
    viewer.setRenderQualitySettings(quality);
    scene.orthographic = flag(session.attr("orthographic"));
    session.attr("ruler_mm") = 0.;
    session.attr("ruler_degrees") = -1.;
    panel.sync(scene, plot);
    if (initial == "field") setMode(Field);
    if (initial == "thermal") setMode(Thermal);
    if (initial == "map") setMode(Map);
    if (initial == "volume") setMode(Volume);
  }

  void setMode(Mode mode) {
    if (!panel.result.contains("frames") ||
        (mode == Volume && !panel.result.contains("magnetic3D")) ||
        (mode == Thermal && !panel.result.contains("thermal")))
      throw std::runtime_error(
          "Selected view is unavailable for this solution");
    ruler.clear(panel.session);
    scene.mode = mode;
    scene.fit = scene.dirty = true;
    scene.axial = scene.section = mode == Field;
    scene.slice = false;
    scene.explode = 0;
    plot.expanded = false;
    playing = false;
    plot.name = mode == Volume ? "3D air gap"
                : mode == Thermal ? "Temperature"
                : mode == Map   ? "Torque vs speed"
                                : "Torque";
    plot.last = -1;
  }

  float header(float x, float w, bool compact, bool shortView) {
    const bool solving = compact && panel.busy();
    const bool progress = solving && !panel.session.attr("progress").is_none();
    const bool previous = compact && !scene.preview && (panel.changed || solving);
    const float height = progress ? 100.f : previous ? 80.f : 56.f;
    window("Views", x, 0, w, height);
    if (compact) {
      if (ImGui::Button("\ufa29  Design", {94, 32})) inspector = true;
      ImGui::SameLine();
    }
    if (scene.preview)
      ImGui::TextUnformatted("CAD assembly    /    Motor setup");
    else if (scene.mode != Curves) {
      const char* labels[] = {"\uf500  Assembly", "\uf712  Flux density",
                              "\ufd4b  Temperature", "\uf3a2  Efficiency map"};
      const bool volume = panel.result.contains("magnetic3D");
      const float width = std::min(125.f, (w - 216) / (volume ? 5.f : 4.f));
      if (compact) {
        ImGui::SetNextItemWidth(std::min(220.f, w - 285));
        if (ImGui::BeginCombo("##view", scene.mode == Volume ? "3D field" : labels[scene.mode])) {
          for (auto mode : {Assembly, Field, Thermal, Map, Volume}) {
            if ((mode == Thermal && !panel.result.contains("thermal")) ||
                (mode == Volume && !volume)) continue;
            if (ImGui::Selectable(mode == Volume ? "3D field" : labels[mode],
                                  scene.mode == mode, 0, {0, 32}))
              setMode(mode);
          }
          ImGui::EndCombo();
        }
      } else {
        for (int i = 0; i < 4; ++i) {
          if (i == Thermal && !panel.result.contains("thermal")) continue;
          if (i) ImGui::SameLine(0, 4);
          if (tab(labels[i], scene.mode == i, width))
            setMode(Mode(i));
        }
        if (volume) {
          ImGui::SameLine(0, 4);
          if (tab("\uf500  3D field", scene.mode == Volume, width)) setMode(Volume);
        }
      }
      if (scene.mode == Field) {
        ImGui::SameLine();
        if (ImGui::Button(compact ? "Display" : "\ufbd1  Display")) ImGui::OpenPopup("Field display");
        if (ImGui::BeginPopup("Field display")) {
          ImGui::Text(
              "FEM   /   %d triangles",
              int(number(panel.result["stator"]["triangles"].attr("shape")[0]) +
                  number(panel.result["rotor"]["triangles"].attr("shape")[0])));
          ImGui::SetNextItemWidth(164);
          scene.dirty |= ImGui::SliderInt("Line density", &scene.density, 2, 22,
                                          "%d", ImGuiSliderFlags_AlwaysClamp);
          ImGui::SetNextItemWidth(164);
          scene.dirty |=
              ImGui::SliderFloat("Scale / peak", &scene.fieldScale, .01f, 1.5f,
                                 "%.2f", ImGuiSliderFlags_AlwaysClamp);
          if (ImGui::Button("Full peak")) {
            scene.fieldScale = 1;
            scene.dirty = true;
          }
          ImGui::SameLine();
          if (ImGui::Button("Auto range")) {
            scene.fieldScale =
                float(number(panel.result["fieldLimit"]) /
                      std::max(1.e-12, number(panel.result["peak"])));
            scene.dirty = true;
          }
          scene.dirty |=
              ImGui::Checkbox("Smooth within materials", &scene.smooth);
          ImGui::TextDisabled("Probes show raw element values.");
          auto level = nb::cast<int>(panel.project["mesh"]);
          if (level < 3 && !panel.busy() &&
              ImGui::Button("\ufaac   Refine mesh and solve")) {
            panel.project["mesh"] = level + 1;
            panel.markEdited();
            panel.session.attr("start")();
            ImGui::CloseCurrentPopup();
          }
          ImGui::EndPopup();
        }
      }
      ImGui::SameLine(w - 94);
      if (shortView) {
        if (ImGui::Button(plot.expanded ? "Motor" : "Chart", {80, 32})) {
          plot.expanded = !plot.expanded;
          showPlot = true;
        }
      } else if (ImGui::Checkbox("Chart", &showPlot)) {
        plot.expanded = false;
      }
    } else
      ImGui::TextUnformatted(
          "Equivalent circuit   /   Steady-state characteristics");
    if (progress)
      solveProgress(panel, text(panel.session.attr("message")));
    else if (previous)
      ImGui::TextColored(warningColor, "%s", solving ? "Solving · showing previous solution"
                                                    : "Inputs changed · showing previous solution");
    ImGui::End();
    return height;
  }

  float toolbar(float x, float bottom, float w, bool landscape) {
    const bool wrap = !scene.preview && (scene.mode == Field || scene.mode == Assembly) &&
                      w < 940 && !landscape;
    const bool narrow = w < 700 || (landscape && w < 940);
    const float height = wrap || (w < 700 && scene.mode == Volume) ? 90.f : 58.f;
    const float y = bottom - height;
    window("Controls", x, y, w, height);
    bool thermal = scene.mode == Thermal;
    if (ImGui::Button("\uf5f0  Fit")) {
      scene.axial = false;
      scene.fit = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("\uf309  Axial")) {
      scene.axial = scene.fit = true;
    }
    ImGui::SameLine();
    scene.dirty |= ImGui::Checkbox("Mesh", &scene.mesh);
    if (scene.preview) {
      if (number(panel.session.attr("preview").attr("page")) != 3) {
        ImGui::SameLine();
        scene.dirty |= ImGui::Checkbox("Coils", &scene.coils);
        if (w >= 740 && flag(panel.project["round_wire"])) {
          ImGui::SameLine();
          ImGui::TextDisabled("Straight strands   /   Orange outgoing   ·   Teal return");
        }
      }
      ImGui::End();
      return y;
    }
    if (scene.mode == Volume) {
      if (w >= 700) ImGui::SameLine();
      scene.dirty |= ImGui::Checkbox("Axial |Bz|", &scene.axialComponent);
      ImGui::SameLine();
      if (ImGui::Checkbox("Slice", &scene.slice)) {
        scene.dirty = scene.fit = true;
        scene.axial = scene.slice;
      }
      if (scene.slice) {
        ImGui::SameLine();
        auto v = panel.result["magnetic3D"];
        ImGui::SetNextItemWidth(-104);
        if (ImGui::SliderInt("##layer", &scene.layer, 0,
                             int(number(v["z"].attr("shape")[0])) - 2,
                             "Layer %d", ImGuiSliderFlags_AlwaysClamp))
          scene.dirty = scene.trackSlice = true;
        ImGui::SameLine();
        ImGui::Text("%.3g mm", number(v["profile"]["z_mm"][scene.layer]));
      } else {
        ImGui::SameLine();
        ImGui::TextDisabled("Cutaway   /   stack ends");
      }
    } else if (!thermal) {
      ImGui::SameLine();
      if (narrow) {
        if (ImGui::Button("\uf87c  Layers")) ImGui::OpenPopup("layers");
      }
      if (!narrow || ImGui::BeginPopup("layers")) {
        scene.dirty |= ImGui::Checkbox("Section", &scene.section);
        ImGui::SameLine();
        if (scene.mode == Assembly) {
          scene.dirty |= ImGui::Checkbox("Coils", &scene.coils);
        } else
          scene.dirty |= ImGui::Checkbox("Flux lines", &scene.contours);
        ImGui::SameLine();
        if (scene.mode == Field) {
          scene.dirty |= ImGui::Checkbox("Above knee", &scene.highlight);
          ImGui::SameLine();
        }
        if (ImGui::Button("\uf87c  Parts")) ImGui::OpenPopup("parts");
        if (ImGui::BeginPopup("parts")) {
          if (ImGui::Checkbox("Rotor", &scene.rotor)) {
            if (!scene.rotor) scene.stator = true;
            scene.dirty = true;
          }
          if (ImGui::Checkbox("Stator", &scene.stator)) {
            if (!scene.stator) scene.rotor = true;
            scene.dirty = true;
          }
          ImGui::BeginDisabled(scene.section || ruler.active);
          if (ImGui::SliderFloat("Separation", &scene.explode, 0, 1, "%.2f",
                                 ImGuiSliderFlags_AlwaysClamp))
            scene.dirty = scene.fit = true;
          ImGui::EndDisabled();
          if (ruler.active && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("Turn off the ruler to separate the parts.");
          ImGui::EndPopup();
        }
        if (narrow) ImGui::EndPopup();
      }
      if (!wrap) ImGui::SameLine();
      if (ImGui::Button(playing ? "Pause" : "\ufa9e  Play", {69, 0})) {
        playing = !playing;
        ruler.active = false;
        ruler.clear(panel.session);
      }
      const int count =
          int(nb::len(nb::cast<nb::list>(panel.result["frames"])));
      ImGui::SameLine();
      bool moved = false;
      if (ImGui::ArrowButton("##previousAngle", ImGuiDir_Left)) {
        scene.frame = (scene.frame + count - 1) % count;
        moved = true;
      }
      ImGui::SameLine();
      ImGui::SetNextItemWidth(-126);
      moved |= ImGui::SliderInt("##frame", &scene.frame, 0, count - 1, "%d",
                                ImGuiSliderFlags_AlwaysClamp);
      ImGui::SameLine();
      if (ImGui::ArrowButton("##nextAngle", ImGuiDir_Right)) {
        scene.frame = (scene.frame + 1) % count;
        moved = true;
      }
      if (moved) {
        playing = false;
        scene.dirty = true;
      }
      ImGui::SameLine();
      ImGui::Text(
          "%.4f°",
          number(panel.result["frames"][scene.frame]["angle"]) * 57.29578);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Mechanical angle   /   step %.5g°\n"
                          "Use Step in an electrical chart to refine the solve.",
                          2. * number(panel.result["frames"][0]["angle"]) * 57.29578 *
                              number(panel.session.attr("solved")["samples"]) / count);
    } else {
      ImGui::SameLine();
      ImGui::TextDisabled(narrow ? "Stator surface" : "Final stator surface · one slot pitch");
    }
    ImGui::End();
    return y;
  }

  void projectionButton(bool parallel, const char* name, const char* help) {
    const bool active = scene.orthographic == parallel;
    const auto at = ImGui::GetCursorScreenPos();
    const bool hover = ImGui::IsMouseHoveringRect(at, {at.x + 36, at.y + 36});
    ImGui::PushStyleVar(ImGuiStyleVar_Alpha, hover ? 1.f : .5f);
    ImGui::PushStyleColor(ImGuiCol_Button, active ? pink : ImVec4(.15f, .15f, .172f, 1));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                          active ? pink : ImVec4(pink.x, pink.y, pink.z, .55f));
    ImGui::PushID(name);
    if (ImGui::Button("##projection", {36, 36}) && !active) {
      scene.orthographic = parallel;
      panel.session.attr("orthographic") = parallel;
    }
    ImGui::PopID();
    auto* draw = ImGui::GetWindowDrawList();
    const auto color = ImGui::GetColorU32(ImGuiCol_Text);
    const float side = parallel ? 14.f : 8.f;
    const ImVec2 front(at.x + 8, at.y + (parallel ? 14 : 12));
    const ImVec2 back(at.x + 28 - side, at.y + (parallel ? 8 : 9));
    draw->AddRect(front, {front.x + 14, front.y + 14}, color, 1, 0, 1.6f);
    draw->AddLine(front, back, color, 1.6f);
    draw->AddLine(back, {back.x + side, back.y}, color, 1.6f);
    draw->AddLine({front.x + 14, front.y}, {back.x + side, back.y}, color, 1.6f);
    draw->AddLine({back.x + side, back.y}, {back.x + side, back.y + side}, color, 1.6f);
    draw->AddLine({front.x + 14, front.y + 14}, {back.x + side, back.y + side}, color, 1.6f);
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar();
    if (ImGui::IsItemHovered()) {
      ImGui::BeginTooltip();
      ImGui::TextUnformatted(name);
      ImGui::PushTextWrapPos(ImGui::GetFontSize() * 22.f);
      ImGui::TextDisabled("%s", help);
      ImGui::PopTextWrapPos();
      ImGui::EndTooltip();
    }
  }

  void projectionTools(float center, float bottom) {
    ImGui::SetNextWindowPos({center, bottom - 12}, ImGuiCond_Always, {.5f, 1.f});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {4, 0});
    ImGui::Begin("Projection", nullptr, ImGuiWindowFlags_NoDecoration |
                 ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_AlwaysAutoResize |
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                 ImGuiWindowFlags_NoFocusOnAppearing);
    ImGui::PopStyleVar();
    projectionButton(false, "Perspective", "Nearer parts appear larger. Use this view to inspect depth and assembly.");
    ImGui::SameLine();
    projectionButton(true, "Orthographic", "Parallel edges stay parallel. Use Axial to compare slot widths and clearances.");
    ImGui::End();
  }

  void rulerTools(float right, float bottom) {
    const float width = ruler.active && ruler.count ? 145.f : 82.f;
    ImGui::SetNextWindowPos({right - 12 - width, bottom - 48});
    ImGui::SetNextWindowSize({width, 36});
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {0, 0});
    ImGui::Begin("Measure", nullptr, ImGuiWindowFlags_NoDecoration |
                 ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove |
                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing);
    ImGui::PopStyleVar();
    if (ruler.active && ruler.count) {
      if (ImGui::Button("Clear", {56, 36})) ruler.clear(panel.session);
      ImGui::SameLine();
    }
    ImGui::PushStyleColor(ImGuiCol_Button, ruler.active ? pink : ImGui::GetStyleColorVec4(ImGuiCol_Button));
    if (ImGui::Button("\ufb75  Ruler", {82, 36}) ||
        (ruler.active && ImGui::IsKeyPressed(ImGuiKey_Escape))) {
      ruler.active = !ruler.active;
      ruler.clear(panel.session);
      playing = false;
      if (scene.explode != 0) {
        scene.explode = 0;
        scene.dirty = scene.fit = true;
      }
    }
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) {
      ImGui::BeginTooltip();
      ImGui::PushTextWrapPos(ImGui::GetFontSize() * 19.f);
      ImGui::TextUnformatted("Pick A and B for distance in mm, then C for the 3D angle at B. "
                             "Right-click or press Esc to exit. Right-drag to pan.");
      ImGui::PopTextWrapPos();
      ImGui::EndTooltip();
    }
    ImGui::End();
  }

  void viewport(float x, float y, float w, float h, bool compact, bool landscape) {
    if (scene.dirty) ruler.clear(panel.session);
    scene.update(panel.session, viewer);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {0, 0});
    window("Motor", x, y, w, h);
    ExampleApp::Viewport vp;
    vp.origin = ImGui::GetCursorScreenPos();
    vp.size = {w, h};
    ImGui::Dummy(vp.size);
    vp.hovered = ImGui::IsItemHovered();
    auto& io = ImGui::GetIO();
    vp.width = std::max(1, int(w * io.DisplayFramebufferScale.x));
    vp.height = std::max(1, int(h * io.DisplayFramebufferScale.y));
    vp.x = (io.MousePos.x - x) * io.DisplayFramebufferScale.x;
    vp.y = (io.MousePos.y - y) * io.DisplayFramebufferScale.y;
    auto& cam = viewer.getCamera();
    scene.camera(cam, vp, landscape);
    auto* draw = ImGui::GetWindowDrawList();
    app.endViewport(viewer, vp, false, false);
    projectionTools(x + (landscape ? w - 58 : .5f * w), y + h);
    rulerTools(x + w - (landscape ? 100 : 0), y + h);
    const auto transform = cam.getProjectionMatrix() * cam.getViewMatrix();
    if (ruler.active) {
      const auto hit = ruler.count >= 2 && !ImGui::IsMouseReleased(0)
                           ? Scene::Hit{} : scene.pick(transform, vp);
      ruler.draw(draw, vp, transform, hit, scene.scale, panel.session);
      return;
    }
    scene.probe(scene.pick(transform, vp), panel.result, panel.session);
    if (scene.preview ||
        ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId |
                                        ImGuiPopupFlags_AnyPopupLevel))
      return;
    auto* d = ImGui::GetForegroundDrawList();
    auto r = panel.result;
    auto p = panel.session.attr("solved");
    const bool thermal = scene.mode == Thermal;
    if (compact || h < 340) {
      char summary[100];
      std::snprintf(summary, sizeof(summary), "%.0fS / %.0fP    %.3f N·m",
                    number(p["slots"]),
                    number(p["poles"]), number(r["torque"]));
      const auto color = IM_COL32(34, 39, 53, 255);
      if (scene.mode == Assembly || w >= 600)
        d->AddText({x + 12, y + 10}, color, summary);
      if (scene.mode != Assembly) {
        const bool volume = scene.mode == Volume;
        auto v = volume ? r["magnetic3D"] : r;
        const double low = thermal ? number(r["thermal"]["temperature"].attr("min")()) : 0.;
        const double high = thermal ? number(r["thermal"]["temperature"].attr("max")())
                            : volume ? number(v[scene.axialComponent ? "axialScale" : "scale"])
                                     : number(r["peak"]) * scene.fieldScale;
        const float left = x + w - 218;
        if (scene.mode == Field && scene.highlight) {
          d->AddText({left, y + 10}, color, "Red = steel above knee");
        } else {
          char range[80];
          std::snprintf(range, sizeof(range), "%s    %.3g to %.3g %s",
                        thermal ? "Surface" : volume && scene.axialComponent ? "|Bz|" : "Flux",
                        low, high, thermal ? "°C" : "T");
          d->AddText({left, y + 6}, color, range);
          for (int i = 0; i < 200; ++i)
            d->AddRectFilled({left + i, y + 25}, {left + i + 1, y + 32}, ramp(i / 199.f));
        }
      }
      return;
    }
    const float offset = panel.changed ? 22.f : 0.f;
    d->AddRectFilled({x + 15, y + 15}, {x + 245, y + 103 + offset},
                     IM_COL32(26, 29, 37, 238), 7);
    if (panel.changed)
      d->AddText({x + 28, y + 28}, ImGui::GetColorU32(warningColor),
                 "Previous solution");
    char labelText[256];
    if (scene.mode == Volume) {
      auto v = r["magnetic3D"];
      std::snprintf(labelText, sizeof(labelText),
                    "3D field   /   %.0f cells\n%.2f electrical degrees\n%s steel",
                    number(v["cells"]), number(v["degrees"]), text(v["steelModel"]).c_str());
      legend(d, {x + w - 218, y + 15}, scene.axialComponent ? "|Bz| (T) · clipped" : "Flux (T) · clipped",
             0, number(v[scene.axialComponent ? "axialScale" : "scale"]));
    } else if (thermal) {
      auto t = r["thermal"];
      std::snprintf(labelText, sizeof(labelText),
                    "3D thermal FEM\n%.0f tetrahedra\nPeak stator     %.2f °C",
                    number(t["tetrahedra"]), number(t["peak"]));
      legend(d, {x + w - 218, y + 15}, "Temperature (°C)",
             number(t["temperature"].attr("min")()),
             number(t["temperature"].attr("max")()));
    } else {
      std::snprintf(labelText, sizeof(labelText),
                    "%.0f slots   /   %.0f poles   /   %.0f rpm\n%.3f N·m    "
                    "%.1f W    %.1f %%\n%s   ·   %.0f steps",
                    number(p["slots"]), number(p["poles"]), number(p["rpm"]),
                    number(r["torque"]), number(r["shaft"]),
                    number(r["efficiency"]),
                    flag(p["nonlinear"]) ? "Nonlinear steel" : "Linear steel",
                    number(p["samples"]));
      if (scene.mode == Field && scene.highlight)
        d->AddText({x + w - 231, y + 24}, IM_COL32(151, 28, 56, 255),
                   "Red = steel above knee");
      else if (scene.mode == Field)
        legend(d, {x + w - 218, y + 15},
               scene.fieldScale < 1 ? "Flux (T)   /   clipped"
                                    : "Flux density (T)",
               0, number(r["peak"]) * scene.fieldScale);
    }
    d->AddText({x + 28, y + 32 + offset}, IM_COL32_WHITE, labelText);
    d->AddText({x + 16, y + h - 29}, IM_COL32(69, 78, 92, 255),
               w < 940 ? "Drag to orbit  ·  Right drag to pan  ·  Scroll zooms"
                       : "Drag to orbit    ·    Right drag to pan    ·    Wheel to zoom");
  }

  void draw() {
    panel.sync(scene, plot);
    if (scene.preview != panel.previewing()) {
      scene.preview = panel.previewing();
      plot.expanded = false;
      scene.coils = true;
      scene.dirty = scene.fit = true;
      scene.mode =
          scene.preview || panel.result.contains("frames") ? Assembly : Curves;
      scene.frame = 0;
      playing = scene.axial = scene.section = false;
    }
    if (playing && scene.mode <= Field && ImGui::GetTime() >= next) {
      next = ImGui::GetTime() + .07;
      scene.frame = (scene.frame + 1) %
                    int(nb::len(nb::cast<nb::list>(panel.result["frames"])));
      scene.dirty = true;
    }
    auto size = ImGui::GetIO().DisplaySize;
    const bool compact = size.x < 1110 || size.y < 640;
    const bool shortView = size.y < 610;
    const float x = compact ? 0.f : 367.f, w = size.x - x, h = size.y;
    if (!compact) inspector = false;
    const bool editing = inspector;
    if (!compact || editing)
      sidebar(panel, scene, editing ? w : x, h, editing ? &inspector : nullptr);
    if (panel.refreshWires) {
      scene.dirty = true;
      panel.refreshWires = false;
    }
    if (editing || scene.preview != panel.previewing()) return;
    const float top = header(x, w, compact, shortView);
    const bool circuit = scene.mode == Curves;
    const bool full = circuit || (showPlot && plot.expanded && !scene.preview);
    const float minimumView = scene.mode == Map ? 320.f : 264.f;
    const float chart = scene.preview ? 0
                        : full        ? h - top
                        : shortView   ? 0
                        : showPlot && plot.fraction > 0
                            ? std::clamp(h * plot.fraction, 158.f, h - top - minimumView)
                        : showPlot    ? std::clamp(h * .225f, 165.f, 270.f)
                                      : 0;
    if (!full && scene.mode == Map) {
      window("Map", x, top, w, h - top - chart);
      efficiencyMap(panel.result);
      ImGui::End();
    } else if (!full) {
      const bool landscape = shortView && w >= 700;
      const float controlsY = toolbar(x, h - chart, w, landscape);
      viewport(x, top, w, controlsY - top, compact, landscape);
    }
    if (chart > 0) {
      window("Chart", x, h - chart, w, chart);
      int index =
          circuit ? 0
                  : int(number(panel.result["frames"][scene.frame]["index"]));
      const int samples = circuit ? 0 : int(number(panel.session.attr("solved")["samples"]));
      const int retained = circuit ? 0 : int(nb::len(nb::cast<nb::list>(panel.result["frames"])));
      plot.draw(panel.session, scene.frame, index, samples, retained, panel.busy());
      if (plot.selected >= 0 && retained) {
        const int target = std::min(retained - 1, int(std::round(double(plot.selected) * retained / samples)));
        scene.dirty |= target != scene.frame;
        scene.frame = target;
        playing = false;
      }
      if (plot.solveSamples && (plot.solveSamples != samples ||
                                plot.solveSamples != int(number(panel.project["samples"])))) {
        playing = false;
        panel.project["samples"] = plot.solveSamples;
        panel.markEdited();
        panel.session.attr("start")();
      }
      ImGui::End();
    }
  }
};

void run(nb::object session, const std::string& font, const std::string& mode,
         int frames, const std::string& capture) {
  ExampleApp app;
  if (!app.init("RaiSim Motor Workbench", 1500, 940, capture.empty()))
    throw std::runtime_error(SDL_GetError());
  struct Cleanup {
    ExampleApp& app;
    ~Cleanup() { app.shutdown(); }
  } cleanup{app};
#ifndef __EMSCRIPTEN__
  SDL_SetWindowMinimumSize(app.window, 1110, 670);
#endif
  theme(font);
  Workbench bench(app, session, mode);
  int rendered = 0;
  while (!app.quit) {
#ifdef __EMSCRIPTEN__
    const int cssWidth = EM_ASM_INT({ return Module.canvas.clientWidth; });
    const int cssHeight = EM_ASM_INT({ return Module.canvas.clientHeight; });
    if (cssWidth > 0 && cssHeight > 0) {
      const float scale = std::max({1.f, 440.f / cssWidth, 400.f / cssHeight});
      const int width = int(std::round(cssWidth * scale));
      const int height = int(std::round(cssHeight * scale));
      int w, h;
      SDL_GetWindowSize(app.window, &w, &h);
      if (width != w || height != h) SDL_SetWindowSize(app.window, width, height);
    }
#endif
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      ImGui_ImplSDL2_ProcessEvent(&e);
      if (e.type == SDL_QUIT || (e.type == SDL_WINDOWEVENT &&
                                 e.window.event == SDL_WINDOWEVENT_CLOSE))
        app.quit = true;
      if (e.type == SDL_DROPFILE) {
        std::string path = e.drop.file ? e.drop.file : "";
        SDL_free(e.drop.file);
        if (!bench.panel.busy() && !bench.panel.previewing()) {
          session.attr("file")("Open", path);
        }
      }
    }
    if (app.quit) break;
    app.beginFrame();
    bench.draw();
    ++rendered;
#ifdef __EMSCRIPTEN__
    app.endFrame();
#else
    const bool finalCapture = rendered == frames && !capture.empty();
    if (finalCapture || !bench.panel.snapshot.empty()) {
      ImGui::Render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      auto file =
          raisim::pathFromUtf8(finalCapture ? capture : bench.panel.snapshot);
      bool saved = raisin::example::saveWindowPng(app.window, file);
      if (finalCapture && !saved)
        throw std::runtime_error("Unable to save motor screenshot");
      if (!finalCapture)
        session.attr("message") =
            saved ? "Screenshot saved" : "Unable to save screenshot";
      bench.panel.snapshot.clear();
      SDL_GL_SwapWindow(app.window);
    } else
      app.endFrame();
    if (rendered == frames) break;
    if (PyErr_CheckSignals() != 0) throw nb::python_error();
#endif
  }
}
}  // namespace
}  // namespace motor
#ifdef __EMSCRIPTEN__
int runMotorWorkbench() {
  motor::run(motor::browser::object::take(1), "/examples/rsc/fonts/roboto/Roboto-Medium.ttf",
             "assembly", 0, "");
  return 0;
}
#else
NB_MODULE(rayrai_motor_workbench, m) { m.def("run", &motor::run); }
#endif
