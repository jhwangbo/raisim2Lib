#pragma once

#include "Scene.hpp"

namespace motor {
constexpr ImVec4 pink{.97f, .22f, .53f, 1};
constexpr ImVec4 muted{.65f, .68f, .73f, 1};
constexpr ImVec4 bright{.94f, .95f, .98f, 1};
constexpr ImU32 series[] = {IM_COL32(76, 215, 226, 255),
                            IM_COL32(255, 107, 146, 255),
                            IM_COL32(252, 192, 86, 255)};

inline void label(ImDrawList* d, float x, float y, double v,
                  float align = .5f) {
  char s[32];
  std::snprintf(s, sizeof(s), "%.4g", v);
  d->AddText({x - align * ImGui::CalcTextSize(s).x, y},
             ImGui::GetColorU32(muted), s);
}

inline bool combo(const char* id, const Strings& options, std::string& value,
                  float width) {
  ImGui::SetNextItemWidth(width);
  bool changed = false;
  if (ImGui::BeginCombo(id, value.c_str())) {
    for (const auto& option : options) {
      if (ImGui::Selectable(option.c_str(), option == value)) {
        value = option;
        changed = true;
      }
    }
    ImGui::EndCombo();
  }
  return changed;
}

struct Plot {
  std::string name, unit, axis;
  Strings names, labels;
  Samples values;
  bool cycle = false;
  bool expanded = false;
  float fraction = 0.f;
  int selected = -1;
  int solveSamples = 0;
  int last = -1;

  void load(nb::object session, int frame) {
    const auto chart = session.attr("plot")(name, frame);
    unit = text(chart[0]);
    axis = text(chart[1]);
    labels = nb::cast<Strings>(chart[2]);
    values = nb::cast<Samples>(chart[3]);
    cycle = flag(chart[4]);
    last = frame;
  }

  void splitter() {
    const float width = ImGui::GetWindowWidth();
    if (!expanded) {
      const auto cursor = ImGui::GetCursorPos();
      ImGui::SetCursorPos({0, 0});
      ImGui::InvisibleButton("##resizePlot", {width, 11});
      const bool hover = ImGui::IsItemHovered() || ImGui::IsItemActive();
      const auto p = ImGui::GetItemRectMin();
      ImGui::GetWindowDrawList()->AddRectFilled(
          {p.x + width / 2 - 32, p.y + 3}, {p.x + width / 2 + 32, p.y + 7},
          ImGui::GetColorU32(hover ? pink : muted), 2);
      if (hover) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
      if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
        const float h = ImGui::GetIO().DisplaySize.y;
        fraction = std::clamp(h - ImGui::GetIO().MousePos.y + 5, 158.f, h - 320) / h;
      }
      if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
        fraction = 0;
      ImGui::SetCursorPos(cursor);
    }
  }

  void controls(int samples, int retained, bool busy) {
    const float width = ImGui::GetWindowWidth();
    if (cycle) {
      ImGui::SameLine(width - 224);
      char step[48];
      std::snprintf(step, sizeof(step), "Step %.4g° el", 360. / samples);
      ImGui::BeginDisabled(busy);
      ImGui::SetNextItemWidth(108);
      if (ImGui::BeginCombo("##angleStep", step)) {
        ImGui::TextDisabled("Solve at electrical step");
        for (int n : {720, 360, 180, 120, 90, 72, 36}) {
          char item[64];
          std::snprintf(item, sizeof(item), "%.4g°    /    %d samples", 360. / n, n);
          if (ImGui::Selectable(item, samples == n)) solveSamples = n;
        }
        ImGui::EndCombo();
      }
      ImGui::EndDisabled();
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Electrical angle between solved samples. Selecting a step solves current inputs.\n"
                          "%d samples per cycle, %d stored field positions.", samples, retained);
    }
    ImGui::SameLine(width - 110);
    if (ImGui::Button(expanded ? "Restore" : "Expand", {96, 0})) expanded = !expanded;
    if (expanded && ImGui::IsKeyPressed(ImGuiKey_Escape)) expanded = false;
  }

  void draw(nb::object session, int frame, int index, int samples, int retained, bool busy) {
    selected = -1;
    solveSamples = 0;
    const bool compact = ImGui::GetWindowWidth() < 740;
    if (samples) splitter();
    if (combo("##plot", names, name, ImGui::GetWindowWidth() < 900 ? 150.f : 190.f) || last < 0 ||
        (name == "Air gap" && last != frame))
      load(session, frame);
    if (compact && samples) controls(samples, retained, busy);
    if (!compact) ImGui::SameLine();
    ImGui::TextDisabled("%s", unit.c_str());
    for (size_t i = 0; i < labels.size(); ++i) {
      ImGui::SameLine(0, 12.f);
      ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(series[i]), "%s",
                         labels[i].c_str());
    }
    const float axisX = ImGui::GetWindowWidth() - ImGui::CalcTextSize(axis.c_str()).x -
                        (samples ? (cycle ? 245 : 130) : 26);
    if (!compact && ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x + 16 < axisX) {
      ImGui::SameLine(axisX);
      ImGui::TextDisabled("%s", axis.c_str());
    }
    if (samples && !compact) controls(samples, retained, busy);
    const auto& x = values[0];
    const auto size = ImGui::GetContentRegionAvail();
    if (size.y < 64 || size.x <= 100 || x.empty()) return;
    auto* d = ImGui::GetWindowDrawList();
    const auto p = ImGui::GetCursorScreenPos();
    float left = p.x + 64, right = p.x + size.x - 24, top = p.y + 12,
          bottom = p.y + size.y - 23;
    double low = 1e100, high = -1e100;
    for (size_t k = 1; k < values.size(); ++k)
      for (double v : values[k])
        if (std::isfinite(v)) {
          low = std::min(low, v);
          high = std::max(high, v);
        }
    if (low > high) {
      ImGui::TextDisabled("No feasible samples");
      return;
    }
    if (low == high) {
      low -= .5;
      high += .5;
    }
    if (name == "EMF spectrum") low = 0;
    const double start = cycle ? 0. : x.front();
    const double span = cycle ? 360. : x.back() - start;
    const float bar = std::clamp(.75f * (right - left) / float(x.size()), 1.f, 5.f);
    auto px = [&](double a) {
      return left +
             (right - left) *
                 float((a - start) / std::max(1e-15, span));
    };
    auto py = [&](double b) {
      return bottom - (bottom - top) * float((b - low) / (high - low));
    };
    const int intervals = std::clamp(int((bottom - top) / 40), 3, 12);
    for (int i = 0; i <= intervals; i++) {
      double value = low + (high - low) * i / intervals;
      float y = py(value);
      d->AddLine({left, y}, {right, y}, IM_COL32(64, 68, 79, 180));
      label(d, left - 10, y - 8, value, 1);
    }
    for (int i = 0; i <= 6; i++) {
      double value = start + span * i / 6;
      label(d, px(value), bottom + 5, value);
    }
    for (size_t k = 1; k < values.size(); ++k) {
      const auto& v = values[k];
      for (size_t j = 0; j < v.size(); ++j) {
        if (!std::isfinite(v[j])) continue;
        if (name == "EMF spectrum")
          d->AddLine({px(x[j]), bottom}, {px(x[j]), py(v[j])}, series[k - 1],
                     bar);
        else if (j && std::isfinite(v[j - 1]))
          d->AddLine({px(x[j - 1]), py(v[j - 1])}, {px(x[j]), py(v[j])},
                     series[k - 1], 2.f);
      }
    }
    ImGui::InvisibleButton("##chart", size);
    const bool hover = ImGui::IsItemHovered() || ImGui::IsItemActive();
    if (!hover && !cycle) return;
    size_t j = index;
    if (hover) {
      double a = start + span * (ImGui::GetIO().MousePos.x - left) / (right - left);
      auto it = std::lower_bound(x.begin(), x.end(), a);
      j = std::min(size_t(it - x.begin()), x.size() - 1);
      if (j && a - x[j - 1] < x[j] - a) --j;
      if (cycle && ImGui::IsItemActive()) selected = int(j);
      ImGui::BeginTooltip();
      ImGui::Text("%s  %.6g", axis.c_str(), x[j]);
    }
    d->AddLine({px(x[j]), top}, {px(x[j]), bottom},
               IM_COL32(235, 239, 250, 130));
    for (size_t k = 1; k < values.size(); ++k) {
      const double v = values[k][j];
      if (!std::isfinite(v)) continue;
      d->AddCircleFilled({px(x[j]), py(v)}, 4, series[k - 1]);
      if (hover)
        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(series[k - 1]),
                           "%s  %.4g %s", labels[k - 1].c_str(), v,
                           unit.c_str());
    }
    if (hover) ImGui::EndTooltip();
  }
};

inline ImU32 ramp(float t) {
  static const ImVec4 colors[] = {{.1, .16, .44, 1},  {.14, .46, .9, 1},
                                  {.08, .79, .9, 1},  {.16, .86, .68, 1},
                                  {.97, .92, .25, 1}, {1, .54, .16, 1},
                                  {.93, .1, .25, 1}};
  float u = std::clamp(t, 0.f, 1.f) * 6;
  int i = std::min(int(u), 5);
  ImVec4 a = colors[i], b = colors[i + 1];
  float w = u - i;
  return ImGui::GetColorU32(
      {a.x + w * (b.x - a.x), a.y + w * (b.y - a.y), a.z + w * (b.z - a.z), 1});
}

inline void legend(ImDrawList* d, ImVec2 p, const char* caption, double low,
                   double high) {
  d->AddRectFilled(p, {p.x + 203, p.y + 81}, IM_COL32(26, 29, 37, 238), 7);
  d->AddText({p.x + 13, p.y + 9}, IM_COL32_WHITE, caption);
  for (int i = 0; i < 177; ++i)
    d->AddRectFilled({p.x + 13 + i, p.y + 34}, {p.x + 14 + i, p.y + 44},
                     ramp(i / 176.f));
  label(d, p.x + 13, p.y + 51, low, 0);
  label(d, p.x + 190, p.y + 51, high, 1);
}

inline void efficiencyMap(nb::dict r) {
  auto* d = ImGui::GetWindowDrawList();
  const auto pos = ImGui::GetCursorScreenPos(),
             size = ImGui::GetContentRegionAvail();
  const float left = pos.x + 86, top = pos.y + 118, width = size.x - 154,
              height = size.y - 186;
  if (width < 100 || height < 40) return;
  auto map = nb::cast<nb::list>(r["map"]);
  auto speed = nb::cast<std::vector<double>>(r["speed"]);
  double amps = number(r["amps"]);
  const int nx = int(nb::len(map)),
            ny = int(nb::len(nb::cast<nb::list>(map[0])));
  legend(d, {pos.x + size.x - 239, pos.y + 20}, "Efficiency (%)", 0, 100);
  if (size.x >= 600) {
    d->AddText({left, pos.y + 30}, IM_COL32_WHITE, "Efficiency map");
    d->AddText({left, pos.y + 56}, ImGui::GetColorU32(muted),
               "Grey cells exceed the DC bus voltage");
  } else {
    d->AddText({pos.x, pos.y + 38}, IM_COL32_WHITE, "Grey = above bus voltage");
  }
  d->AddText({left, pos.y + 88}, IM_COL32_WHITE, "Phase peak (A)");
  d->AddText({left + width * .5f - 33, top + height + 40}, IM_COL32_WHITE,
             "Speed (rpm)");
  for (int i = 0; i <= 5; ++i) {
    label(d, left + width * i / 5, top + height + 11, speed.back() * i / 5);
    label(d, left - 10, top + height * (1 - i * .2f) - 7, amps * i / 5, 1);
  }
  for (int i = 0; i < nx; ++i)
    for (int j = 0; j < ny; ++j) {
      auto v = map[i][j];
      ImVec2 a{left + width * i / nx, top + height * (ny - j - 1) / ny},
          b{left + width * (i + 1) / nx, top + height * (ny - j) / ny};
      d->AddRectFilled(a, b,
                       v.is_none() ? IM_COL32(67, 70, 78, 255)
                                   : ramp(float(number(v) * .01)));
      if (ImGui::IsMouseHoveringRect(a, b)) {
        d->AddRect(a, b, IM_COL32_WHITE);
        ImGui::BeginTooltip();
        ImGui::Text("%.1f rpm   %.3g A", speed[i], amps * j / (ny - 1));
        if (v.is_none())
          ImGui::TextUnformatted("Voltage limited");
        else
          ImGui::Text("%.2f %%", number(v));
        ImGui::EndTooltip();
      }
    }
}
}  // namespace motor
