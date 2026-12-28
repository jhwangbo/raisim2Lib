#pragma once

#ifdef __EMSCRIPTEN__
#include "../web/Bindings.hpp"
#else
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#endif

#include <array>
#include <glm/gtc/matrix_inverse.hpp>
#include <numeric>

#include "rayrai/example_common.hpp"

namespace motor {
using Strings = std::vector<std::string>;
using Samples = std::vector<std::vector<double>>;
#ifdef __EMSCRIPTEN__
namespace nb = browser;
using Array = browser::Array;
#else
namespace nb = nanobind;
inline nb::dict dictionaryItems(nb::dict d) { return d; }
using Array =
    nb::ndarray<const float, nb::ndim<2>, nb::c_contig, nb::device::cpu>;
#endif

inline double number(nb::handle x) { return nb::cast<double>(x); }
inline std::string text(nb::handle x) { return nb::cast<std::string>(x); }
inline bool flag(nb::handle x) { return nb::cast<bool>(x); }

struct Surface {
  std::shared_ptr<raisin::Visuals> visual;
  std::shared_ptr<OpenGLMesh> geometry;
  bool unlit = false;
  glm::vec4 tint{1.f};

  void upload(raisin::RayraiWindow& viewer, const char* name, const Array& data,
              float scale, bool lines, bool scalar, const glm::vec4& color) {
    const size_t count = data.shape(0);
    if (data.shape(1) != (lines ? 3 : 11) || count % (lines ? 2 : 3))
      throw std::runtime_error("Invalid Rayrai motor surface");
    if (visual &&
        (geometry->vertices.size() != count || color != tint || unlit != scalar)) {
      viewer.removeVisualObject(name);
      visual.reset();
      geometry.reset();
    }
    if (!count) return;
    std::vector<Vertex> fresh;
    auto& vertices = geometry ? geometry->vertices : fresh;
    vertices.resize(count);
    tint = color;
    unlit = scalar;
    for (size_t i = 0; i < count; ++i) {
      auto& v = vertices[i];
      const float* p = data.data() + i * data.shape(1);
      v.Position = scale * glm::vec3(p[0], p[1], p[2]);
      if (!lines) {
        v.Normal = {p[3], p[4], p[5]};
        v.Tangent = glm::vec4(0.f);
        v.Color = {p[6], p[7], p[8], 1.f};
      }
    }
    if (visual) {
      if (!visual->updateSingleMeshVertices(vertices))
        throw std::runtime_error("Cannot update motor mesh");
      return;
    }
    std::vector<unsigned> indices(count);
    std::iota(indices.begin(), indices.end(), 0u);
    using Topology = OpenGLMesh::PrimitiveTopology;
    geometry = std::make_shared<OpenGLMesh>(
        std::move(fresh), std::move(indices), std::vector<Texture>{}, color,
        lines ? Topology::Lines : Topology::Triangles);
    auto meshes = std::make_shared<std::vector<std::shared_ptr<OpenGLMesh>>>();
    meshes->push_back(geometry);
    visual = viewer.addVisualCustomMesh(name, meshes, color, false);
    visual->setDetectable(false);
    visual->setUseMeshColor(!lines);
    raisin::Material mat;
    mat.useVertexColorAsAlbedo = !lines;
    mat.roughnessFactor = .32f;
    mat.doubleSided = true;
    mat.unlit = lines || scalar;
    visual->setMaterialOverride(mat);
    if (lines)
      visual->setShadowCastingMode(raisin::Visuals::ShadowCastingMode::Off);
  }
};

enum Mode { Assembly, Field, Thermal, Map, Curves, Volume };

struct Scene {
  Surface solid, lines;
  Array data;
  Mode mode = Assembly;
  bool mesh = false, contours = true, section = false, stator = true,
       rotor = true, coils = true;
  bool dirty = true, fit = true, axial = false, smooth = true;
  bool highlight = false, axialComponent = false, slice = false, trackSlice = false;
  int density = 8, layer = 0;
  float fieldScale = .85f;
  bool preview = false;
  float explode = 0;
  int frame = 0;
  glm::vec3 center{}, shift{};
  float radius = 1, viewDistance = 1, scale = 1;
  bool orthographic = false, autoFit = true;
  ImVec2 fittedSize{};

  void update(nb::object session, raisin::RayraiWindow& viewer) {
    if (!dirty) return;
    const auto buffers =
        session.attr(preview ? "preview" : "scene")
            .attr("buffers")(int(mode), frame, explode, mesh, contours, section,
                             rotor, stator, coils, smooth, density, fieldScale,
                             highlight, layer, slice, axialComponent);
#ifdef __EMSCRIPTEN__
    data.assign(buffers[0]);
#else
    data = nb::cast<Array>(buffers[0]);
#endif
    auto solution = session.attr("result");
    scale =
        preview
            ? float(number(session.attr("preview").attr("scale")))
            : float(1. /
                    std::max({number(solution["rotor"]["edge"]),
                              number(solution["stator"]["edge"]),
                              number(solution["statorStack"]) * .5,
                              number(solution["rotorStack"]) * .5}));
    solid.upload(viewer, "machine", data, scale, false, mode == Field || mode == Volume,
                 glm::vec4(1));
    const bool contour = !mesh && mode == Field;
    lines.upload(viewer, "edges", nb::cast<Array>(buffers[1]), scale, true,
                 false,
                 contour ? glm::vec4(.025f, .038f, .065f, 1.f)
                         : glm::vec4(.027f, .037f, .056f, 1.f));
    dirty = false;
    if (!solid.geometry) {
      shift = glm::vec3(0.f);
      return;
    }
    const auto& vertices = solid.geometry->vertices;
    glm::vec3 low(1e9f), high(-1e9f);
    for (const auto& v : vertices) {
      low = glm::min(low, v.Position);
      high = glm::max(high, v.Position);
    }
    auto next = (low + high) * .5f;
    shift = next - center;
    center = next;
    radius = 0;
    for (const auto& v : vertices)
      radius = std::max(radius, glm::distance(v.Position, center));
  }

  void camera(raisin::Camera& cam, const ExampleApp::Viewport& vp, bool landscape) {
    using Projection = raisin::Camera::ProjectionMode;
    const auto projection = orthographic ? Projection::ORTHOGRAPHIC : Projection::PERSPECTIVE;
    const auto& io = ImGui::GetIO();
    const float wheel = vp.hovered ? io.MouseWheel : 0.f;
    const bool resize = autoFit && (fittedSize.x != vp.size.x || fittedSize.y != vp.size.y);
    const bool reposition = fit || resize || wheel != 0 || projection != cam.getProjectionMode();
    cam.setProjectionMode(projection);
    if (trackSlice && !fit && mode == Volume && slice) {
      cam.target += shift;
    }
    trackSlice = false;
    if (fit) {
      cam.releaseTarget();
      cam.setMinimumOrbitDistance(radius * .02f);
      cam.target = center;
      cam.zoom = 36.f;
      autoFit = true;
      const auto eye = glm::normalize(axial ? glm::vec3(0, -.0001f, 1.f)
                                            : glm::vec3(.51f, -.82f, 1.25f));
      cam.yaw = glm::degrees(std::atan2(-eye.y, -eye.x));
      cam.pitch = -glm::degrees(std::asin(eye.z));
      if (axial) cam.pitch = -89.99f;
      cam.setCameraFixedTarget(true);
      cam.update(false);
    }
    if (reposition) {
      const float tangent = std::tan(.5f * glm::radians(cam.zoom));
      if (fit || resize) {
        fittedSize = vp.size;
        const float clearHeight = landscape ? vp.size.y : std::max(vp.size.y - 100.f, vp.size.y * .55f);
        viewDistance = radius * std::max({3.71f, 3.71f * vp.size.y / vp.size.x,
                                          vp.size.y / (clearHeight * tangent)});
      }
      fit = false;
      if (wheel) autoFit = false;
      viewDistance = std::clamp(viewDistance * std::pow(1.2f, -.66f * wheel),
                                .02f * radius, 100.f * radius);
      cam.orthoScale = 2.f * viewDistance * tangent;
      const float offset = orthographic ? std::max(2.f * radius, viewDistance) : viewDistance;
      cam.setCameraFixedDistance(false);
      cam.position = cam.target - cam.front * offset;
      cam.setCameraFixedDistance(true);
    }
    if (vp.hovered) {
      if (ImGui::IsMouseDragging(0) || ImGui::IsMouseDragging(2)) {
        cam.yaw -= io.MouseDelta.x * .32f;
        cam.pitch = std::clamp(cam.pitch + io.MouseDelta.y * .32f, -89.99f, 89.99f);
      }
      if (ImGui::IsMouseDragging(1)) {
        autoFit = false;
        const auto right = glm::normalize(glm::cross(cam.front, cam.up));
        cam.target += cam.orthoScale / vp.size.y *
                      (cam.up * io.MouseDelta.y - right * io.MouseDelta.x);
      }
    }
    cam.update(false);
    const float distance = glm::distance(cam.target, cam.position);
    cam.nearPlane = cam.zNear = distance * .001f;
    cam.farPlane = cam.zFar = std::max(8.f * distance, radius * 6.f);
  }

  struct Hit {
    glm::vec3 point{};
    int tag = -1;
    float value = 0;
  };

  Hit pick(const glm::mat4& viewProjection, const ExampleApp::Viewport& vp) const {
    if (!solid.geometry || !vp.hovered || ImGui::IsAnyMouseDown()) return {};
    const auto inv = glm::inverse(glm::dmat4(viewProjection));
    const auto unproject = [&](double depth) {
      const auto p = inv * glm::dvec4(2. * vp.x / vp.width - 1.,
                                      1. - 2. * vp.y / vp.height, depth, 1.);
      return glm::dvec3(p) / p.w;
    };
    const auto nearPoint = unproject(-1.);
    const auto segment = unproject(1.) - nearPoint;
    const glm::vec3 origin(nearPoint), ray(glm::normalize(segment));
    float best = float(glm::length(segment));
    Hit hit;
    const auto& v = solid.geometry->vertices;
    for (size_t i = 0; i < v.size(); i += 3) {
      const auto a = v[i + 1].Position - v[i].Position;
      const auto b = v[i + 2].Position - v[i].Position;
      const auto h = glm::cross(ray, b);
      const float det = glm::dot(a, h);
      if (std::abs(det) < 1e-15f) continue;
      const auto s = origin - v[i].Position;
      const float u = glm::dot(s, h) / det;
      if (u < 0 || u > 1) continue;
      const auto q = glm::cross(s, a);
      const float w = glm::dot(ray, q) / det;
      if (w < 0 || u + w > 1) continue;
      const float t = glm::dot(b, q) / det;
      if (t <= 0 || t >= best) continue;
      best = t;
      hit.point = v[i].Position + u * a + w * b;
      hit.tag = int(data(i, 10));
      hit.value =
          (1 - u - w) * data(i, 9) + u * data(i + 1, 9) + w * data(i + 2, 9);
    }
    return hit;
  }

  void probe(const Hit& surface, nb::dict result, nb::object session) const {
    const auto& [p, hit, value] = surface;
    if (hit == 7) {
      ImGui::SetTooltip("CAD solid #%d", int(value + .5f));
      return;
    }
    if (hit >= 8 && hit <= 11) {
      ImGui::SetTooltip("%s strand   /   %.4g mm bare %s",
                        hit % 2 == 0 ? "Outgoing" : "Return", value, hit < 10 ? "diameter" : "width");
      return;
    }
    if (hit < 0 || hit > 6) return;
    constexpr const char* labels[] = {
        "Air",          "Electrical steel", "Copper winding", "North magnet",
        "South magnet", "Field coil",       "Stator"};
    if (hit == 1 && result.contains("saturation")) {
      const auto knee = number(result["saturation"]["knee"]);
      if (mode == Volume && axialComponent)
        ImGui::SetTooltip("Steel   |Bz| %.4f T", value);
      else
        ImGui::SetTooltip("Steel   %.4f T   /   %.1f %% of knee", value, value * 100 / knee);
    } else if (hit == 6)
      ImGui::SetTooltip("Stator surface   %.2f °C", value);
    else if (value < 0)
      ImGui::SetTooltip("End winding · schematic");
    else if (hit == 2) {
      const auto label = text(session.attr("winding_label")(std::atan2(p.y, p.x)));
      ImGui::SetTooltip("%s   %.4f T", label.c_str(), value);
    } else
      ImGui::SetTooltip("%s   %.4f T", labels[hit], value);
  }
};
}  // namespace motor
