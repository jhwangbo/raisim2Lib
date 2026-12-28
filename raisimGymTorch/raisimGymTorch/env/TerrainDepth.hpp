//----------------------------//
// This file is part of RaiSim//
// Copyright 2026, RaiSim Tech//
//----------------------------//
#pragma once

#include <algorithm>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>
#include "raisim/World.hpp"
#include "raisim/sensors/DepthSensor.hpp"
#include "rayrai/RayraiWindow.hpp"
#include "rayrai/helper.hpp"
#include "rayrai/RaisimObject.hpp"
#include "rayrai/shaders/LinearDepthShader.hpp"

namespace raisim {

// The ANYmal depth task instantiates the same robot in each world, and switches
// between immutable, untransformed terrain resources. Only link poses vary.
class TerrainDepth {
  static constexpr int tile = 16;
  struct Box {
    glm::vec3 center, extent;
    bool visible(const glm::mat4& rows) const {
      for (int axis = 0; axis < 3; ++axis) {
        for (float sign : {-1.f, 1.f}) {
          const glm::vec4 plane = rows[3] + sign * rows[axis];
          if (glm::dot(plane, glm::vec4(center, 1.f)) + glm::dot(glm::abs(glm::vec3(plane)), extent) <
              -1.e-4f)
            return false;
        }
      }
      return true;
    }
  };
  struct Mesh {
    gl::GLuint vao = 0, vbo = 0;
    Mesh() = default;
    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;
    std::vector<Box> bounds, strips;
    ~Mesh() {
      gl::glDeleteVertexArrays(1, &vao);
      gl::glDeleteBuffers(1, &vbo);
    }
  };
  struct Part {
    raisin::rayrai_internal::DrawnMesh draw;
    Box bounds;
    bool cull;
  };

 public:
  struct View {
    World* world;
    DepthCamera* sensor;
    ArticulatedSystem* robot = nullptr;
    HeightMap* map = nullptr;
  };

  static bool supports(std::vector<View>& views) {
    if (views.empty()) return false;
    // A curriculum reset can replace a world's HeightMap between calls.
    for (auto& view : views) {
      const auto& objects = view.world->getObjList();
      if (objects.size() != 2 || objects[0]->getObjectType() != ObjectType::ARTICULATED_SYSTEM ||
          objects[1]->getObjectType() != ObjectType::HEIGHTMAP)
        return false;
      view.robot = static_cast<ArticulatedSystem*>(objects[0]);
      view.map = static_cast<HeightMap*>(objects[1]);
      if (view.map->getXSamples() != views.front().map->getXSamples() ||
          view.map->getYSamples() != views.front().map->getYSamples())
        return false;
    }
    const auto& camera = views.front().sensor->getProperties();
    const auto& map = *views.front().map;
    const int nx = int(map.getXSamples()), ny = int(map.getYSamples());
    return camera.depthModel == DepthCamera::DepthCameraProperties::DepthModel::IDEAL &&
           !camera.shutter.isRolling() && !camera.lens.isFisheye() && (nx - 1) % tile == 0 &&
           (ny - 1) % tile == 0 &&
           raisin::HeightmapVisualSampleCountForAxis(nx, float(map.getXSize())) == nx &&
           raisin::HeightmapVisualSampleCountForAxis(ny, float(map.getYSize())) == ny;
  }

  void init(const std::vector<View>& views, int width, int height) {
    using namespace gl;
    width_ = width;
    height_ = height;
    const auto& first = views.front();
    camera_.setSensorProjection(first.sensor->getProperties());
    if (!shader_.compile(DEPTH_PLANE_VERTEX_SHADER, DEPTH_PLANE_FRAGMENT_SHADER))
      throw std::runtime_error("Cannot compile the terrain depth shader");

    // Get the same visual meshes as the batch renderer, in link-local coordinates.
    auto robot = raisin::PhysicsSnapshotCapture().capture(*first.world)->objects.at(0);
    links_.resize(robot.links.size());
    for (auto& link : robot.links) link = {};
    // appendDrawnMeshes must see all robot parts on the first frame.
    auto assets = std::make_shared<raisin::RayraiGlobalAsset>();
    assets->setAsyncMeshLoadingEnabled(false);
    robot_ = std::make_unique<raisin::RaisimObject>(robot, nullptr, assets);
    std::vector<raisin::rayrai_internal::DrawnMesh> meshes;
    robot_->appendDrawnMeshes(false, meshes);
    for (const auto& draw : meshes) {
      Box bounds{};
      bool cull = draw.mesh->localBoundingBox(bounds.center, bounds.extent);
      parts_.push_back({draw, bounds, cull});
    }

    const int nx = int(first.map->getXSamples());
    const int ny = int(first.map->getYSamples());
    // Each visible tile uses this index pattern at a different base vertex.
    auto indices = raisin::BuildHeightmapTriangleIndices(tile + 1, tile + 1);
    for (auto& i : indices) i = (i / (tile + 1)) * nx + i % (tile + 1);
    glGenBuffers(1, &element_);
    glBindBuffer(GL_ARRAY_BUFFER, element_);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(indices.size() * sizeof(unsigned)), indices.data(),
                 GL_STATIC_DRAW);
    const size_t tiles = size_t((nx - 1) / tile) * ((ny - 1) / tile);
    counts_.resize(tiles, GLsizei(indices.size()));
    offsets_.resize(tiles, nullptr);
    bases_.resize(tiles);

    // Match SensorBatchRenderer's column-major atlas, including its 4096 px cap.
    // Identical viewport offsets keep rasterization rounding consistent.
    GLint limit;
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &limit);
    rows_ = std::min(int(views.size()), std::min(limit, 4096) / height_);
    if (!rows_) throw std::invalid_argument("Depth image exceeds render target");
    columns_ = std::min((int(views.size()) + rows_ - 1) / rows_, std::min(limit, 4096) / width_);
    if (!columns_) throw std::invalid_argument("Depth image exceeds render target");
    pixels_.resize(size_t(rows_) * columns_ * width_ * height_);
    glGenFramebuffers(1, &target_);
    glBindFramebuffer(GL_FRAMEBUFFER, target_);
    glGenRenderbuffers(2, buffers_);
    for (int i = 0; i < 2; ++i) {
      glBindRenderbuffer(GL_RENDERBUFFER, buffers_[i]);
      glRenderbufferStorage(GL_RENDERBUFFER, i ? GL_DEPTH_COMPONENT24 : GL_R32F, columns_ * width_,
                            rows_ * height_);
      glFramebufferRenderbuffer(GL_FRAMEBUFFER, i ? GL_DEPTH_ATTACHMENT : GL_COLOR_ATTACHMENT0,
                                GL_RENDERBUFFER, buffers_[i]);
    }
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
      throw std::runtime_error("Cannot create terrain depth target");
  }

  ~TerrainDepth() {
    gl::glDeleteBuffers(1, &element_);
    gl::glDeleteFramebuffers(1, &target_);
    gl::glDeleteRenderbuffers(2, buffers_);
  }

  void render(const std::vector<View>& views, float* destination) {
    using namespace gl;
    glBindFramebuffer(GL_FRAMEBUFFER, target_);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glDisable(GL_BLEND);
    glDepthFunc(GL_LESS);
    glClearColor(0, 0, 0, 0);
    shader_.use();
    const glm::mat4 projection = camera_.getProjectionMatrix();
    shader_.setMat4("projection", projection);
    for (size_t first = 0; first < views.size(); first += rows_ * columns_) {
      const int count = int(std::min(size_t(rows_ * columns_), views.size() - first));
      glDisable(GL_SCISSOR_TEST);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      glEnable(GL_SCISSOR_TEST);
      for (int i = 0; i < count; ++i) {
        const auto& v = views[first + i];
        const int bottom = (rows_ - 1 - i % rows_) * height_;
        const int left = i / rows_ * width_;
        glViewport(left, bottom, width_, height_);
        glScissor(left, bottom, width_, height_);
        raisin::syncRaisimCameraPose(*v.sensor, camera_);
        const glm::mat4 view = camera_.getViewMatrix();
        shader_.setMat4("view", view);
        const auto vp = projection * view;
        drawRobot(*v.robot, vp);
        drawTerrain(*v.map, vp);
      }
      const int stride = columns_ * width_;
      glReadPixels(0, 0, stride, rows_ * height_, GL_RED, GL_FLOAT, pixels_.data());
      for (int i = 0; i < count; ++i) {
        const int top = (rows_ - i % rows_) * height_ - 1;
        for (int row = 0; row < height_; ++row) {
          const int offset = (top - row) * stride + (i / rows_) * width_;
          std::memcpy(destination, pixels_.data() + offset, width_ * sizeof(float));
          destination += width_;
        }
      }
    }
    glBindVertexArray(0);
    glDisable(GL_SCISSOR_TEST);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (glGetError() != GL_NO_ERROR) throw std::runtime_error("OpenGL terrain depth rendering failed");
  }

 private:
  void drawRobot(ArticulatedSystem& robot, const glm::mat4& vp) {
    for (size_t i = 0; i < links_.size(); ++i) {
      Vec<3> position;
      Mat<3, 3> rotation;
      robot.getPosition(i, position);
      robot.getOrientation(i, rotation);
      links_[i] = glm::mat4(raisin::toGlm(rotation));
      links_[i][3] = glm::vec4(raisin::toGlm(position), 1.f);
    }
    for (const Part& part : parts_) {
      const auto& draw = part.draw;
      const auto model = links_[draw.segmentationId.y] * draw.model;
      if (part.cull && !part.bounds.visible(glm::transpose(vp * model))) continue;
      shader_.setMat4("model", model);
      shader_.setVec4("objectColor", draw.color);
      shader_.setInt("shadingType", draw.shadingType);
      draw.mesh->draw(shader_, OpenGLMesh::RenderMode::All);
    }
  }

  void upload(Mesh& mesh, const HeightMap& map) {
    using namespace gl;
    const int nx = int(map.getXSamples()), ny = int(map.getYSamples());
    const float dx = float(map.getXSize() / (nx - 1)), dy = float(map.getYSize() / (ny - 1));
    const float ox = float(map.getCenterX() - .5 * map.getXSize());
    const float oy = float(map.getCenterY() - .5 * map.getYSize());
    const auto& heights = map.getHeightVector();
    std::vector<glm::vec3> xyz(heights.size());
    for (int y = 0; y < ny; ++y)
      for (int x = 0; x < nx; ++x) xyz[y * nx + x] = {x * dx + ox, y * dy + oy, float(heights[y * nx + x])};
    for (int y = 0; y < ny - 1; y += tile) {
      auto start = xyz[y * nx], end = xyz[(y + tile) * nx + nx - 1];
      for (int x = 0; x < nx - 1; x += tile) {
        auto lo = xyz[y * nx + x], hi = xyz[(y + tile) * nx + x + tile];
        for (int j = 0; j <= tile; ++j)
          for (int i = 0; i <= tile; ++i) {
            float z = xyz[(y + j) * nx + x + i].z;
            lo.z = std::min(lo.z, z);
            hi.z = std::max(hi.z, z);
          }
        mesh.bounds.push_back({(lo + hi) * .5f, (hi - lo) * .5f});
        start.z = std::min(start.z, lo.z);
        end.z = std::max(end.z, hi.z);
      }
      mesh.strips.push_back({(start + end) * .5f, (end - start) * .5f});
    }
    glGenVertexArrays(1, &mesh.vao);
    glBindVertexArray(mesh.vao);
    glGenBuffers(1, &mesh.vbo);
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(xyz.size() * sizeof(glm::vec3)), xyz.data(), GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, element_);
  }

  void drawTerrain(const HeightMap& map, const glm::mat4& vp) {
    using namespace gl;
    // sharedTerrain() owns immutable samples for the process lifetime. The
    // HeightMap itself is short lived and its address can be reused on reset.
    auto& mesh = meshes_[&map.getHeightVector()];
    if (!mesh.vao) upload(mesh, map);
    const auto rows = glm::transpose(vp);
    const int nx = int(map.getXSamples()), columns = (nx - 1) / tile;
    int count = 0;
    for (int y = 0; y < int(mesh.strips.size()); ++y) {
      if (!mesh.strips[y].visible(rows)) continue;
      for (int x = 0; x < columns; ++x)
        if (mesh.bounds[y * columns + x].visible(rows)) bases_[count++] = tile * (y * nx + x);
    }
    if (!count) return;
    shader_.setMat4("model", glm::mat4(1.f));
    shader_.setBool("materialAlphaMask", false);
    shader_.setInt("materialBillboardMode", 0);
    glBindVertexArray(mesh.vao);
    glMultiDrawElementsBaseVertex(GL_TRIANGLES, counts_.data(), GL_UNSIGNED_INT, offsets_.data(), count,
                                  bases_.data());
    glBindVertexArray(0);
  }

  int width_ = 0, height_ = 0, rows_ = 0, columns_ = 0;
  gl::GLuint element_ = 0, target_ = 0, buffers_[2]{};
  raisin::Camera camera_;
  Shader shader_;
  std::unique_ptr<raisin::RaisimObject> robot_;
  std::vector<Part> parts_;
  std::vector<glm::mat4> links_;
  std::vector<float> pixels_;
  std::vector<int> counts_, bases_;
  std::vector<const void*> offsets_;
  std::map<const std::vector<double>*, Mesh> meshes_;
};

}  // namespace raisim
