#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "raisim/World.hpp"
#include "rayrai/PhysicsSnapshot.hpp"
#include "rayrai_realtime.hpp"
#include "rayrai_example_compat.hpp"

int main(int argc, char* argv[]) {
  raisim_examples::RealtimeRenderer renderer(argc, argv, 60, 896);
  ExampleApp app;
  if (!app.init("rayrai_example_pointcloud", 1280, 720)) return -1;

  auto world = std::make_shared<raisim::World>();
  world->addGround();

  // The renderer owns an empty world; physics reaches it only through copied snapshots.
  raisin::PhysicsSnapshotCapture snapshotCapture;
  auto viewer = std::make_shared<raisin::RayraiWindow>(std::make_shared<raisim::World>(), 1280, 720);
  viewer->setRenderQualitySettings(raisin::RayraiWindow::defaultRenderQualitySettings(raisin::RayraiWindow::RenderQualityPreset::Balanced));
  raisim_examples::setRayraiBackgroundColorRgb255(*viewer, {35, 35, 45, 255});
  auto& camera = viewer->getCamera();
  camera.target = {0.0f, 0.0f, 0.45f};
  camera.position = {2.2f, -2.6f, 1.5f};
  camera.yaw = 130.0f;
  camera.pitch = -17.0f;

  renderer.configure(*viewer);
  auto cloud = viewer->addPointCloud("orbit_cloud");
  if (cloud) {
    cloud->pointSize = 3.f;
    cloud->setDetectable(true);
  }

  constexpr float kPi = 3.14159265358979323846f;
  const int pointsPerRing = 360;
  const int ringCount = 6;

  while (!app.quit) {
    app.processEvents();
    if (app.quit) break;

    world->integrate();
    // CPU-only copy immediately after physics; apply on the thread owning the GL context.
    const auto snapshot = snapshotCapture.capture(*world);
    const double t = snapshot->simTime;

    if (cloud) {
      cloud->positions.clear();
      cloud->colors.clear();
      cloud->positions.reserve(pointsPerRing * ringCount);
      cloud->colors.reserve(pointsPerRing * ringCount);

      for (int r = 0; r < ringCount; ++r) {
        const float z = 0.2f + 0.08f * r;
        const float radius = 0.8f + 0.15f * r;
        const float hue = float(r) / float(std::max(1, ringCount - 1));
        const glm::vec4 color(0.2f + 0.8f * hue, 1.0f - 0.6f * hue, 0.3f, 1.0f);

        for (int i = 0; i < pointsPerRing; ++i) {
          const float angle = float(i) * 2.0f * kPi / float(pointsPerRing) + float(t);
          cloud->positions.emplace_back(glm::vec3(std::cos(angle) * radius, std::sin(angle) * radius, z));
          cloud->colors.emplace_back(color);
        }
      }

      cloud->updatePointBuffer();
    }

    viewer->applyPhysicsSnapshot(snapshot);

    app.beginFrame();
    renderer.present(app, *viewer);
  }

  viewer.reset();
  app.shutdown();
  return 0;
}
