#include <iostream>

#include "example_resources.hpp"
#include "forest_viewer.hpp"
#include "rayrai_loading_progress.hpp"

int main(int argc, char** argv) {
  try {
    std::filesystem::path assets = exampleRscPath(argv[0], "forest");
    int msaa = 4;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--assets" && i + 1 < argc) assets = argv[++i];
      else if (arg == "--msaa=2") msaa = 2;
      else if (arg == "--msaa=4") msaa = 4;
      else throw std::runtime_error("Usage: rayrai_forest [--assets DIR] [--msaa=2|--msaa=4]");
    }
    ExampleApp app;
    if (!app.init("Raisim forest - hills and physics", 1280, 800)) return 1;
    ImGui::GetIO().IniFilename = nullptr;
    {
      ForestViewer forest(assets, 1280, 800, msaa);
      RayraiLoadingProgress loading("Loading forest assets");
      loading.update(forest.viewer->pendingAsyncMeshLoadCount());
      while (!app.quit) {
        app.processEvents();
        if (app.quit) break;
        if (!loading.visible())
          for (int step = 0; step < 8; ++step) forest.world->integrate();
        app.beginFrame();
        app.renderViewer(*forest.viewer);
        loading.update(forest.viewer->pendingAsyncMeshLoadCount());
        loading.draw();
        app.endFrame();
      }
    }  // Release graphics resources before closing the OpenGL context.
    app.shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
