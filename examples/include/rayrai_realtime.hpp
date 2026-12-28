#pragma once

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "rayrai/example_common.hpp"

namespace raisim_examples {

class RealtimeRenderer {
 public:
  RealtimeRenderer(int& argc, char** argv, int samples, int maxDimension = 832)
      : samples_(samples), maxDimension_(maxDimension) {
    if (argc < 1) return;
    int kept = 1;
    for (int i = 1; i < argc; ++i) {
      const std::string_view arg(argv[i]);
      if (arg == "--raster") trace_ = false;
      else if (arg == "--benchmark") benchmark_ = true;
      else if (arg == "--native-size") maxDimension_ = 0;
      else if (arg.substr(0, 6) == "--spp=") {
        int samples = 0;
        const auto end = arg.data() + arg.size();
        auto parsed = std::from_chars(arg.data() + 6, end, samples);
        if (parsed.ec == std::errc{} && parsed.ptr == end && samples > 0 && samples <= kMaxBatchSamples) {
          samples_ = samples;
          fixedSamples_ = true;
        } else
          std::cerr << "Expected --spp=1 through --spp=64. Keeping " << samples_ << " samples.\n";
      } else {
        argv[kept++] = argv[i];
      }
    }
    argc = kept;
    argv[argc] = nullptr;
  }

  bool tracing() const { return trace_; }

  void configure(raisin::RayraiWindow& viewer, int bounces = 3) {
    if (benchmark_) SDL_GL_SetSwapInterval(0);
#ifdef RAISIM_EXAMPLE_OIDN
    if (!trace_) return;
    if (!viewer.initializePathTracing()) {
      std::cerr << "Vulkan ray queries unavailable. Using raster rendering.\n";
      trace_ = false;
      return;
    }
    auto quality = viewer.getRenderQualitySettings();
    quality.pathTracingEnabled = true;
    quality.pathTracingDenoise = true;
    quality.pathTracingOidn = true;
    quality.pathTracingGuideGrid = 2;
    quality.pathTracingSamples = quality.pathTracingMaxSamples = samples_;
    quality.pathTracingMaxBounces = bounces;
    viewer.setPathTracingSettings(quality);
#endif
  }

  void present(ExampleApp& app, raisin::RayraiWindow& viewer, bool stationary = false) {
    auto viewport = app.beginViewport();
    if (trace_ && maxDimension_ > 0 && !app.capture.active() && viewport.width > 0 && viewport.height > 0) {
      const double scale = std::min(1., maxDimension_ / double(std::max(viewport.width, viewport.height)));
      const int w = std::max(1, int(std::round(viewport.width * scale)));
      const int h = std::max(1, int(std::round(viewport.height * scale)));
      viewport.x *= double(w) / viewport.width;
      viewport.y *= double(h) / viewport.height;
      viewport.width = w;
      viewport.height = h;
    }
#ifdef RAISIM_EXAMPLE_OIDN
    if (trace_ && !benchmark_ && !fixedSamples_) {
      const auto& io = ImGui::GetIO();
      const auto* keys = SDL_GetKeyboardState(nullptr);
      const bool navigating = keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_A] ||
                              keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_SPACE];
      const bool pointer = viewport.hovered && (io.MouseDown[0] || io.MouseDown[1] ||
                                                io.MouseDown[2] || io.MouseWheel != 0.f);
      const bool resized = viewport.width != lastWidth_ || viewport.height != lastHeight_;
      lastWidth_ = viewport.width;
      lastHeight_ = viewport.height;
      // OIDN runs at the cap. Advance it one batch at a time so each completed view is denoised.
      const int limit = stationary && !navigating && !pointer && !resized
                            ? std::min(kStillSamples, viewer.pathTracingSampleCount() + samples_)
                            : samples_;
      if (viewer.getRenderQualitySettings().pathTracingMaxSamples != limit) {
        auto quality = viewer.getRenderQualitySettings();
        quality.pathTracingMaxSamples = limit;
        viewer.setPathTracingSettings(quality);
      }
    }
    if (benchmark_ && trace_) {
      // Invalidate completed views even in static scenes.
      auto quality = viewer.getRenderQualitySettings();
      quality.pathTracingSeed = frame_ + 1;
      viewer.setPathTracingSettings(quality);
    }
#endif
    app.endViewport(viewer, viewport);
    app.endFrame();
    if (benchmark_) measure(app, viewer, viewport);
  }

 private:
  void measure(ExampleApp& app, raisin::RayraiWindow& viewer, const ExampleApp::Viewport& viewport) {
    gl::glFinish();
    const auto now = Clock::now();
    if (viewer.pendingAsyncMeshLoadCount()) {
      frame_ = 0;
      times_.clear();
      return;
    }
    if (++frame_ > kWarmupFrames) {
#ifdef RAISIM_EXAMPLE_OIDN
      if (trace_ && viewer.pathTracingSampleCount() != samples_)
        throw std::runtime_error("Incomplete path tracing benchmark frame");
#endif
      times_.push_back(std::chrono::duration<double, std::milli>(now - last_).count());
    }
    last_ = now;
    if (times_.size() != kMeasuredFrames) return;
    std::sort(times_.begin(), times_.end());
    const double mean = std::accumulate(times_.begin(), times_.end(), 0.) / times_.size();
    std::cout << (trace_ ? "Path tracing + OIDN" : "Raster") << " " << viewport.width << "x"
              << viewport.height << " " << (trace_ ? samples_ : 0) << " spp, " << mean << " ms mean, "
              << times_[kMeasuredFrames * 95 / 100 - 1] << " ms p95, " << 1000. / mean << " fps\n";
    app.quit = true;
  }

  static constexpr int kMaxBatchSamples = 64;
  static constexpr int kStillSamples = 512;
  static constexpr int kWarmupFrames = 45;
  static constexpr size_t kMeasuredFrames = 180;
  using Clock = std::chrono::steady_clock;
#ifdef RAISIM_EXAMPLE_OIDN
  bool trace_ = true;
#else
  bool trace_ = false;
#endif
  int samples_, maxDimension_;
  int lastWidth_ = 0, lastHeight_ = 0;
  bool benchmark_ = false;
  bool fixedSamples_ = false;
  int frame_ = 0;
  Clock::time_point last_;
  std::vector<double> times_;
};

}  // namespace raisim_examples
