#ifdef __EMSCRIPTEN__
int runMotorWorkbench() {
  motor::Session session(motor::example("BLDC · external rotor"), false);
  motor::run(session, "/examples/rsc/fonts/roboto/Roboto-Medium.ttf", "assembly", 0, "");
  return 0;
}
#else
#include <iostream>
#include <fstream>
namespace motor {
int launch(int argc, char** argv) {
  std::string name = "BLDC · external rotor", section, path, output, capture, view = "assembly";
  int frames = 0, benchmark = 0;
  bool batch = false, heat = true;
  std::string inputOption;
  auto overrides = object();
  for (int i = 1; i < argc; i++) {
    std::string key = argv[i];
    if (key == "--open" || key == "--solve" || key == "--example" || key == "--template") {
      if (!inputOption.empty()) throw std::invalid_argument("Choose only one motor input.");
      inputOption = key;
    }
    auto arg = [&]() {
      if (++i >= argc) throw std::invalid_argument("Missing argument for " + key);
      return std::string(argv[i]);
    };
    auto integer = [&]() {
      auto s = arg();
      size_t n;
      int v = std::stoi(s, &n);
      if (n != s.size()) throw std::invalid_argument("Expected integer");
      return v;
    };
    if (key == "--help") {
      std::cout
          << "motor_workbench [--open FILE | --example NAME | --solve PROJECT | --template PROFILE]\n"
             "[--section PROFILE] [--view assembly|field|thermal|map|volume] [--capture FILE] [--frames "
             "N]\n"
             "[--slots N] [--poles N] [--span N] [--samples N] [--mesh N] [--nonlinear] [--magnetic-3d "
             "DEG]\n"
             "[--no-heat] [--output FILE] [--benchmark N] [--list]\n";
      return 0;
    } else if (key == "--list") {
      for (auto& item : keys(examples)) std::cout << item << '\n';
      for (auto& item : keys(sections)) std::cout << item << '\n';
      return 0;
    } else if (key == "--open" || key == "--solve") {
      batch = key == "--solve";
      path = arg();
    } else if (key == "--section" || key == "--template") {
      if (!section.empty()) throw std::invalid_argument("Choose only one stator section.");
      section = arg();
      if (key == "--template") {
        batch = true;
        if (examples.contains(section)) {
          name = section;
          section.clear();
        }
      }
    } else if (key == "--example") {
      name = arg();
      batch = true;
    } else if (key == "--view")
      view = arg();
    else if (key == "--capture")
      capture = arg();
    else if (key == "--frames")
      frames = integer();
    else if (key == "--benchmark") {
      benchmark = integer();
      batch = true;
      if (benchmark <= 0) throw std::invalid_argument("Use positive repetitions.");
    } else if (key == "--output")
      output = arg();
    else if (key == "--nonlinear")
      overrides["nonlinear"] = true;
    else if (key == "--magnetic-3d") {
      overrides["magnetic3D"] = true;
      auto angle = arg();
      size_t count;
      overrides["angle3D"] = std::stod(angle, &count);
      if (count != angle.size()) throw std::invalid_argument("Expected an angle in degrees.");
    } else if (key == "--no-heat")
      heat = false;
    else if (key == "--slots" || key == "--poles" || key == "--span" || key == "--samples" ||
             key == "--mesh")
      overrides[key.substr(2)] = integer();
    else
      throw std::invalid_argument("Unknown option " + key);
  }
  if (benchmark && inputOption == "--open")
    throw std::invalid_argument("Use --solve instead of --open for benchmarks.");
  if (batch && (frames || !capture.empty()))
    throw std::invalid_argument("Use interactive mode to capture a view.");
  if (frames < 0 || (!batch && !output.empty()))
    throw std::invalid_argument("Use nonnegative frames and batch mode for JSON output.");
  if (!capture.empty() && !hasExtension(capture, ".png"))
    throw std::invalid_argument("Use a .png file for the screenshot.");
  auto checkOutput = [&](const std::string& file) {
    if (!path.empty() && !file.empty() && std::filesystem::exists(raisim::pathFromUtf8(file)) &&
        std::filesystem::equivalent(raisim::pathFromUtf8(path), raisim::pathFromUtf8(file)))
      throw std::invalid_argument("Choose an output path different from the input file.");
  };
  checkOutput(capture);
  checkOutput(output);
  bool cad = !path.empty() && !isProject(path);
  if (cad && (!section.empty() || overrides.size() || view != "assembly"))
    throw std::invalid_argument("Assign CAD solids and save a project before applying model options.");
  auto p = path.empty() || cad ? example(name, !batch) : readProject(path);
  if (!section.empty()) overrides["section"] = section;
  if (view == "volume") overrides["magnetic3D"] = true;
  merge(p, overrides);
  if (cad && batch)
    throw std::invalid_argument("Assign CAD solids and save the project before batch analysis.");
  auto begin = std::chrono::steady_clock::now();
  Session session(p, heat);
  if (batch) {
    if (benchmark) {
      for (int i = 1; i < benchmark; i++) session.output = analyze(p, heat);
      std::cout << "mean_ms "
                << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                           .count() /
                       benchmark
                << '\n';
    }
    if (!output.empty()) writeFile(output, exportData("Solution", session), true);
    auto report = object();
    for (auto key : {"torque", "shaft", "input", "efficiency", "losses", "volts", "constants",
                     "warnings", "saturation", "ironLoss", "magnetic3D"})
      if (session.output.data.contains(key)) report[key] = session.output.data[key];
    if (heat && session.output.data.contains("thermal"))
      report["peakTemperature"] = session.output.data["thermal"]["peak"];
    std::cout << report.dump() << '\n';
    return 0;
  }
  if (cad) {
    session.import_cad(path);
    if (session.preview.isNull()) throw std::invalid_argument(session.message);
  }
  if (view != "assembly" && view != "map" && view != "field" && view != "thermal" && view != "volume")
    throw std::invalid_argument("Unknown view.");
  if (view == "thermal" && !session.output.data.contains("thermal"))
    throw std::invalid_argument("Select a parametric field model and enable heat.");
  auto root = std::filesystem::path(RAISIM_MOTOR_SDK);
  if (auto env = std::getenv("RAISIM_SDK")) root = raisim::pathFromUtf8(env);
  auto font = root / "rsc/fonts/roboto/Roboto-Medium.ttf";
  if (!std::filesystem::exists(font))
    throw std::runtime_error("Set RAISIM_SDK to the installed SDK directory containing rsc/fonts.");
  run(session, raisim::pathUtf8(font), view, frames ? frames : capture.empty() ? 0 : 5, capture);
  return 0;
}
}
#ifdef _MSC_VER
int wmain(int argc, wchar_t** args) {
  try {
    motor::Strings utf8;
    for (int i = 0; i < argc; ++i) utf8.push_back(raisim::pathUtf8(args[i]));
    std::vector<char*> argv;
    for (auto& arg : utf8) argv.push_back(arg.data());
    return motor::launch(argc, argv.data());
#else
int main(int argc, char** argv) {
  try {
    return motor::launch(argc, argv);
#endif
  } catch (const std::exception& e) {
    std::cerr << "Motor Workbench: " << e.what() << '\n';
    return 1;
  }
}
#endif
