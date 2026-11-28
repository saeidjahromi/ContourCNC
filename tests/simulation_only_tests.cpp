// Built and run only when CMake's CONTOUR_SIMULATION_ONLY is ON (the default on every system
// except Windows). Proves that such a build cannot load the real PoKeys library.
#include <contour/build_options.hpp>
#include <contour/controllers/controller.hpp>
#include <contour/platform/dynamic_library.hpp>
#include <filesystem>
#include <iostream>
#include <string>

int main() {
  using namespace contour;
  if (!build::simulation_only) {
    std::cerr << "This test belongs to a simulation-only build\n";
    return 1;
  }
  // The file does not need to exist: the refusal must come before anything is loaded.
  const auto real_bridge = std::filesystem::absolute(std::filesystem::temp_directory_path() /
                                                     platform::shared_library_file_name("ContourPoKeys"));
  try {
    auto controller = controllers::make_pokeys(real_bridge);
    std::cerr << "A simulation-only build created a real controller provider\n";
    return 1;
  } catch (const std::exception &error) {
    const std::string message = error.what();
    if (message.find("simulator only") == std::string::npos) {
      std::cerr << "Unexpected refusal: " << message << '\n';
      return 1;
    }
  }
  // The simulator itself must still work.
  auto simulator = controllers::make_simulator(100.);
  simulator->connect({});
  std::cout << "Simulation-only build: real controller refused, simulator available\n";
  return 0;
}
