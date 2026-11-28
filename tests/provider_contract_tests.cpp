#include <contour/controllers/controller.hpp>
#include <iostream>
using namespace contour;
static int checks;
static void check(bool value) {
  ++checks;
  if (!value)
    throw std::runtime_error("Provider contract " + std::to_string(checks));
}
template <class F> static void rejects(F f) {
  try {
    f();
  } catch (const std::exception &) {
    ++checks;
    return;
  }
  throw std::runtime_error("Expected capability refusal");
}
int main() {
  try {
    auto host = controllers::make_simulator();
    auto device = controllers::make_fake_device_program();
    auto h = host->capabilities(), d = device->capabilities();
    domain::require_execution_model(h, domain::ExecutionModel::HostTrajectory);
    domain::require_execution_model(d, domain::ExecutionModel::DeviceProgram);
    rejects([&] { domain::require_execution_model(d, domain::ExecutionModel::HostTrajectory); });
    rejects([&] { domain::require_execution_model(h, domain::ExecutionModel::DeviceProgram); });
    check(d.period_us == 0 && d.max_pulses_per_interval == 0);
    check(domain::Capabilities::from_json(d.json()).json() == d.json());
    for (auto action :
         {"jog", "feed", "spindle", "probe", "restart", "tool_table", "home", "go_zero", "mdi",
          "toolchange_park", "toolchange_return_xy", "toolchange_return_z"}) {
      check(!domain::capability_blocker(d, action).empty());
      check(domain::capability_blocker(h, action).empty());
    }
    for (auto action : {"stop", "spindle_off", "shutdown", "run", "pause", "resume"}) {
      check(domain::capability_blocker(d, action).empty());
      check(domain::capability_blocker(h, action).empty());
    }
    device->load("G1X1\nG1Y1\nM2");
    check(device->progress().phase == "Loaded");
    device->start();
    auto accepted = device->progress();
    check(accepted.accepted_lines == 3 && accepted.completed_lines == 0 && !accepted.complete);
    device->hold();
    auto held = device->progress();
    check(held.phase == "Held" && held.completed_lines == 1);
    check(device->progress().completed_lines == held.completed_lines);
    rejects([&] { device->load("M2"); });
    device->start();
    device->progress();
    device->progress();
    check(device->progress().complete);
    device->stop();
    check(device->progress().phase == "Stopped");
    check(!device->progress().complete);
    std::cout << checks
              << " capability and separate execution-model checks passed; fake "
                 "provider never registered for hardware\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
