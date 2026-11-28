#include "contour/service/probing.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>

namespace contour::service {
namespace {
using namespace domain;
using planner::PlanError;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
double finite_value(const Json &settings, const char *key, double fallback) {
  if (!settings.contains(key))
    return fallback;
  const auto &value = settings.at(key);
  if (!value.is_number() || !std::isfinite(value.get<double>()))
    throw PlanError(std::string("Invalid probe setting: ") + key);
  return value.get<double>();
}
std::string decimal(double value, unsigned digits = 9) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::fixed << std::setprecision(digits) << value;
  return out.str();
}
void finite_position(const Vec3 &value, const char *name) {
  for (double x : value)
    if (!std::isfinite(x))
      throw PlanError(std::string("Invalid ") + name);
}
bool flag(const Json &object, const char *name) {
  if (!object.contains(name) || !object[name].is_boolean())
    throw PlanError(std::string("Missing/invalid probe result ") + name);
  return object[name].get<bool>();
}
std::array<std::int64_t, 8> counters(const Json &object, const char *name, unsigned axes) {
  if (axes < 3 || axes > 8 || !object.contains(name) || !object[name].is_array() ||
      object[name].size() < axes || object[name].size() > 8)
    throw PlanError("Malformed probe latch/stop counters");
  std::array<std::int64_t, 8> result{};
  for (unsigned i = 0; i < object[name].size(); ++i) {
    if (!object[name][i].is_number_integer())
      throw PlanError("Malformed probe latch/stop count");
    const auto count = object[name][i].get<std::int64_t>();
    if (count < INT32_MIN || count > INT32_MAX)
      throw PlanError("Probe count exceeds controller range");
    result[i] = count;
  }
  return result;
}
} // namespace

ProbeSettings ProbeSettings::from_json(const Json &value) {
  if (!value.is_object())
    throw PlanError("Probe settings must be an object");
  ProbeSettings settings;
  if (value.contains("pin_number")) {
    if (!value["pin_number"].is_number_integer() || value["pin_number"].get<double>() < 0 ||
        value["pin_number"].get<double>() > 55)
      throw PlanError("Select the verified physical PoKeys probe pin (1-55)");
    settings.pin_number = value["pin_number"].get<unsigned>();
  }
  if (value.contains("active_low")) {
    if (!value["active_low"].is_boolean())
      throw PlanError("Probe input polarity must be true or false");
    settings.active_low = value["active_low"].get<bool>();
  }
  if (value.contains("plate_thickness") && !value["plate_thickness"].is_null())
    settings.plate_thickness = finite_value(value, "plate_thickness", 0);
  settings.tool_length = finite_value(value, "tool_length", 0);
  settings.first_travel = finite_value(value, "first_travel", 20);
  settings.first_feed = finite_value(value, "first_feed", 100);
  settings.retract = finite_value(value, "retract", 2);
  settings.second_travel = finite_value(value, "second_travel", 5);
  settings.second_feed = finite_value(value, "second_feed", 20);
  settings.clearance = finite_value(value, "clearance", 10);
  settings.agreement = finite_value(value, "agreement", .05);
  settings.start_delay_s = finite_value(value, "start_delay_s", 5.);
  if (value.contains("require_contact_test")) {
    if (!value["require_contact_test"].is_boolean())
      throw PlanError("Probe contact-test selection must be true or false");
    settings.require_contact_test = value["require_contact_test"].get<bool>();
  }
  if (value.contains("passes")) {
    if (!value["passes"].is_number_integer() ||
        (value["passes"] != 1 && value["passes"] != 2))
      throw PlanError("Select one or two probe passes");
    settings.passes = value["passes"].get<unsigned>();
  }
  return settings;
}
void ProbeSettings::validate(bool physical) const {
  if (physical && (pin_number < 1 || pin_number > 55))
    throw PlanError("Select the verified physical PoKeys probe pin (1-55)");
  if (!plate_thickness || !std::isfinite(*plate_thickness) || *plate_thickness <= 0 ||
      *plate_thickness > 100)
    throw PlanError("Enter the measured probe plate thickness before probing");
  if (!std::isfinite(tool_length) || std::abs(tool_length) > 1000)
    throw PlanError("Invalid active tool Z length");
  auto bounded = [](double value, double minimum, double maximum) {
    return std::isfinite(value) && value >= minimum && value <= maximum;
  };
  if ((passes != 1 && passes != 2) || !bounded(start_delay_s, 0., 120.))
    throw PlanError("Probe needs one or two passes and a start delay from 0 to 120 seconds");
  if (!bounded(first_travel, .01, 100.) || !bounded(second_travel, .01, 100.) ||
      !bounded(retract, .01, 100.) || !bounded(clearance, .01, 100.))
    throw PlanError("Probe travel, retract and clearance must be 0.01 to 100 mm");
  if (passes == 2 && second_travel <= retract)
    throw PlanError("Second probe travel must exceed the retract distance");
  if (!bounded(first_feed, 1., 1000.) || !bounded(second_feed, 1., 1000.))
    throw PlanError("Probe feeds must be 1 to 1000 mm/min, within the machine's probe rate");
  if (!bounded(agreement, .001, 5.))
    throw PlanError("Probe agreement tolerance must be 0.001 to 5 mm");
}
Json ProbeUpdate::json() const {
  return {{"phase", phase},
          {"message", message},
          {"position", position},
          {"active", active ? Json(*active) : Json(nullptr)}};
}
Json ProbeResult::json() const {
  return {{"first_contact", first_contact},   {"second_contact", passes == 2 ? Json(second_contact) : Json()},
          {"final_position", final_position}, {"work_offset_z", work_offset_z},
          {"difference", passes == 2 ? Json(difference) : Json()}, {"simulation", simulation},
          {"passes", passes}, {"captures", captures}};
}

ProbeResult run_touch_off(const MachineConfig &config, const Vec3 &initial, const Vec3 &reference,
                          const Json &settings_json, controllers::Controller &controller,
                          bool simulation, const ProbeCallbacks &callbacks,
                          const planner::PlanOptions &planning) {
  bool stop_attempted = false;
  auto current = [&] { return !callbacks.still_current || callbacks.still_current(); };
  auto check = [&] {
    if (!current())
      throw PlanError("Controller session changed; the previous probe transaction cannot continue");
    if (callbacks.check_stop)
      callbacks.check_stop();
  };
  auto stop_once = [&] {
    if (stop_attempted || !current())
      return false;
    stop_attempted = true; // Unknown STOP acknowledgement must never be retried here.
    controller.stop();
    return true;
  };
  auto now = [&] { return callbacks.now ? callbacks.now() : Clock::now(); };
  Vec3 position = initial;
  auto report = [&](std::string phase, std::string message, std::optional<bool> active = {}) {
    check();
    if (callbacks.update)
      callbacks.update({std::move(phase), std::move(message), position, active});
    check();
  };
  try {
    const auto settings = ProbeSettings::from_json(settings_json);
    settings.validate(!simulation);
    config.validate();
    finite_position(initial, "probe start position");
    finite_position(reference, "machine reference for probing");
    check();
    if (!callbacks.run_move)
      throw PlanError("Probe requires the serialized service motion callback");
    if (!config.enabled_axes[2])
      throw PlanError("Enable Z before probing");
    if (!simulation && !controller.capabilities().hybrid_probe)
      throw PlanError("This controller does not support latched hybrid probing");
    // One bounded hardware search is limited to 3200 pulses and about 55 seconds. A longer
    // search distance is covered by repeating bounded searches: each one ends stopped and
    // verified, and the next starts from there, until contact or the configured distance.
    // Lifting away from the plate needs no search speed: it moves up, never toward contact.
    const double lift_feed =
        std::max(settings.first_feed, std::min(probe_lift_feed, config.max_feed[2]));
    auto search_step = [&](double feed) {
      const double pulses = std::max(
          1., std::floor(std::min(3200., feed * 50. / 60. * config.steps_per_mm[2])));
      return pulses / config.steps_per_mm[2];
    };
    const auto rate_limit = std::min(config.max_feed[2], simulation ? 1000. : 60000. / config.steps_per_mm[2]);
    if (settings.first_feed > rate_limit || (settings.passes == 2 && settings.second_feed > rate_limit))
      throw PlanError("Probe feed exceeds this Z axis's bounded probe rate of " + decimal(rate_limit, 1) + " mm/min");
    const double low = initial[2] - settings.first_travel -
        (settings.passes == 2 ? settings.second_travel - settings.retract : 0.);
    const double high = initial[2] + std::max(settings.clearance, settings.passes == 2 ? settings.retract : 0.);
    if (config.soft_limits_enabled) {
      if (low < config.minimum[2] || high > config.maximum[2])
        throw PlanError("Z soft limit: probing needs room from " + decimal(low, 3) + " to " +
                        decimal(high, 3) + " mm; reposition before probing");
      for (unsigned axis = 0; axis < 2; ++axis)
        if (initial[axis] < config.minimum[axis] || initial[axis] > config.maximum[axis])
          throw PlanError("XY position is outside the soft limits");
    }
    std::optional<std::array<std::int32_t, 8>> inactive;
    unsigned controller_axes = 0;
    auto read_status = [&] {
      check();
      const auto status = controller.status();
      check();
      if (callbacks.refresh)
        callbacks.refresh();
      check();
      return status;
    };
    auto confirmed_position = [&](bool armed = true) {
      auto status = read_status();
      if (!status.connected || status.fault || status.armed != armed || status.streaming ||
          status.pending || status.held)
        throw PlanError("Probe controller state is not confirmed; work zero has not changed");
      if (!simulation && status.details.value("engine_state", -1) != (armed ? 3 : 0))
        throw PlanError(
            "Probe controller engine state is not confirmed; work zero has not changed");
      if (status.axes < 3 || status.axes > 8 || (controller_axes && status.axes != controller_axes))
        throw PlanError("Controller axis topology changed during probing");
      controller_axes = status.axes;
      for (unsigned axis = 0; axis < 3; ++axis) {
        const double actual = config.direction_sign(axis) *
                                  static_cast<double>(status.counts[axis]) /
                                  config.steps_per_mm[axis] -
                              reference[axis];
        if (std::abs(actual - position[axis]) > .51 / config.steps_per_mm[axis])
          throw PlanError("Controller counters differ from the probe position; review the "
                          "reference before probing");
      }
      if (inactive)
        for (unsigned axis = 3; axis < controller_axes; ++axis)
          if (status.all_counts[axis] != (*inactive)[axis])
            throw PlanError("Unused controller counters changed during probing");
      inactive = status.all_counts;
      return status;
    };
    auto tick = [&](std::chrono::milliseconds duration) {
      check();
      if (callbacks.wait)
        callbacks.wait(duration);
      else
        std::this_thread::sleep_for(std::min(duration, 10ms));
      check();
    };
    auto pause = [&](std::chrono::milliseconds duration) {
      const auto deadline = now() + duration;
      while (now() < deadline) {
        confirmed_position();
        tick(std::min(25ms, std::max(1ms, std::chrono::duration_cast<std::chrono::milliseconds>(
                                              deadline - now()))));
      }
    };
    auto planning_options = planning;
    planning_options.enforce_limits = config.soft_limits_enabled;
    const auto prior_service = planning.service;
    const auto prior_cancel = planning.cancelled;
    planning_options.service = [&] {
      check();
      controller.status();
      if (callbacks.refresh)
        callbacks.refresh();
      if (prior_service)
        prior_service();
      check();
    };
    planning_options.cancelled = [&] {
      check();
      return prior_cancel && prior_cancel();
    };
    // Searches/retracts address machine coordinates, independent of the
    // selected fixture and stored tool-table compensation.
    auto make_move = [&](double target, double feed) {
      check();
      if (!std::isfinite(target))
        throw PlanError("Invalid probe target");
      if (config.soft_limits_enabled &&
          (target < config.minimum[2] || target > config.maximum[2]))
        throw PlanError("Probe clearance exceeds the Z soft limit");
      return planner::plan("G21G90G1Z" + decimal(target) + "F" + decimal(feed) + '\n', config,
                           position, Vec3{}, planning_options);
    };
    auto move_z = [&](double target, double feed, const std::string &phase) {
      auto job = make_move(target, feed);
      confirmed_position();
      report(phase, "Moving to the checked clearance");
      if (callbacks.before_motion)
        callbacks.before_motion();
      check();
      callbacks.run_move(job);
      check();
      position = job->end;
      confirmed_position();
      report(phase, "Checked movement completed");
    };
    confirmed_position();
    Json mapping{{"pin_number", settings.pin_number},
                 {"active_low", settings.active_low},
                 {"raw_z_direction", -config.direction_sign(2)},
                 {"input_verified", false}};
    if (!simulation) {
      const auto configured_stop = finite_value(config.hardware, "spindle_stop_delay",
                                                finite_value(config.spindle_setup, "stop_delay", 15));
      if (configured_stop < 0 || configured_stop > 120)
        throw PlanError("Invalid reviewed spindle stop delay");
      // The spindle is commanded OFF before every probe. The coast-down wait is only owed
      // for a spindle that was running recently; the service knows how much is left.
      const double stop_seconds =
          callbacks.spindle_stop_remaining
              ? std::clamp(callbacks.spindle_stop_remaining(), 0., configured_stop)
              : configured_stop;
      controller.spindle(0, 0);
      report("Spindle off", stop_seconds > 0 ? "Spindle output is off; waiting for it to stop"
                                             : "Spindle output is off");
      auto remaining =
          std::chrono::milliseconds(static_cast<std::int64_t>(std::ceil(stop_seconds * 1000)));
      while (remaining > 0ms) {
        report("Spindle off", "Waiting for spindle stop: " +
                                  std::to_string((remaining.count() + 999) / 1000) + " s");
        const auto interval = std::min(remaining, 1000ms);
        pause(interval);
        remaining -= interval;
      }
      report("Check input", settings.require_contact_test
                ? "Touch, then release the plate; the machine remains still"
                : "Checking that the probe input is open before the search");
      auto active = [&] {
        confirmed_position();
        check();
        auto value = controller.probe_input(mapping);
        check();
        return flag(value, "active");
      };
      if (active())
        throw PlanError("Probe is already active. Separate the plate and tool before starting. "
                        "If they are apart, check the input polarity in Contact test.");
      if (settings.require_contact_test) for (bool desired : {true, false}) {
        report("Check input",
               desired ? "Touch the plate to the tool by hand" : "Release the plate from the tool",
               !desired);
        const auto deadline = now() + 20s;
        unsigned stable = 0;
        bool shown = !desired;
        while (stable < 5) {
          const bool seen = active();
          if (seen != shown) {
            // Publish every change so the operator's contact lamp follows the plate live.
            shown = seen;
            report("Check input",
                   desired ? "Touch the plate to the tool by hand"
                           : "Release the plate from the tool",
                   seen);
          }
          stable = seen == desired ? stable + 1 : 0;
          if (now() >= deadline)
            throw PlanError("Probe touch/release check timed out; no motion was sent");
          tick(25ms);
        }
        report("Check input", desired ? "Contact seen" : "Release seen", desired);
      }
      auto approach_remaining = std::chrono::milliseconds(static_cast<std::int64_t>(std::ceil(settings.start_delay_s * 1000)));
      while (approach_remaining > 0ms) {
        report("Ready",
               "Place the plate on the workpiece; Z starts in " +
                   decimal(approach_remaining.count() / 1000., 1) + " s.",
               false);
        auto interval = std::min(approach_remaining, 1000ms);
        pause(interval);
        approach_remaining -= interval;
      }
      if (active())
        throw PlanError(
            "Probe is touching before the search; reposition the plate and start again");
      confirmed_position();
      mapping["input_verified"] = true;
    } else
      report("Check input", "Simulated touch and release verified", false);
    const double simulated_contact =
        finite_value(settings_json, "simulation_contact", initial[2] - 12.);
    std::array<Vec3, 2> contacts{};
    Json captures = Json::array();
    for (unsigned index = 0; index < settings.passes; ++index) {
      check();
      const double travel = index == 0 ? settings.first_travel : settings.second_travel;
      const double feed = index == 0 ? settings.first_feed : settings.second_feed;
      const double target = position[2] - travel;
      const std::string phase = "Touch " + std::to_string(index + 1);
      report(phase,
             "Z search up to " + decimal(travel, 1) + " mm at " + decimal(feed, 1) + " mm/min",
             false);
      if (simulation) {
        if (!(target <= simulated_contact && simulated_contact < position[2]))
          throw PlanError("No simulated probe contact; work zero has not changed");
        move_z(simulated_contact, feed, phase);
        contacts[index] = position;
      } else {
        for (double searched = 0.;;) {
          const double segment_target =
              position[2] - std::min(travel - searched, search_step(feed));
          auto job = make_move(segment_target, feed);
          std::vector<planner::Frame> frames;
          std::uint64_t budget = 0;
          {
            auto reader = job->frames();
            planner::Frame frame;
            while (reader.next(frame)) {
              // Plans are logical machine pulses. Convert at the controller
              // boundary, just as Core::run_plan does for ordinary movement.
              const auto downward = frame.delta[2];
              if (frame.delta[0] || frame.delta[1] || downward > 0 || downward < -1 ||
                  frame.spindle || frame.rpm)
                throw PlanError("Invalid non-Z or output event in bounded probe trajectory");
              budget += static_cast<std::uint64_t>(-downward);
              if (budget > 3200 || frames.size() >= 60'000)
                throw PlanError("Bounded probe trajectory exceeds the reviewed pulse/frame budget");
              frame.delta[2] *= config.direction_sign(2);
              frames.push_back(frame);
              if (frames.size() % 256 == 0) {
                check();
                controller.status();
                if (callbacks.refresh)
                  callbacks.refresh();
              }
            }
            if (budget < 1)
              throw PlanError("Probe trajectory contains no downward pulses");
            confirmed_position();
            if (callbacks.before_motion)
              callbacks.before_motion();
            check();
            controller.probe_start(mapping, frames, static_cast<unsigned>(budget));
            const auto deadline = now() + std::chrono::seconds(60);
            Json result;
            for (;;) {
              check();
              result = controller.probe_step();
              check();
              if (!flag(result, "pending"))
                break;
              if (now() >= deadline)
                throw PlanError("Probe search timed out; work zero has not changed");
              if (callbacks.refresh)
                callbacks.refresh();
              tick(1ms);
            }
            if (!flag(result, "stop_confirmed") || !flag(result, "positions_verified"))
              throw PlanError("Probe stop/position was not confirmed; review the machine reference");
            captures.push_back(result);
            const auto stopped = counters(result, "stopped", controller_axes);
            const auto latched = counters(result, "latched", controller_axes);
            for (unsigned axis = 0; axis < 3; ++axis)
              position[axis] = config.direction_sign(axis) * static_cast<double>(stopped[axis]) /
                                   config.steps_per_mm[axis] -
                               reference[axis];
            for (unsigned axis = 0; axis < 2; ++axis)
              if (std::abs(position[axis] - initial[axis]) > .51 / config.steps_per_mm[axis])
                throw PlanError("Probe stopped with an unexpected XY counter change");
            if (position[2] < segment_target - .51 / config.steps_per_mm[2] ||
                position[2] > job->start[2] + .51 / config.steps_per_mm[2])
              throw PlanError("Probe stopped outside the reviewed search envelope");
            confirmed_position(false);
            if (!flag(result, "triggered")) {
              if (position[2] > segment_target + .51 / config.steps_per_mm[2])
                throw PlanError("No probe contact: the search stopped before its checked "
                                "distance; work zero has not changed");
              searched += job->start[2] - position[2];
              if (travel - searched < .5 / config.steps_per_mm[2])
                throw PlanError("No probe contact within " + decimal(travel, 1) +
                                " mm; work zero has not changed");
              // This bounded search ended stopped and verified, without contact. Enable
              // motion again and continue downward from here.
              check();
              if (callbacks.rearm)
                callbacks.rearm();
              else
                controller.arm();
              check();
              confirmed_position();
              report(phase,
                     "No contact yet · searched " + decimal(searched, 1) + " of " +
                         decimal(travel, 1) + " mm",
                     false);
              continue;
            }
            for (unsigned axis = 0; axis < 3; ++axis)
              contacts[index][axis] = config.direction_sign(axis) *
                                          static_cast<double>(latched[axis]) /
                                          config.steps_per_mm[axis] -
                                      reference[axis];
            for (unsigned axis = 0; axis < 2; ++axis)
              if (std::abs(contacts[index][axis] - initial[axis]) > .51 / config.steps_per_mm[axis])
                throw PlanError("Probe latch moved an unexpected axis");
            if (contacts[index][2] < segment_target - .51 / config.steps_per_mm[2] ||
                contacts[index][2] > job->start[2] + .51 / config.steps_per_mm[2])
              throw PlanError("Probe latch lies outside the reviewed search");
            if (contacts[index][2] < position[2] - .51 / config.steps_per_mm[2])
              throw PlanError("Probe stop/latch order is inconsistent with a downward search");
            for (unsigned axis = 3; axis < controller_axes; ++axis)
              if (latched[axis] != (*inactive)[axis] || stopped[axis] != (*inactive)[axis])
                throw PlanError("Unused controller counters changed during probing");
            check();
            if (callbacks.rearm)
              callbacks.rearm();
            else
              controller.arm();
            check();
            confirmed_position();
          }
          break;
        }
      }
      report(phase, "Contact at machine Z " + decimal(contacts[index][2], 3) + " mm", true);
      if (index == 0 && settings.passes == 2) {
        move_z(contacts[0][2] + settings.retract, lift_feed, "Retract");
        if (!simulation && flag(controller.probe_input(mapping), "active"))
          throw PlanError("Probe stayed active after retract; work zero has not changed");
      }
    }
    const double difference = settings.passes == 2 ? std::abs(contacts[1][2] - contacts[0][2]) : 0.;
    if (settings.passes == 2 && difference > settings.agreement)
      throw PlanError("Touches differ by " + decimal(difference, 3) +
                      " mm (limit " + decimal(settings.agreement, 3) + "); work zero has not changed. If the "
                    "touches are fine, raise Max difference in Settings > Probe.");
    const auto &last_contact = contacts[settings.passes - 1];
    move_z(last_contact[2] + settings.clearance, lift_feed, "Clearance");
    confirmed_position();
    if (!simulation && flag(controller.probe_input(mapping), "active"))
      throw PlanError("Probe remained active after clearance; work zero has not changed");
    check();
    if (!stop_once())
      throw PlanError("Controller session changed before the final probe stop");
    auto stopped = confirmed_position(false);
    if (!stopped.stop_confirmed || !controller.diagnostics().stop_confirmed)
      throw PlanError("Final probe STOPPED state is not confirmed; work zero has not changed");
    check();
    ProbeResult result{
        contacts[0], contacts[1],
        position,    last_contact[2] - *settings.plate_thickness - settings.tool_length,
        difference,  simulation, std::move(captures), settings.passes};
    report("Complete", std::string(settings.passes == 2 ? "Both touches agree; ready to save " : "Single touch verified; ready to save ") + config.active_fixture + " Z", false);
    check();
    return result;
  } catch (...) {
    try {
      stop_once();
    } catch (...) {
    }
    try {
      if (callbacks.update)
        callbacks.update({"Aborted",
                          "Work zero has not changed. Review the position before further motion.",
                          position,
                          {}});
    } catch (...) {
    }
    throw;
  }
}

} // namespace contour::service
