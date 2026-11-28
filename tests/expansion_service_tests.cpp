#include <contour/service.hpp>
#include <contour/projects.hpp>
#include <contour/programs/restart.hpp>
#include <QCoreApplication>
#include <QThread>
#include <iostream>
#include <mutex>

using namespace contour;
using namespace contour::domain;
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  unsigned checks = 0;
  try {
    if (argc < 3) throw std::runtime_error("Expected engine and isolated scratch paths");
    const auto scratch = path_from_utf8(argv[2]) / unique_id();
    MachineConfig config;
    config.tool_length_mode = "touch_off";
    persistence::Store(scratch).save_config(config);
    service::Options options;
    options.data = scratch;
    options.engine = path_from_utf8(argv[1]);
    options.simulation_only = true;
    // Exercise the real-time buffer contract. A 20x simulator can consume a
    // 64 ms batch within one Windows scheduling interval, creating an artificial
    // underrun unrelated to the project/tool-change behavior under test.
    options.simulation_speed = 1;
    std::mutex mutex;
    std::map<std::uint64_t, Json> results;
    std::size_t largest_snapshot{};
    service::Core core(options, [&](const ipc::Envelope &event) {
      std::lock_guard lock(mutex);
      if (event.kind == ipc::Kind::Result && event.body.value("status", "") != "Accepted")
        results[event.command] = event.body;
      if (event.kind == ipc::Kind::Telemetry)
        largest_snapshot = std::max(largest_snapshot, std::size_t(ipc::encode(event).size()));
    });
    core.start();
    auto require = [&](bool good, const std::string &why) {
      if (!good) throw std::runtime_error(why);
      ++checks;
    };
    std::uint64_t id{};
    auto send = [&](Json body, bool motion = false, bool applied = true) {
      const auto s = core.snapshot();
      ipc::Envelope e{ipc::Kind::Command, core.boot(), s.at("generation").get<std::uint64_t>(),
                      s.at("operation").get<std::uint64_t>(), ++id, std::move(body)};
      require(core.enqueue(e), "Command admission failed");
      if (motion) {
        auto activate = e;
        activate.command = ++id;
        activate.operation = e.command;
        activate.body = {{"action", "activate"}};
        require(core.enqueue(activate), "Activation admission failed");
      }
      auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
      Json result;
      while (std::chrono::steady_clock::now() < deadline) {
        core.heartbeat();
        app.processEvents();
        {
          std::lock_guard lock(mutex);
          if (results.contains(e.command)) { result = results.at(e.command); break; }
        }
        QThread::msleep(1);
      }
      require(!result.is_null(), "Timed out: " + core.snapshot().dump());
      require(result.value("status", "") == (applied ? "Applied" : "Rejected"), result.dump());
      core.acknowledge(e.command);
      return result;
    };
    send({{"action", "connect"}, {"provider", "simulation"}});
    send({{"action", "home"}, {"position", {10., 10., -10.}}});
    send({{"action", "reset"}});
    const auto home_reference = core.snapshot().at("reference");
    const auto before = core.snapshot().at("machine");
    send({{"action", "diagnostics_read"}}, false, false);
    require(core.snapshot().at("machine") == before && core.snapshot().at("armed") == true,
            "Diagnostic scan changed armed session");

    send({{"action", "toolchange_park"}, {"safe_z_mm", 0.}, {"x_mm", 0.},
          {"y_mm", 0.}, {"feed_mm_min", 600.}}, true);
    require(core.snapshot().at("machine") == Json::array({0., 0., 0.}), "Park endpoint wrong");
    require(core.snapshot().at("toolchange").at("active") == true, "Park not retained");
    send({{"action", "toolchange_return_z"}}, true, false);
    require(core.snapshot().at("machine") == Json::array({0., 0., 0.}), "Unqualified Z return moved");
    send({{"action", "toolchange_confirm_length"}}, false, false);
    // New cutter touch-off changes the work Z transform. Return must use it.
    send({{"action", "work_set"}, {"axis", 2}, {"value", 10.}});
    send({{"action", "toolchange_confirm_length"}, {"touch_off_confirmed", true}});
    send({{"action", "toolchange_return_xy"}}, true);
    require(core.snapshot().at("machine") == Json::array({10., 10., 0.}), "XY return lowered Z");
    send({{"action", "toolchange_return_z"}}, true);
    require(core.snapshot().at("machine") == Json::array({10., 10., -20.}),
            "Z return ignored the new tool work offset");
    require(core.snapshot().at("reference") == home_reference, "Tool change changed Home");

    const auto file = scratch / "guitar.nc";
    const auto project_file = scratch / "guitar.contour-project";
    const std::string source = "G21G90G94\nG1X11Y11Z-5F600\nG1X10Y10Z-10\nM2\n";
    persistence::durable_bytes(file, source);
    config = MachineConfig::from_json(core.snapshot().at("config"));
    const auto reference = core.snapshot().at("reference");
    auto project = projects::make_project("Offline two-sided guitar");
    projects::Operation op;
    op.id = unique_id(); op.title = "Front rough"; op.setup_id = project.setups.front().id;
    op.source = projects::identify_source(file, project_file);
    op.context = {{"config_signature", planner::config_signature(config)}, {"fixture", "G54"},
                  {"tool", 0}, {"air_run", true}, {"physical", false}, {"reference", reference}};
    project.operations.push_back(op);
    projects::save_project(project_file, project);
    planner::PlanOptions planning;
    planning.engine_path = options.engine;
    planning.cache_directory = scratch / "test-preview";
    auto start = as_vec3(core.snapshot().at("machine"), "start");
    auto plan = planner::plan(source, config, start, config.get_work_offset(), planning);
    Json request{{"action", "run"}, {"path", path_to_utf8(file)}, {"source_hash", plan->source_hash},
          {"config_signature", plan->config_signature}, {"preview_start", start},
          {"project_path", path_to_utf8(project_file)}, {"project_operation_id", op.id},
          {"project_revision", project.revision},
          {"project_operation_fingerprint", projects::operation_fingerprint(project, 0)}};
    auto obsolete = request;
    obsolete["project_revision"] = project.revision + 1;
    auto rejected = send(obsolete, true, false);
    require(rejected.at("message").get<std::string>().find("Project changed") != std::string::npos,
            "Stale project revision did not reject at its review boundary");
    require(core.snapshot().at("machine") == Json(start), "Stale project moved");
    auto suffix = request;
    suffix["from_line"] = 2u;
    suffix["original_start"] = start;
    rejected = send(suffix, true, false);
    require(projects::load_project(project_file).operations.front().status == projects::OperationStatus::Pending,
            "Suffix-only request marked a new project operation complete");
    send(request, true);
    const auto saved = projects::load_project(project_file);
    require(saved.operations.front().status == projects::OperationStatus::Complete,
            "Completed cycle not durably marked complete in its project");
    require(core.snapshot().at("project").at("automatic_advance") == false, "Queue auto-advanced");

    // A reviewed restart can finish its suffix without certifying the omitted
    // prefix or advancing the operation queue. Construct a durable interrupted
    // record so the fixture does not depend on racing a simulated Stop.
    const auto interrupted_file = scratch / "interrupted.contour-project";
    auto interrupted_project = projects::make_project("Interrupted operation recovery");
    auto interrupted_op = op;
    interrupted_op.id = unique_id();
    interrupted_op.setup_id = interrupted_project.setups.front().id;
    interrupted_op.source = projects::identify_source(file, interrupted_file);
    interrupted_project.operations.push_back(interrupted_op);
    auto following_op = interrupted_op;
    following_op.id = unique_id();
    following_op.title = "Next operation must remain pending";
    following_op.setup_id = interrupted_project.setups.back().id;
    interrupted_project.operations.push_back(following_op);
    projects::begin_operation(interrupted_project, 0, interrupted_file, interrupted_op.context);
    projects::finish_operation(interrupted_project, 0, false,
                              {{"stop_confirmed", true}, {"original_start", start},
                               {"last_submitted_line", 2}, {"outcome", "Interrupted fixture"}});
    projects::save_project(interrupted_file, interrupted_project);
    const auto reviewed_interrupted = projects::load_project(interrupted_file);
    require(reviewed_interrupted.operations.front().status == projects::OperationStatus::Interrupted,
            "Interrupted project fixture did not survive reopen");
    const unsigned restart_line = 3;
    const auto restart = programs::restart_point(*plan, restart_line, config, config.get_work_offset());
    const auto offset = config.get_work_offset();
    // Leave the machine away from the restart point: the restart must approach it by itself
    // (lift, move, spindle, lower) instead of refusing.
    send({{"action", "mdi"},
          {"source", "G21G90G94\n" + config.active_fixture + "G1X" +
                         std::to_string(restart.position[0] - offset[0] + 3.) +
                         "Y" + std::to_string(restart.position[1] - offset[1] + 2.) +
                         "Z" + std::to_string(restart.position[2] - offset[2] - 1.) + "F600\nM2\n"}}, true);
    {
      const auto away = core.snapshot().at("machine").get<Vec3>();
      require(std::abs(away[0] - restart.position[0]) > 1. && std::abs(away[2] - restart.position[2]) > .5,
              "Simulation did not leave the reviewed suffix start");
    }
    require(core.snapshot().at("reference") == reference &&
                planner::config_signature(MachineConfig::from_json(core.snapshot().at("config"))) ==
                    plan->config_signature,
            "Restart positioning changed Home or reviewed configuration");
    auto resumed_request = request;
    resumed_request["project_path"] = path_to_utf8(interrupted_file);
    resumed_request["project_operation_id"] = interrupted_op.id;
    resumed_request["project_revision"] = reviewed_interrupted.revision;
    resumed_request["project_operation_fingerprint"] =
        projects::operation_fingerprint(reviewed_interrupted, 0);
    resumed_request["from_line"] = restart_line;
    resumed_request["original_start"] = start;
    {
      // The approach the operator confirmed was computed from where the machine stood; if it has
      // moved since, the restart is refused instead of taking a path nobody saw.
      auto moved = resumed_request;
      auto elsewhere = core.snapshot().at("machine").get<Vec3>();
      elsewhere[0] += 1.;
      moved["approach_from"] = elsewhere;
      const auto refused = send(moved, true, false);
      require(refused.at("message").get<std::string>().find("moved after you confirmed") != std::string::npos,
              "A restart confirmed from another position was not refused");
      resumed_request["approach_from"] = core.snapshot().at("machine");
    }
    send(resumed_request, true);
    {
      const auto ended = core.snapshot().at("machine").get<Vec3>();
      for (unsigned axis = 0; axis < 3; ++axis)
        require(std::abs(ended[axis] - plan->end[axis]) < 1e-6,
                "The restart did not approach its start point and finish where the program ends");
    }
    const auto after_suffix = projects::load_project(interrupted_file);
    const auto &suffix_operation = after_suffix.operations.front();
    require(suffix_operation.status == projects::OperationStatus::Interrupted &&
                core.snapshot().at("project").at("status") == "Interrupted",
            "Finished suffix incorrectly certified the entire project operation");
    require(suffix_operation.recovery.at("segment_completed") == true &&
                suffix_operation.recovery.at("whole_operation_run") == false &&
                suffix_operation.recovery.at("stop_confirmed") == true,
            "Durable suffix evidence lost its segment-only completion qualification");
    require(suffix_operation.recovery.at("original_start") == Json(start) &&
                suffix_operation.recovery.at("start_line") == restart_line,
            "Project suffix lost its original program start or selected restart line");
    require(after_suffix.operations[1].status == projects::OperationStatus::Pending &&
                core.snapshot().at("project").at("automatic_advance") == false,
            "Finished suffix advanced the project queue");
    require(core.snapshot().at("machine") == Json(plan->end) &&
                core.snapshot().at("reference") == reference,
            "Project suffix changed Home or missed the full program endpoint");

    const auto tool_file = scratch / "tool-one.nc";
    const auto tool_project_file = scratch / "wrong-tool.contour-project";
    const auto tool_source = std::string("T1 M6\n") + source;
    persistence::durable_bytes(tool_file, tool_source);
    auto tool_project = projects::make_project("Wrong tool fixture");
    op.id = unique_id(); op.setup_id = tool_project.setups.front().id;
    op.source = projects::identify_source(tool_file, tool_project_file);
    tool_project.operations.push_back(op);
    projects::save_project(tool_project_file, tool_project);
    auto tool_plan = planner::plan(tool_source, config, start, config.get_work_offset(), planning);
    auto wrong_tool = request;
    wrong_tool["path"] = path_to_utf8(tool_file); wrong_tool["source_hash"] = tool_plan->source_hash;
    wrong_tool["project_path"] = path_to_utf8(tool_project_file);
    wrong_tool["project_operation_id"] = op.id;
    wrong_tool["project_revision"] = tool_project.revision;
    wrong_tool["project_operation_fingerprint"] = projects::operation_fingerprint(tool_project, 0);
    auto mismatched = send(wrong_tool, true, false);
    require(mismatched.at("message").get<std::string>().find("tool word") != std::string::npos,
            "Contradictory project tool metadata reached execution");
    send({{"action", "mdi"}, {"source", "G21G90G1X10Y10Z-10F600\nM2"}}, true);
    const auto recovery = persistence::Store(scratch / "simulation").recovery();
    require(recovery.at("kind") == "program" && recovery.at("source_hash") == plan->source_hash,
            "Positioning hid the last program recovery record");
    send({{"action", "stop"}});
    auto changed = MachineConfig::from_json(core.snapshot().at("config"));
    changed.hardware["spindle_stop_delay"] = 12.;
    const auto old_reference = core.snapshot().at("reference");
    const auto old_trust = core.snapshot().at("reference_trust");
    send({{"action", "settings"}, {"config", changed.to_json()},
          {"expected_revision", core.snapshot().at("revision")}});
    require(core.snapshot().at("reference") == old_reference &&
            core.snapshot().at("reference_trust") == old_trust,
            "Spindle-only settings invalidated Home");
    require(core.snapshot().at("diagnostics").at("inputs_live") == false,
            "Idle input snapshot mislabeled live");
    core.shutdown();
    { std::lock_guard lock(mutex); require(largest_snapshot < ipc::NormalLimit, "Telemetry unbounded"); }
    std::cout << checks << " expansion service checks passed; simulation only\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "After " << checks << " checks: " << error.what() << '\n';
    return 1;
  }
}
