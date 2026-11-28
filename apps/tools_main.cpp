#include <contour/persistence.hpp>
#include <contour/planner/plan.hpp>
#include <contour/controllers/controller.hpp>
#include <contour/platform/dynamic_library.hpp>
#include <contour/platform/names.hpp>
#include <QCoreApplication>
#include <QCommandLineParser>
#include <QFile>
#include <iostream>

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  QCommandLineParser parser;
  parser.addHelpOption();
  for (auto name : {"import", "data", "preflight", "engine", "output", "inspect-library"})
    parser.addOption(QCommandLineOption(QStringList(name), name, "value"));
  parser.process(app);
  try {
    if (parser.isSet("inspect-library")) {
      auto library = std::filesystem::absolute(
          std::filesystem::path(parser.value("inspect-library").toStdWString()));
      // Construction validates ABI and sibling DLL resolution. It allocates
      // an empty context only; no discovery, connection or SDK I/O occurs.
      auto controller = contour::controllers::make_pokeys(library);
      auto result = contour::domain::Json{
          {"library_loaded", true},
          {"abi_contract", 10},
          {"hardware_accessed", false},
          {"capabilities", controller->capabilities().json()},
          {"bridge_sha256", contour::domain::file_sha256(contour::domain::path_to_utf8(library))},
          {"sdk_sha256", contour::domain::file_sha256(contour::domain::path_to_utf8(
                             library.parent_path() /
                             contour::platform::shared_library_file_name("PoKeysLib")))}};
      std::cout << result.dump(2) << '\n';
      if (parser.isSet("output"))
        contour::persistence::durable_json(parser.value("output").toStdWString(), result);
      return 0;
    }
    const auto appdir = QCoreApplication::applicationDirPath();
    auto data = parser.isSet("data") ? parser.value("data") : appdir + "/data";
    contour::persistence::Store store(std::filesystem::path(data.toStdWString()));
    if (parser.isSet("import")) {
      auto report = store.import_legacy(parser.value("import").toStdWString());
      std::cout << contour::domain::Json{{"copied_files", report.at("files").size()},
                                         {"hardware_accessed", false}}
                       .dump()
                << '\n';
      return 0;
    }
    if (parser.isSet("preflight")) {
      QFile source(parser.value("preflight"));
      if (!source.open(QIODevice::ReadOnly) || source.size() > 32 * 1024 * 1024)
        throw std::runtime_error("Cannot read G-code or file exceeds 32 MiB");
      auto config = store.load_config();
      contour::planner::PlanOptions options;
      options.engine_path =
          (parser.isSet("engine")
               ? parser.value("engine")
               : appdir + "/" + contour::platform::executable_file_name("contour-engine"))
              .toStdWString();
      options.cache_directory = store.root() / "preflight";
      options.enforce_limits = false;
      options.allow_limit_preview = true;
      auto plan = contour::planner::plan(source.readAll().toStdString(), config, {0, 0, 0},
                                         config.get_work_offset(), options);
      auto result = plan->summary();
      std::cout << result.dump(2) << '\n';
      if (parser.isSet("output"))
        contour::persistence::durable_json(parser.value("output").toStdWString(), result);
      return 0;
    }
    throw std::runtime_error("Choose --import, --preflight or --inspect-library");
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
