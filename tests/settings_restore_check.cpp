// Offline support tool: builds a "restore approved controller settings" import file and proves
// it against the same pure validation the Controller mapping page and the service use.
// It never discovers, connects to or writes a controller.
//
//   settings_restore_check <controller-snapshot.json> <machine.json> <output-import.json>
//
// <controller-snapshot.json> is a full settings readback (the "snapshot" of a
// controller_settings_read result). The output is a ContourCNC.PoKeysSettings file whose wiring,
// polarity and limit values are the approved ones saved in machine.json.
#include <contour/controllers/pokeys_configuration.hpp>
#include <fstream>
#include <iostream>
#include <sstream>

using contour::domain::Json;

static Json read_json(const char *path) {
  std::ifstream file(path, std::ios::binary);
  if (!file)
    throw std::runtime_error(std::string("Cannot read ") + path);
  std::stringstream text;
  text << file.rdbuf();
  auto content = text.str();
  if (content.rfind("\xEF\xBB\xBF", 0) == 0)
    content.erase(0, 3);
  return Json::parse(content);
}

int main(int argc, char **argv) {
  try {
    if (argc != 4) {
      std::cerr << "Usage: settings_restore_check snapshot.json machine.json output.json\n";
      return 2;
    }
    using namespace contour::controllers;
    const auto current = read_json(argv[1]);
    const auto machine = read_json(argv[2]);
    const auto hardware = machine.at("hardware");
    const auto approved = hardware.at("approval_snapshot");
    auto mapping = hardware;
    mapping["probe_pin"] = machine.value("probe_setup", Json::object()).value("pin_number", 19u);

    // The same helper the "Restore approved settings" window uses.
    const auto normalized = pokeys_restore_approved_settings(current, mapping);
    Json restored = Json::array();
    for (const auto &item : pokeys_settings_diff(current, normalized))
      restored.push_back(item.at("path"));

    // Exactly what Import does on the Controller mapping page, then what Apply validates.
    const auto text = export_pokeys_settings(normalized);
    const auto imported = import_pokeys_settings(text, current);
    const auto draft = validate_pokeys_settings_edit(current, imported, mapping);

    Json report{{"restored_fields", restored},
                {"changes_the_app_will_show", pokeys_settings_diff(current, draft)},
                {"coordinate_mapping_changes", pokeys_coordinate_mapping_changed(current, draft)},
                {"hardware_accessed", false}};
    try {
      report["approved_setup_matches_now"] =
          bool(match_pokeys_approval(current.at("configuration").at("core"), hardware, approved));
    } catch (const std::exception &e) {
      report["approved_setup_matches_now"] = e.what();
    }
    try {
      report["approved_setup_matches_after_restore"] =
          bool(match_pokeys_approval(draft.at("configuration").at("core"), hardware, approved));
    } catch (const std::exception &e) {
      report["approved_setup_matches_after_restore"] = e.what();
    }
    std::ofstream out(argv[3], std::ios::binary);
    out << text;
    if (!out)
      throw std::runtime_error("Cannot write the import file");
    std::cout << report.dump(2) << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAILED: " << e.what() << '\n';
    return 1;
  }
}
