#pragma once
#include <contour/domain/types.hpp>
#include <optional>
class QWidget;

namespace contour::ui {
class MachineSetupDialog;
void populate_pokeys_settings(MachineSetupDialog *dialog, const domain::Json &snapshot,
                              const domain::MachineConfig &profile);
std::optional<domain::MachineConfig> import_mach3_profile(QWidget *parent,
                                                          const domain::MachineConfig &current);
} // namespace contour::ui
