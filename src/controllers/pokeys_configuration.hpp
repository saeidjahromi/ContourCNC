#pragma once
#define PKC_API
#include "pokeys_bridge.h"
#include <contour/domain/types.hpp>

namespace contour::controllers {
domain::Json pokeys_configuration_json(const pkc_config &config);
domain::Json pokeys_settings_json(const pkc_settings &settings, const domain::Json &identity);
pkc_settings checked_pokeys_settings(const domain::Json &document, bool edited = false);
}
