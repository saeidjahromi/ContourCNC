#include "pokeys_configuration.hpp"
#include <contour/controllers/pokeys_configuration.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>
#include <set>
#include <algorithm>

namespace contour::controllers {
using domain::Json;
namespace {
template <class Config, class Visit> void fields(Config &c, Visit visit) {
#define FIELD(k) visit(#k, c.k)
  FIELD(abi);
  FIELD(axes);
  FIELD(generator);
  FIELD(charge_pump);
  FIELD(emergency_pin);
  FIELD(emergency_polarity);
  FIELD(enable_state_mask);
  FIELD(failsafe_ticks);
  FIELD(failsafe_peripherals);
  FIELD(pin_count);
  FIELD(pwm_count);
  FIELD(pwm_period);
  FIELD(axis_config);
  FIELD(switch_config);
  FIELD(signal_options);
  FIELD(enable_pin);
  FIELD(enable_inverted);
  FIELD(home_pin);
  FIELD(limit_negative_pin);
  FIELD(limit_positive_pin);
  FIELD(soft_min);
  FIELD(soft_max);
  FIELD(max_speed);
  FIELD(max_acceleration);
  FIELD(max_deceleration);
  FIELD(pin_function);
  FIELD(pwm_enabled);
  FIELD(pwm_pin_number);
  FIELD(pwm_duty);
  FIELD(failsafe_io);
  FIELD(failsafe_pwm);
  FIELD(failsafe_poextbus);
  FIELD(pwm_clock_hz);
  FIELD(pe_relay_outputs);
  FIELD(pe_oc_outputs);
  FIELD(probe_filter);
  FIELD(fingerprint);
#undef FIELD
}
std::uint32_t fingerprint(const pkc_config &c) {
  auto bytes = reinterpret_cast<const unsigned char *>(&c);
  std::uint32_t hash = 2166136261u;
  for (std::size_t i = 0; i < offsetof(pkc_config, fingerprint); ++i)
    hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}
template <class T> T scalar(const Json &j, const char *name) {
  auto invalid = [&] {
    return std::runtime_error(std::string("Invalid controller field: ") + name);
  };
  if constexpr (std::is_floating_point_v<T>) {
    if (!j.is_number())
      throw invalid();
    double value = j.get<double>();
    auto result = static_cast<T>(value);
    if (!std::isfinite(value) || !std::isfinite(result) || double(result) != value)
      throw invalid();
    return result;
  } else {
    if (!j.is_number_integer())
      throw invalid();
    if (j.is_number_unsigned()) {
      auto value = j.get<std::uint64_t>();
      if (value > std::uint64_t(std::numeric_limits<T>::max()))
        throw invalid();
      return static_cast<T>(value);
    }
    auto value = j.get<std::int64_t>();
    if (value < std::numeric_limits<T>::min() || value > std::numeric_limits<T>::max())
      throw invalid();
    return static_cast<T>(value);
  }
}
pkc_config checked_config(const Json &j) {
  if (!j.is_object())
    throw std::runtime_error("Controller configuration is missing");
  pkc_config c{};
  std::size_t count = 0;
  fields(c, [&](const char *name, auto &value) {
    ++count;
    using T = std::remove_reference_t<decltype(value)>;
    const auto &source = j.at(name);
    if constexpr (std::is_array_v<T>) {
      if (!source.is_array() || source.size() != std::extent_v<T>)
        throw std::runtime_error(std::string("Invalid controller array: ") + name);
      for (std::size_t i = 0; i < std::extent_v<T>; ++i)
        value[i] = scalar<std::remove_extent_t<T>>(source[i], name);
    } else
      value = scalar<T>(source, name);
  });
  if (count != j.size() || c.abi != PKC_ABI || c.fingerprint != fingerprint(c))
    throw std::runtime_error("Controller snapshot layout or fingerprint is invalid");
  return c;
}
std::uint32_t gated_axis(std::uint32_t flags, unsigned axis, std::uint32_t controlled) {
  // Exactly arm_outputs(): PK_AC_ENABLED_MASKED; unused slots additionally
  // clear ENABLED, INTERNAL_PLANNER, POSITION_MODE and FAST_OUTPUT. Direction,
  // home direction and soft-limit bits remain part of the approval.
  return (flags | 0x80u) & ((controlled & (1u << axis)) ? 0xffu : ~0x4du);
}
bool forward_gating_hash(const pkc_config &base, std::uint32_t controlled, std::uint32_t wanted) {
  // Stop may have restored only a subset before a transfer failed. Enumerate
  // at most 256 exact forward variants. Without the reviewed full snapshot,
  // never erase dormant planner/position/fast modes to manufacture a match.
  for (unsigned subset = 0; subset < (1u << base.axes); ++subset) {
    auto candidate = base;
    bool ambiguous = false;
    for (unsigned axis = 0; axis < base.axes; ++axis) {
      if (subset & (1u << axis)) {
        if (!(controlled & (1u << axis)) && (base.axis_config[axis] & 0x4cu)) {
          ambiguous = true;
          break;
        }
        candidate.axis_config[axis] = gated_axis(base.axis_config[axis], axis, controlled);
      }
    }
    if (!ambiguous && fingerprint(candidate) == wanted)
      return true;
  }
  return false;
}
bool reviewed_gating_variant(const pkc_config &current, const pkc_config &reviewed,
                             std::uint32_t controlled, bool allow_erased_modes = true) {
  auto normalized = current;
  auto baseline = reviewed;
  const auto common = std::min(current.axes, reviewed.axes);
  // Slot count is the transport width, not the XYZ motor mapping. Firmware or
  // other hosts may select six/eight slots. A full retained snapshot lets us
  // recognize unchanged XYZ without changing the board's count or the saved
  // coordinate basis. Never discard a configured extra motor or I/O mapping.
  auto blank_tail = [](pkc_config &c, unsigned axis) {
    if ((c.axis_config[axis] & ~0x80u) || c.switch_config[axis] ||
        c.signal_options[axis] || c.enable_pin[axis] || c.enable_inverted[axis] ||
        c.home_pin[axis] || c.limit_negative_pin[axis] || c.limit_positive_pin[axis])
      return false;
    c.axis_config[axis] = 0;
    c.soft_min[axis] = c.soft_max[axis] = 0;
    c.max_speed[axis] = c.max_acceleration[axis] = c.max_deceleration[axis] = 0;
    return true;
  };
  if (current.axes != reviewed.axes) {
    for (unsigned axis = common; axis < 8; ++axis)
      if (!blank_tail(normalized, axis) || !blank_tail(baseline, axis))
        return false;
    normalized.axes = baseline.axes = common;
  }
  for (unsigned axis = 0; axis < common; ++axis) {
    const auto approved = baseline.axis_config[axis];
    if (normalized.axis_config[axis] != approved) {
      if (normalized.axis_config[axis] != gated_axis(approved, axis, controlled) ||
          (!allow_erased_modes && !(controlled & (1u << axis)) && (approved & 0x4cu)))
        return false;
    }
    normalized.axis_config[axis] = approved;
    // Tuning of a wholly disabled, unused slot cannot affect an XYZ run.
    // Its flags, switch/output wiring and polarity still compare exactly.
    if (!(controlled & (1u << axis)) && !(approved & ~0x80u)) {
      normalized.soft_min[axis] = baseline.soft_min[axis] = 0;
      normalized.soft_max[axis] = baseline.soft_max[axis] = 0;
      normalized.max_speed[axis] = baseline.max_speed[axis] = 0;
      normalized.max_acceleration[axis] = baseline.max_acceleration[axis] = 0;
      normalized.max_deceleration[axis] = baseline.max_deceleration[axis] = 0;
    }
  }
  normalized.fingerprint = fingerprint(normalized);
  baseline.fingerprint = fingerprint(baseline);
  return std::memcmp(&normalized, &baseline, sizeof(baseline)) == 0;
}
} // namespace
Json pokeys_configuration_json(const pkc_config &c) {
  Json result = Json::object();
  fields(c, [&](const char *name, const auto &value) { result[name] = value; });
  return result;
}
Json prepared_pokeys_configuration(const Json &snapshot, const Json &mapping) {
  auto wanted = checked_config(snapshot);
  const auto controlled = scalar<std::uint32_t>(mapping.at("controlled_axes_mask"),
                                               "controlled_axes_mask");
  if (wanted.axes < 3 || wanted.axes > 8 || controlled != 7)
    throw std::runtime_error("Invalid XYZ controller configuration");
  for (unsigned axis = 0; axis < wanted.axes; ++axis)
    if (controlled & (1u << axis))
      wanted.axis_config[axis] &= ~0x0cu; // INTERNAL_PLANNER | POSITION_MODE
  const int channel = scalar<int>(mapping.at("pwm_channel"), "pwm_channel");
  if (channel < -1 || channel >= 6)
    throw std::runtime_error("Invalid reviewed PWM channel");
  wanted.failsafe_ticks = 3;
  wanted.failsafe_peripherals |= 8;
  if (channel >= 0) {
    const auto frequency =
        scalar<std::uint32_t>(mapping.at("pwm_frequency_hz"), "pwm_frequency_hz");
    if (frequency != 20000 || !wanted.pwm_clock_hz || wanted.pwm_clock_hz % frequency)
      throw std::runtime_error("Controller PWM clock does not support the reviewed frequency");
    wanted.failsafe_peripherals |= 4;
    wanted.failsafe_pwm[channel] = 0;
    wanted.pwm_duty[channel] = 0;
    wanted.pwm_enabled[channel] = 1;
    wanted.pwm_period = wanted.pwm_clock_hz / frequency;
    const int output = scalar<int>(mapping.at("enable_pe_output"), "enable_pe_output");
    if (output < -1 || output > 7)
      throw std::runtime_error("Invalid reviewed spindle run output");
    const bool active_high = mapping.at("enable_active_high").get<bool>();
    if (output >= 0) {
      auto mask = 1u << output;
      wanted.pe_oc_outputs = (wanted.pe_oc_outputs & ~mask) | (active_high ? 0u : mask);
    }
    auto safe_pin = [&](const char *name, bool level) {
      auto pin = scalar<std::uint32_t>(mapping.at(name), name);
      if (pin > 55 || pin > wanted.pin_count)
        throw std::runtime_error(std::string("Invalid reviewed output pin: ") + name);
      if (pin) {
        wanted.failsafe_peripherals |= 1;
        auto mask = 1u << ((pin - 1) % 8);
        auto &byte = wanted.failsafe_io[(pin - 1) / 8];
        byte = (byte & ~mask) | (level ? mask : 0u);
      }
    };
    safe_pin("enable_pin", !active_high);
    const auto cw = scalar<std::uint32_t>(mapping.at("cw_level"), "cw_level");
    if (cw > 1)
      throw std::runtime_error("Invalid reviewed spindle direction level");
    safe_pin("direction_pin", cw != 0);
  }
  wanted.fingerprint = fingerprint(wanted);
  return pokeys_configuration_json(wanted);
}
unsigned pokeys_review_direction_mask(const Json &snapshot, const Json &mapping) {
  const auto current = checked_config(snapshot);
  const auto software = scalar<unsigned>(mapping.value("direction_invert_mask", Json(0u)),
                                          "direction_invert_mask");
  if (software > 7 || current.axes < 3 || current.axes > 8)
    throw std::runtime_error("Invalid XYZ direction calibration");
  if (!mapping.contains("approval_snapshot"))
    return software; // No earlier hardware basis: do not invent a calibration.
  const auto previous = checked_config(mapping.at("approval_snapshot"));
  if (previous.axes < 3 || previous.axes > 8 ||
      previous.fingerprint != scalar<unsigned>(mapping.at("fingerprint"), "fingerprint"))
    throw std::runtime_error("Saved motor-direction basis does not match its controller approval");
  unsigned changed = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (current.axis_config[axis] > 255 || previous.axis_config[axis] > 255)
      throw std::runtime_error("Invalid controller axis flags");
    if ((current.axis_config[axis] ^ previous.axis_config[axis]) & 2u)
      changed |= 1u << axis;
  }
  return software ^ changed;
}
std::optional<Json> match_pokeys_approval(const Json &snapshot, const Json &mapping,
                                          const Json &reviewed_snapshot) {
  const auto current = checked_config(snapshot);
  const auto axes = scalar<std::uint32_t>(mapping.at("axes"), "axes");
  const auto controlled =
      scalar<std::uint32_t>(mapping.at("controlled_axes_mask"), "controlled_axes_mask");
  const auto saved = scalar<std::uint32_t>(mapping.at("fingerprint"), "fingerprint");
  if (axes < 3 || axes > 8 || current.axes < 3 || current.axes > 8 || controlled != 7)
    return std::nullopt;
  for (auto flags : current.axis_config)
    if (flags > 255)
      throw std::runtime_error("Invalid controller axis flags");
  const auto prepared_json = prepared_pokeys_configuration(snapshot, mapping);
  const auto prepared = checked_config(prepared_json);
  if (!reviewed_snapshot.is_null()) {
    const auto reviewed = checked_config(reviewed_snapshot);
    if (reviewed.fingerprint != saved || reviewed.axes != axes)
      throw std::runtime_error("Retained controller snapshot does not match the saved approval");
    for (auto flags : reviewed.axis_config)
      if (flags > 255)
        throw std::runtime_error("Invalid retained controller axis flags");
    const auto approved_json = prepared_pokeys_configuration(reviewed_snapshot, mapping);
    const auto approved = checked_config(approved_json);
    if (reviewed_gating_variant(prepared, approved, controlled))
      return approved_json;
    // A formerly reviewed runtime-gated snapshot may meet the base configuration
    // again after reboot. Match the entire snapshot in this direction too, but
    // do not invent discarded dormant mode bits. Retain the recovered base so
    // subsequent reconnects can recognize its exact gating variants.
    if (reviewed_gating_variant(approved, prepared, controlled, false)) {
      auto recovered = approved;
      for (unsigned axis = 0; axis < std::min(approved.axes, prepared.axes); ++axis)
        recovered.axis_config[axis] = prepared.axis_config[axis];
      recovered.fingerprint = fingerprint(recovered);
      return pokeys_configuration_json(recovered);
    }
    return std::nullopt;
  }
  // A hash alone cannot establish equivalence across different packet widths.
  if (current.axes != axes)
    return std::nullopt;
  if (forward_gating_hash(current, controlled, saved) ||
      forward_gating_hash(prepared, controlled, saved))
    return prepared_json;
  return std::nullopt;
}
namespace {
template <class S, class Visit> void settings_meta(S &s, Visit visit) {
#define F(k) visit(#k,s.k)
  F(abi); F(schema); F(serial); F(basic_encoders); F(fast_encoders); F(ultra_encoders);
  F(matrix_supported); F(keyboard_mapping); F(matrix_triggered_mapping); F(ponet_supported);
  F(postep_available); F(pin_capabilities);
#undef F
}
template <class S, class Visit> void settings_fields(S &s, Visit visit) {
#define F(k) visit(#k,s.k)
  F(home_speed); F(home_return_speed); F(home_algorithm); F(home_backoff);
  F(filter_home); F(filter_negative); F(filter_positive); F(mpg_encoder); F(mpg_divider); F(mpg_multiplier);
  F(encoder_options); F(encoder_a); F(encoder_b); F(encoder_a_key); F(encoder_a_modifier);
  F(encoder_b_key); F(encoder_b_modifier); F(fast_configuration); F(fast_options);
  F(ultra_configuration); F(ultra_options); F(ultra_filter);
  F(matrix_configuration); F(matrix_rows); F(matrix_columns); F(matrix_scan_decimation);
  F(matrix_row_pin); F(matrix_column_pin); F(matrix_macro); F(matrix_key); F(matrix_modifier);
  F(matrix_triggered); F(matrix_key_up); F(matrix_modifier_up);
#undef F
}
std::uint32_t settings_hash(const pkc_settings &s) {
  auto b=reinterpret_cast<const unsigned char *>(&s);
  std::uint32_t h=2166136261u;
  for(std::size_t i=0;i<offsetof(pkc_settings,fingerprint);++i) h=(h^b[i])*16777619u;
  return h;
}
template <class T> void decode_field(const Json &object,const char *name,T &value) {
  const auto &j=object.at(name);
  if constexpr(std::is_array_v<T>) {
    if(!j.is_array() || j.size()!=std::extent_v<T>)
      throw std::runtime_error(std::string("Wrong settings array size: ")+name);
    for(std::size_t i=0;i<std::extent_v<T>;++i) value[i]=scalar<std::remove_extent_t<T>>(j[i],name);
  } else value=scalar<T>(j,name);
}
void require(bool ok,const std::string &message) {
  if(!ok) throw std::runtime_error(message);
}
void differences(const Json &a,const Json &b,const std::string &path,Json &out) {
  if(a==b) return;
  if(a.is_object() && b.is_object()) {
    for(auto it=a.begin();it!=a.end();++it) {
      require(b.contains(it.key()),"A controller setting was removed: "+it.key());
      differences(it.value(),b.at(it.key()),path+"/"+it.key(),out);
    }
    require(a.size()==b.size(),"Unknown controller settings are not accepted");
  } else if(a.is_array() && b.is_array() && a.size()==b.size()) {
    for(std::size_t i=0;i<a.size();++i) differences(a[i],b[i],path+"/"+std::to_string(i),out);
  } else out.push_back({{"path",path},{"before",a},{"after",b}});
}
std::set<std::string> conflicts(const pkc_settings &s,const Json &mapping) {
  std::map<unsigned,std::set<std::string>> uses;
  std::set<std::string> result;
  auto claim=[&](unsigned pin,std::string role) {
    if(!pin) return;
    if(pin>s.core.pin_count) { result.insert(role+" uses unavailable pin "+std::to_string(pin)); return; }
    uses[pin].insert(std::move(role));
  };
  for(unsigned i=0;i<s.core.axes;++i) {
    const auto label="axis "+std::to_string(i);
    const auto flags=s.core.switch_config[i];
    // Combined switches intentionally share one electrical input on this axis.
    if(flags&1) claim(s.core.limit_negative_pin[i],label+((flags&8)?" home/limit-":" limit-"));
    if(flags&2) claim(s.core.limit_positive_pin[i],label+((flags&16)?" home/limit+":" limit+"));
    if(flags&4) claim(s.core.home_pin[i],label+((flags&8)?" home/limit-":(flags&16)?" home/limit+":" home"));
    claim(s.core.enable_pin[i],label+" enable output");
  }
  // EmergencyInputPin is a firmware selector, not a physical pin number.
  // Only disabled/default are unambiguous here. Custom routing is blocked
  // from edits below rather than guessed from its raw selector.
  if(s.core.emergency_pin==1) claim(52,"Default E-stop input");
  for(unsigned i=0;i<6;++i) if(s.core.pwm_enabled[i]) claim(s.core.pwm_pin_number[i],"PWM "+std::to_string(i));
  for(unsigned i=0;i<s.basic_encoders;++i) if(s.encoder_options[i]&1) {
    claim(s.encoder_a[i]+1,"encoder "+std::to_string(i)+" A");
    claim(s.encoder_b[i]+1,"encoder "+std::to_string(i)+" B");
  }
  if(s.matrix_configuration) {
    for(unsigned i=0;i<s.matrix_rows && i<16;++i) claim(s.matrix_row_pin[i]+1,"matrix row "+std::to_string(i));
    for(unsigned i=0;i<s.matrix_columns && i<8;++i) claim(s.matrix_column_pin[i]+1,"matrix column "+std::to_string(i));
  }
  if(mapping.value("pwm_channel",-1)>=0) {
    claim(mapping.value("pwm_pin_number",0u),"PWM "+std::to_string(mapping.at("pwm_channel").get<int>()));
    claim(mapping.value("enable_pin",0u),"spindle run output");
    claim(mapping.value("direction_pin",0u),"spindle direction output");
  }
  if(mapping.contains("probe_pin")) claim(mapping.at("probe_pin").get<unsigned>(),"probe input");
  for(const auto &[pin,roles]:uses) {
    if(roles.size()>1) {
      std::string message="Pin "+std::to_string(pin)+" is shared by ";
      for(const auto &role:roles) message+=role+"; ";
      result.insert(message);
    }
  }
  return result;
}
} // namespace

Json pokeys_settings_json(const pkc_settings &s,const Json &identity) {
  Json caps=Json::object(),ext=Json::object();
  settings_meta(s,[&](const char *name,const auto &v){caps[name]=v;});
  settings_fields(s,[&](const char *name,const auto &v){ext[name]=v;});
  return {{"schema",1},{"provider","pokeys"},{"identity",identity},{"capabilities",caps},
          {"configuration",{{"core",pokeys_configuration_json(s.core)},{"extended",ext}}},
          {"fingerprint",s.fingerprint}};
}
pkc_settings checked_pokeys_settings(const Json &j,bool edited) {
  require(j.is_object() && (j.size()==6 || (j.size()==7 && j.contains("backlash"))) && j.dump().size()<=131072 &&
          j.at("schema")==1 && j.at("provider")=="pokeys","Invalid PoKeys settings document");
  // Optional read-only inventory is outside the existing approval fingerprint.
  // Older exports remain valid; live compensation registers are not settings.
  if(j.contains("backlash")) {
    const auto &b=j.at("backlash");
    require(b.is_object() && b.at("available").is_boolean(),"Invalid backlash readback");
    if(b.at("available").get<bool>()) {
      require(b.size()==6,"Unknown backlash readback field");
      pkc_backlash values{};
      decode_field(b,"enabled_raw",values.enabled_raw);
      decode_field(b,"max_speed_raw",values.max_speed_raw);
      decode_field(b,"half_width_pulses",values.half_width_pulses);
      decode_field(b,"acceleration_pulses_ms2",values.acceleration_pulses_ms2);
      decode_field(b,"register_pulses",values.register_pulses);
      require(values.enabled_raw<=255 && values.max_speed_raw<=255,"Invalid backlash control byte");
      for(unsigned i=0;i<8;++i)
        require(values.half_width_pulses[i]<=65535 && values.acceleration_pulses_ms2[i]<=255 &&
                values.register_pulses[i]>=-32768 && values.register_pulses[i]<=32767,
                "Invalid backlash axis readback");
    } else require(b.size()==2 && b.at("reason").is_string(),"Invalid unavailable backlash readback");
  }
  pkc_settings s{};
  const auto &caps=j.at("capabilities"), &config=j.at("configuration"), &ext=config.at("extended");
  require(config.size()==2 && caps.is_object() && ext.is_object(),"Invalid PoKeys settings sections");
  std::size_t count=0;
  settings_meta(s,[&](const char *name,auto &v){decode_field(caps,name,v);++count;});
  require(count==caps.size(),"Unknown settings capability field"); count=0;
  settings_fields(s,[&](const char *name,auto &v){decode_field(ext,name,v);++count;});
  require(count==ext.size(),"Unknown extended settings field");
  auto core=config.at("core");
  if(edited) {
    pkc_config c{};
    fields(c,[&](const char *name,auto &v){decode_field(core,name,v);});
    core["fingerprint"]=fingerprint(c);
  }
  s.core=checked_config(core);
  require(s.abi==PKC_ABI && s.schema==1 && s.serial && s.core.axes>=1 && s.core.axes<=8 &&
          s.core.pin_count<=55 && s.basic_encoders<=25,"Unsupported PoKeys settings layout");
  require(j.at("identity").is_object() && j.at("identity").at("serial")==s.serial,
          "Settings identity does not match controller serial");
  s.fingerprint=settings_hash(s);
  if(!edited) require(j.at("fingerprint")==s.fingerprint,"PoKeys settings fingerprint mismatch");
  return s;
}
Json pokeys_settings_diff(const Json &before,const Json &after) {
  checked_pokeys_settings(before);
  auto target=checked_pokeys_settings(after,true);
  Json result=Json::array();
  auto a=before.at("configuration"), b=pokeys_settings_json(target,after.at("identity")).at("configuration");
  a["core"].erase("fingerprint"); b["core"].erase("fingerprint");
  differences(a,b,"/configuration",result);
  return result;
}
Json validate_pokeys_settings_edit(const Json &before,const Json &after,const Json &mapping) {
  const auto a=checked_pokeys_settings(before), b=checked_pokeys_settings(after,true);
  require(before.at("identity")==after.at("identity") && before.at("capabilities")==after.at("capabilities"),
          "Controller identity and capabilities cannot be edited/imported");
  require(before.value("backlash",Json{})==after.value("backlash",Json{}),
          "Backlash readback cannot be edited or imported; use the official utility for compensation settings");
  const std::set<std::string> coreAllowed{"pin_function","axis_config","switch_config","signal_options",
    "home_pin","limit_negative_pin","limit_positive_pin","enable_pin","enable_inverted","soft_min","soft_max",
    "max_speed","max_acceleration","max_deceleration","probe_filter","emergency_polarity","failsafe_ticks",
    "failsafe_peripherals","failsafe_io","failsafe_pwm","failsafe_poextbus"};
  const std::set<std::string> extAllowed{"home_speed","home_return_speed","home_algorithm","home_backoff",
    "filter_home","filter_negative","filter_positive","encoder_options","encoder_a","encoder_b",
    "encoder_a_key","encoder_a_modifier","encoder_b_key","encoder_b_modifier","matrix_configuration",
    "matrix_rows","matrix_columns","matrix_scan_decimation","matrix_row_pin","matrix_column_pin",
    "matrix_macro","matrix_key","matrix_modifier","matrix_triggered","matrix_key_up","matrix_modifier_up"};
  for(const auto &item:pokeys_settings_diff(before,after)) {
    const auto path=item.at("path").get<std::string>();
    const bool core=path.rfind("/configuration/core/",0)==0;
    const auto start=core?20u:24u;
    const auto end=path.find('/',start);
    const auto field=path.substr(start,end==std::string::npos?end:end-start);
    require(field!="emergency_pin","E-stop selector uses firmware encoding; configure it with the official PoKeys utility");
    require((core?coreAllowed:extAllowed).contains(field),"This setting requires the official utility: "+path);
    if(a.core.emergency_pin>1) {
      static const std::set<std::string> routing{"pin_function","home_pin","limit_negative_pin","limit_positive_pin",
        "enable_pin","switch_config","encoder_options","encoder_a","encoder_b","matrix_configuration",
        "matrix_rows","matrix_columns","matrix_row_pin","matrix_column_pin"};
      require(!routing.contains(field),"Custom E-stop selector is not decoded here; review pin routing in the official PoKeys utility");
    }
    if(field.rfind("encoder_",0)==0) require(a.basic_encoders>0,"Basic encoders unavailable");
    if(field.rfind("matrix_",0)==0) require(a.matrix_supported>0,"Matrix keyboard unavailable");
    if(field=="matrix_macro" || field=="matrix_key" || field=="matrix_modifier" ||
       field=="encoder_a_key" || field=="encoder_b_key" || field=="encoder_a_modifier" || field=="encoder_b_modifier")
      require(a.keyboard_mapping>0,"USB key mapping unavailable on this device");
    if(field=="matrix_triggered" || field=="matrix_key_up" || field=="matrix_modifier_up")
      require(a.matrix_triggered_mapping>0,"Triggered matrix mapping unavailable");
    if(end!=std::string::npos) {
      const auto index=std::stoul(path.substr(end+1));
      if(field.rfind("encoder_",0)==0) require(index<a.basic_encoders,"Encoder slot unavailable");
      if(field=="pin_function") require(index<a.core.pin_count,"Pin unavailable");
      if((core && field!="pin_function" && field!="failsafe_io" && field!="failsafe_pwm" && field!="failsafe_poextbus") ||
         (!core && field.rfind("encoder_",0)!=0 && field.rfind("matrix_",0)!=0))
        require(index<a.core.axes,"Axis slot unavailable");
    }
  }
  for(unsigned i=0;i<b.core.pin_count;++i) if(a.core.pin_function[i]!=b.core.pin_function[i]) {
    auto f=b.core.pin_function[i],base=f&127u;
    require(f<=255 && (base==0 || base==2 || base==8 || base==32 || base==64) &&
            (!base || (a.pin_capabilities[i]&base)) && (!(f&128u)||base==2||base==32) &&
            !(a.core.pin_function[i]&4u),"Pin "+std::to_string(i+1)+": unsupported function or output commissioning required");
    for(unsigned channel=0;channel<6;++channel)
      require(!b.core.pwm_enabled[channel] || b.core.pwm_pin_number[channel]!=i+1,"An enabled PWM pin cannot be reassigned");
    if(mapping.value("pwm_channel",-1)>=0)
      require(mapping.value("pwm_pin_number",0u)!=i+1,"The assigned spindle PWM pin cannot be reassigned");
  }
  for(unsigned i=0;i<b.core.axes;++i) {
    require(((a.core.axis_config[i]^b.core.axis_config[i])&~18u)==0 && b.core.signal_options[i]<=3 &&
            b.core.switch_config[i]<=255 && b.core.enable_inverted[i]<=1,"Invalid motor mode/polarity bits");
    for(auto pin:{b.core.home_pin[i],b.core.limit_negative_pin[i],b.core.limit_positive_pin[i],b.core.enable_pin[i]})
      require(pin<=b.core.pin_count,"Axis pin outside controller range");
    require(b.home_speed[i]<=100 && b.home_return_speed[i]<=100 && b.home_algorithm[i]<=255 &&
            b.filter_home[i]<=255 && b.filter_negative[i]<=255 && b.filter_positive[i]<=255,
            "Homing/filter setting outside range");
    require(b.core.soft_min[i]<=b.core.soft_max[i] && b.core.max_speed[i]>=0 && b.core.max_speed[i]<=125 &&
            b.core.max_acceleration[i]>=0 && b.core.max_deceleration[i]>=0,"Invalid controller motor limits");
    auto input=[&](unsigned pin,bool enabled) {if(enabled && pin) require((b.core.pin_function[pin-1]&127u)==2,
       "A switch input must be configured as a digital input");};
    // Reject newly selected wrong roles without requiring unrelated old unused pins to change.
    auto changedPin=[&](unsigned pin){return pin && a.core.pin_function[pin-1]!=b.core.pin_function[pin-1];};
    if(a.core.home_pin[i]!=b.core.home_pin[i] || a.core.switch_config[i]!=b.core.switch_config[i] || changedPin(b.core.home_pin[i])) input(b.core.home_pin[i],b.core.switch_config[i]&4);
    if(a.core.limit_negative_pin[i]!=b.core.limit_negative_pin[i] || a.core.switch_config[i]!=b.core.switch_config[i] || changedPin(b.core.limit_negative_pin[i])) input(b.core.limit_negative_pin[i],b.core.switch_config[i]&1);
    if(a.core.limit_positive_pin[i]!=b.core.limit_positive_pin[i] || a.core.switch_config[i]!=b.core.switch_config[i] || changedPin(b.core.limit_positive_pin[i])) input(b.core.limit_positive_pin[i],b.core.switch_config[i]&2);
    if(a.core.enable_pin[i]!=b.core.enable_pin[i] && b.core.enable_pin[i])
      require((b.core.pin_function[b.core.enable_pin[i]-1]&127u)==4,"Axis-enable requires an existing digital output pin");
  }
  require(b.core.emergency_pin<=255 && b.core.emergency_polarity<=1 && b.core.probe_filter<=255,
          "Invalid E-stop selector, polarity or probe filter");
  if(b.core.emergency_pin==1 && b.core.pin_count>=52 && a.core.pin_function[51]!=b.core.pin_function[51])
    require((b.core.pin_function[51]&127u)==2,"The default E-stop requires digital input pin 52");
  if(a.core.failsafe_ticks!=b.core.failsafe_ticks || a.core.failsafe_peripherals!=b.core.failsafe_peripherals)
    require(b.core.failsafe_ticks>0 && b.core.failsafe_ticks<=3 && (b.core.failsafe_peripherals&8u) &&
            b.core.failsafe_peripherals<=15,"Failsafe must retain pulse-engine STOP within 300 ms");
  for(auto v:b.core.failsafe_io) require(v<=255,"Invalid digital failsafe byte");
  for(auto v:b.core.failsafe_poextbus) require(v<=255,"Invalid PoExtBus failsafe byte");
  for(unsigned i=0;i<6;++i) require(b.core.failsafe_pwm[i]<=100 &&
      (a.core.failsafe_pwm[i]==b.core.failsafe_pwm[i] || b.core.failsafe_pwm[i]==0),"Changed PWM failsafe must be OFF");
  const bool failsafeChanged = a.core.failsafe_ticks!=b.core.failsafe_ticks ||
      a.core.failsafe_peripherals!=b.core.failsafe_peripherals ||
      std::memcmp(a.core.failsafe_io,b.core.failsafe_io,sizeof(a.core.failsafe_io)) ||
      std::memcmp(a.core.failsafe_pwm,b.core.failsafe_pwm,sizeof(a.core.failsafe_pwm)) ||
      std::memcmp(a.core.failsafe_poextbus,b.core.failsafe_poextbus,sizeof(a.core.failsafe_poextbus));
  if(failsafeChanged && mapping.value("pwm_channel",-1)>=0) {
    const auto channel=mapping.at("pwm_channel").get<unsigned>();
    require(channel<6 && (b.core.failsafe_peripherals&12u)==12u && b.core.failsafe_pwm[channel]==0,
            "The mapped spindle requires PWM OFF and pulse-engine STOP on communication loss");
    const auto pin=mapping.value("enable_pin",0u);
    if(pin) {
      require(pin<=b.core.pin_count && (b.core.failsafe_peripherals&1u),"Spindle run output needs a digital-output failsafe");
      const bool safeLevel=(b.core.failsafe_io[(pin-1)/8]&(1u<<((pin-1)%8)))!=0;
      require(safeLevel!=mapping.value("enable_active_high",true),"Spindle run failsafe must remain OFF");
    }
  }
  for(unsigned i=0;i<25;++i) {
    require(b.encoder_options[i]<=255 && !(b.encoder_options[i]&8u) && b.encoder_a[i]<=255 && b.encoder_b[i]<=255 &&
            b.encoder_a_key[i]<=255 && b.encoder_b_key[i]<=255 && b.encoder_a_modifier[i]<=255 && b.encoder_b_modifier[i]<=255,
            "Invalid encoder configuration");
    if(b.encoder_options[i]&1) require(b.encoder_a[i]<b.core.pin_count && b.encoder_b[i]<b.core.pin_count &&
        b.encoder_a[i]!=b.encoder_b[i],"Encoder A/B need distinct available pins");
    if(b.encoder_options[i]&1) for(const auto pin:{b.encoder_a[i],b.encoder_b[i]})
      if(a.encoder_options[i]!=b.encoder_options[i] || a.encoder_a[i]!=b.encoder_a[i] || a.encoder_b[i]!=b.encoder_b[i] ||
         a.core.pin_function[pin]!=b.core.pin_function[pin])
        require((b.pin_capabilities[pin]&2u) && (b.core.pin_function[pin]&127u)==2,
                "Encoder channels must be configured as digital inputs on the Pins page");
  }
  const bool retainedDormantMatrix = !a.matrix_configuration && !b.matrix_configuration &&
      a.matrix_rows==b.matrix_rows && a.matrix_columns==b.matrix_columns;
  if(b.matrix_supported) require(b.matrix_configuration<=1 && b.matrix_scan_decimation<=255 &&
      (retainedDormantMatrix || (b.matrix_rows>=1 && b.matrix_rows<=16 &&
                               b.matrix_columns>=1 && b.matrix_columns<=8)),
      "Invalid matrix dimensions/options; enabling or changing the matrix needs 1–16 rows and 1–8 columns");
  for(unsigned i=0;i<16;++i) require(b.matrix_row_pin[i]<=255 && (!b.matrix_configuration || i>=b.matrix_rows ||
      b.matrix_row_pin[i]<b.core.pin_count),"Invalid matrix row pin");
  for(unsigned i=0;i<8;++i) require(b.matrix_column_pin[i]<=255 && (!b.matrix_configuration || i>=b.matrix_columns ||
      b.matrix_column_pin[i]<b.core.pin_count),"Invalid matrix column pin");
  for(unsigned i=0;i<128;++i) require(b.matrix_macro[i]<=1 && b.matrix_triggered[i]<=1 && b.matrix_key[i]<=255 &&
      b.matrix_modifier[i]<=255 && b.matrix_key_up[i]<=255 && b.matrix_modifier_up[i]<=255,"Invalid matrix key mapping");
  const auto previous=conflicts(a,mapping), proposed=conflicts(b,mapping);
  for(const auto &conflict:proposed) require(previous.contains(conflict),conflict);
  if(mapping.contains("probe_pin")) {
    const auto pin=mapping.at("probe_pin").get<unsigned>();
    if(pin && pin<=b.core.pin_count && a.core.pin_function[pin-1]!=b.core.pin_function[pin-1])
      require((b.core.pin_function[pin-1]&127u)==2,"The assigned probe pin must remain a digital input");
  }
  auto result=pokeys_settings_json(b,after.at("identity"));
  if(before.contains("backlash")) result["backlash"]=before.at("backlash");
  return result;
}
bool pokeys_coordinate_mapping_changed(const Json &before,const Json &after) {
  const auto a=checked_pokeys_settings(before),b=checked_pokeys_settings(after,true);
  if(a.serial!=b.serial || a.core.axes!=b.core.axes || a.core.generator!=b.core.generator) return true;
  for(unsigned i=0;i<3;++i) if(((a.core.axis_config[i]^b.core.axis_config[i])&2u) ||
      a.core.signal_options[i]!=b.core.signal_options[i]) return true;
  return false;
}
Json pokeys_restore_approved_settings(const Json &snapshot, const Json &mapping) {
  require(mapping.is_object() && mapping.contains("approval_snapshot") &&
              mapping.at("approval_snapshot").is_object(),
          "No approved controller settings are saved yet. Review the current settings instead.");
  const auto &approved = mapping.at("approval_snapshot");
  const auto now = checked_pokeys_settings(snapshot);
  const auto &current = snapshot.at("configuration").at("core");
  if (match_pokeys_approval(current, mapping, approved))
    return snapshot;
  const auto reviewed = checked_config(approved);
  const auto controlled =
      scalar<std::uint32_t>(mapping.at("controlled_axes_mask"), "controlled_axes_mask");
  // Slots beyond the narrower layout are not addressable in one of the two; leave them alone.
  const auto common = std::min<unsigned>(now.core.axes, reviewed.axes);
  auto target = snapshot;
  auto &core = target["configuration"]["core"];
  // Write as little as possible. Step/direction signal options (a coordinate-mapping decision
  // that invalidates Home) and E-stop polarity (a safety decision) are never restored here: if
  // they differ, the check below refuses and names them, and the operator reviews them.
  for (const char *key : {"switch_config", "home_pin", "limit_negative_pin", "limit_positive_pin",
                          "enable_pin", "enable_inverted"})
    for (unsigned axis = 0; axis < common; ++axis)
      core[key][axis] = approved.at(key).at(axis);
  // The approval ignores speed and soft-limit values of an unused, wholly disabled slot, so
  // leave those untouched: no write to an axis slot that cannot move.
  for (const char *key : {"soft_min", "soft_max", "max_speed", "max_acceleration",
                          "max_deceleration"})
    for (unsigned axis = 0; axis < common; ++axis)
      if ((controlled & (1u << axis)) || (reviewed.axis_config[axis] & ~0x80u))
        core[key][axis] = approved.at(key).at(axis);
  core["probe_filter"] = approved.at("probe_filter");
  const auto draft = validate_pokeys_settings_edit(snapshot, target, mapping);
  if (!match_pokeys_approval(draft.at("configuration").at("core"), mapping, approved)) {
    const auto wanted = prepared_pokeys_configuration(approved, mapping);
    const auto got = prepared_pokeys_configuration(draft.at("configuration").at("core"), mapping);
    std::string names;
    for (const auto &[key, value] : wanted.items())
      if (key != "fingerprint" && got.at(key) != value)
        names += (names.empty() ? "" : ", ") + key;
    throw std::runtime_error("The approved settings cannot be restored from here: " +
                             (names.empty() ? std::string("the controller layout") : names) +
                             " differ. Review the current settings instead.");
  }
  return draft;
}
std::string export_pokeys_settings(const Json &snapshot) {
  checked_pokeys_settings(snapshot);
  return Json{{"format","ContourCNC.PoKeysSettings"},{"version",1},{"snapshot",snapshot}}.dump(2)+"\n";
}
Json import_pokeys_settings(std::string_view text,const Json &current) {
  require(text.size()<=131072,"Settings file exceeds 128 KiB");
  const auto file=Json::parse(text);
  require(file.is_object() && file.size()==3 && file.at("format")=="ContourCNC.PoKeysSettings" &&
          file.at("version")==1,"Unsupported PoKeys settings export");
  const auto saved=file.at("snapshot"); checked_pokeys_settings(saved); checked_pokeys_settings(current);
  require(saved.at("identity")==current.at("identity") && saved.at("capabilities")==current.at("capabilities"),
          "Import belongs to a different controller or firmware/capability layout");
  auto target=current; target["configuration"]=saved.at("configuration");
  return validate_pokeys_settings_edit(current,target);
}
Json import_mach3_profile_values(const Json &values,const domain::MachineConfig &current) {
  require(values.is_object() && values.size()<=10000,"Invalid Mach3 profile values");
  auto config=current; Json accepted=Json::array(),ignored=Json::array();
  // Explicitly inspected Mach3 Preferences fields; velocity is units/second.
  require(values.contains("Units") && values.at("Units")==0,"Only Mach3 metric profiles (Units=0) are supported");
  for(auto it=values.begin();it!=values.end();++it) {
    if(it.key()=="Units") continue;
    bool known=false;
    for(unsigned axis=0;axis<3;++axis) {
      for(const auto &prefix:{std::string("Steps"),std::string("Vel"),std::string("Acc")}) {
        if(it.key()!=prefix+std::to_string(axis)) continue;
        require(it.value().is_number(),"Mach3 tuning value must be numeric");
        const auto v=it.value().get<double>(); require(std::isfinite(v) && v>0,"Mach3 tuning value must be positive");
        if(prefix=="Steps") config.steps_per_mm[axis]=v;
        if(prefix=="Vel") config.max_feed[axis]=v*60.;
        if(prefix=="Acc") config.acceleration[axis]=v;
        accepted.push_back(it.key()); known=true;
      }
    }
    if(!known) ignored.push_back(it.key());
  }
  config.validate();
  return {{"config",config.to_json()},{"imported",accepted},{"ignored",ignored},
          {"review_required",true},{"note","XYZ metric tuning only. Pins, plugins, macros, Home and work offsets are not imported."}};
}
} // namespace contour::controllers
