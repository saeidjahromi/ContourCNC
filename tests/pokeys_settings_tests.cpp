#include <contour/controllers/controller.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QCoreApplication>
#include <QLibrary>
#include <iostream>
#include <future>
#include <fstream>
#include <cstddef>
#define PKC_API
#include "../native/pokeys_bridge.h"

using namespace contour;
using domain::Json;
namespace {
int checks=0;
void check(bool ok,const char *message){++checks;if(!ok)throw std::runtime_error(message);}
template <class F> void rejects(F fn){try{fn();}catch(const std::exception &){++checks;return;}throw std::runtime_error("Expected rejection");}
// Build a structurally valid raw-ABI request so direct tests exercise the native
// policy independently of C++ validation, rather than failing on its checksum.
void checksum(pkc_settings &s) {
  auto hash=[](const void *value,std::size_t bytes) {
    auto data=static_cast<const unsigned char *>(value);std::uint32_t h=2166136261u;
    for(std::size_t i=0;i<bytes;++i)h=(h^data[i])*16777619u;
    return h;
  };
  s.core.fingerprint=hash(&s.core,offsetof(pkc_config,fingerprint));
  s.fingerprint=hash(&s,offsetof(pkc_settings,fingerprint));
}
}
int main(int argc,char **argv) {
  QCoreApplication app(argc,argv);
  try {
    if(argc!=2)throw std::runtime_error("Expected mock DLL directory");
    auto root=std::filesystem::absolute(argv[1]);
    QLibrary mock(QString::fromStdWString((root/"PoKeysMock.dll").wstring()));
    if(!mock.load())throw std::runtime_error(mock.errorString().toStdString());
#define GET(T,n) auto n=reinterpret_cast<T>(mock.resolve(#n));if(!n)throw std::runtime_error("Missing mock " #n)
    GET(void(*)(),pkm_reset);GET(int(*)(),pkm_writes);GET(int(*)(),pkm_submits);GET(int(*)(),pkm_status_reads);
    GET(void(*)(),pkm_settings_fixture);GET(void(*)(int),pkm_settings_mismatch);GET(void(*)(int),pkm_probe_pin_function);
    GET(void(*)(int),pkm_state);GET(int(*)(),pkm_engine_state);GET(void(*)(int,int),pkm_axisconfig_at);GET(void(*)(int),pkm_axes);
    GET(void(*)(int),pkm_failsafe);GET(void(*)(int),pkm_failsafe_bits);
    GET(void(*)(int),pkm_emergency_pin);GET(void(*)(int,int,int),pkm_gpio);
    GET(void(*)(),pkm_setup_sentinels);GET(int(*)(int),pkm_setup_value);
    GET(void(*)(int),pkm_fail_event);
    GET(void(*)(int,int,int,int),pkm_backlash); GET(int(*)(),pkm_backlash_reads);
    GET(void(*)(std::uint32_t),pkm_minimum_read_timeout);GET(std::uint32_t(*)(),pkm_timeout);
    GET(void(*)(int,int,int),pkm_matrix_dimensions);
#undef GET
    pkm_reset();auto c=controllers::make_pokeys(root/"ContourPoKeysMock.dll");
    c->connect({{"ip","192.168.1.2"},{"serial",12345}});
    pkm_minimum_read_timeout(30);
    auto snapshot=c->settings_snapshot();
    check(snapshot.at("backlash").at("available")==true && snapshot.at("backlash").at("enabled_raw")==0,
          "Disabled compensation was not read back");
    check(pkm_timeout()==1000,"Settings read changed the 1 s command wait");
    pkm_minimum_read_timeout(0);
    const auto originalFingerprint=snapshot.at("fingerprint");
    pkm_backlash(1,12,-4,0);
    auto compensation=c->settings_snapshot();
    check(compensation.at("backlash").at("half_width_pulses")[0]==12 &&
          compensation.at("backlash").at("register_pulses")[0]==-4 &&
          compensation.at("fingerprint")==originalFingerprint,
          "Backlash readback corrupts motion approval or loses signed register");
    pkm_backlash(1,12,4,0);
    auto changedRegister=c->settings_snapshot();
    check(controllers::pokeys_settings_diff(compensation,changedRegister).empty() &&
          !controllers::pokeys_coordinate_mapping_changed(compensation,changedRegister),
          "Runtime compensation register invalidates settings or machine Home");
    rejects([&]{controllers::validate_pokeys_settings_edit(compensation,changedRegister);});
    auto legacy=compensation;legacy.erase("backlash");
    check(controllers::import_pokeys_settings(controllers::export_pokeys_settings(legacy),compensation)==compensation,
          "Legacy export cannot be imported without altering current readback");
    pkm_backlash(1,12,4,1);
    check(c->settings_snapshot().at("backlash").at("available")==false,
          "Unavailable compensation readback is reported as disabled");
    pkm_backlash(0,0,0,0);snapshot=c->settings_snapshot();
    check(pkm_writes()==0 && pkm_submits()==0,"Settings read wrote hardware");
    check(snapshot.dump().size()<16384,"Snapshot exceeds terminal result budget");
    auto mutation=snapshot;mutation["configuration"]["extended"]["encoder_options"][0]=1;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    pkm_settings_fixture();pkm_minimum_read_timeout(30);snapshot=c->settings_snapshot();
    {
      const auto restoreWrites=pkm_writes(),restoreSubmits=pkm_submits();
      // Another host program (Mach3's PoKeys plugin) rewrites switch, enable-polarity and speed
      // values. Restore builds a draft with only the approved values put back. Pure, no writes.
      const auto core=snapshot.at("configuration").at("core");
      Json mapping{{"serial",snapshot.at("identity").at("serial")},{"axes",core.at("axes")},
          {"controlled_axes_mask",7},{"pwm_channel",-1},{"enable_pe_output",-1},{"pwm_pin_number",0},
          {"enable_pin",0},{"direction_pin",0},{"enable_active_high",true},{"cw_level",1},
          {"pwm_frequency_hz",20000}};
      const auto approved=controllers::prepared_pokeys_configuration(core,mapping);
      mapping["fingerprint"]=approved.at("fingerprint");
      mapping["approval_snapshot"]=approved;
      check(controllers::pokeys_restore_approved_settings(snapshot,mapping)==snapshot,
            "Restore proposed a change although the controller matches the approval");
      auto foreign=snapshot;
      foreign["configuration"]["core"]["switch_config"][1]=68;
      foreign["configuration"]["core"]["enable_inverted"][2]=
          core.at("enable_inverted")[2].get<unsigned>()?0:1;
      foreign["configuration"]["core"]["max_speed"][0]=core.at("max_speed")[0].get<double>()/2;
      foreign=controllers::validate_pokeys_settings_edit(snapshot,foreign,mapping);
      check(!controllers::match_pokeys_approval(foreign.at("configuration").at("core"),mapping,approved),
            "Foreign host settings still matched the approval");
      const auto draft=controllers::pokeys_restore_approved_settings(foreign,mapping);
      check(bool(controllers::match_pokeys_approval(draft.at("configuration").at("core"),mapping,approved)),
            "Restored draft does not match the approval");
      check(controllers::pokeys_settings_diff(foreign,draft).size()==3 &&
            !controllers::pokeys_coordinate_mapping_changed(foreign,draft) &&
            controllers::validate_pokeys_settings_edit(foreign,draft,mapping)==draft,
            "Restore draft changes more than the foreign values or is not a valid edit");
      // A changed motor direction is a coordinate-mapping decision; restore refuses and names it.
      auto flipped=foreign;
      flipped["configuration"]["core"]["axis_config"][0]=core.at("axis_config")[0].get<unsigned>()^2u;
      flipped=controllers::validate_pokeys_settings_edit(snapshot,flipped,mapping);
      bool refused=false;
      try{controllers::pokeys_restore_approved_settings(flipped,mapping);}
      catch(const std::exception &e){refused=std::string(e.what()).find("axis_config")!=std::string::npos;}
      check(refused,"Restore accepted a changed motor direction or did not name it");
      // Step/direction options and E-stop polarity are decisions for the operator's review:
      // restore never writes them, refuses, and names the field.
      for(const char *field:{"signal_options","emergency_polarity"}) {
        auto decided=foreign;auto &value=decided["configuration"]["core"][field];
        if(value.is_array())value[0]=core.at(field)[0].get<unsigned>()^2u;
        else value=1u-core.at(field).get<unsigned>();
        decided=controllers::validate_pokeys_settings_edit(snapshot,decided,mapping);
        refused=false;
        try{controllers::pokeys_restore_approved_settings(decided,mapping);}
        catch(const std::exception &e){refused=std::string(e.what()).find(field)!=std::string::npos;}
        check(refused,"Restore changed step/direction options or E-stop polarity, or did not name it");
      }
      {
        // An unused, wholly disabled slot: the approval ignores its speed and soft limits, so
        // restore leaves them alone and writes nothing to that slot.
        const auto axisCount=core.at("axes").get<int>();pkm_axes(6);pkm_axisconfig_at(4,0);
        const auto base=c->settings_snapshot();const auto baseCore=base.at("configuration").at("core");
        auto dormantMapping=mapping;dormantMapping["axes"]=baseCore.at("axes");
        const auto dormantApproved=controllers::prepared_pokeys_configuration(baseCore,dormantMapping);
        dormantMapping["fingerprint"]=dormantApproved.at("fingerprint");
        dormantMapping["approval_snapshot"]=dormantApproved;
        auto other=base;
        other["configuration"]["core"]["max_speed"][4]=baseCore.at("max_speed")[4].get<double>()/2;
        other["configuration"]["core"]["soft_max"][4]=baseCore.at("soft_max")[4].get<int>()+1000;
        other["configuration"]["core"]["enable_inverted"][1]=baseCore.at("enable_inverted")[1].get<unsigned>()?0:1;
        other=controllers::validate_pokeys_settings_edit(base,other,dormantMapping);
        const auto narrow=controllers::pokeys_restore_approved_settings(other,dormantMapping);
        const auto changes=controllers::pokeys_settings_diff(other,narrow);
        check(changes.size()==1 && changes[0].at("path")=="/configuration/core/enable_inverted/1" &&
              bool(controllers::match_pokeys_approval(narrow.at("configuration").at("core"),dormantMapping,dormantApproved)),
              "Restore wrote to an unused disabled slot, or missed the value that matters");
        pkm_axes(axisCount);for(int i=0;i<8;++i)pkm_axisconfig_at(i,core.at("axis_config")[i].get<int>());
        check(c->settings_snapshot()==snapshot,"Dormant-slot fixture was not put back");
      }
      auto unapproved=mapping; unapproved.erase("approval_snapshot"); refused=false;
      try{controllers::pokeys_restore_approved_settings(foreign,unapproved);}
      catch(const std::exception &e){refused=std::string(e.what()).find("No approved")!=std::string::npos;}
      check(refused && pkm_writes()==restoreWrites && pkm_submits()==restoreSubmits,
            "Restore without a saved approval was not refused, or the helper wrote hardware");
    }
    check(pkm_timeout()==1000,"Peripheral settings read did not restore the 1 s command wait");
    pkm_minimum_read_timeout(0);
    const auto fixture=std::filesystem::current_path()/"test-data/pokeys-settings/snapshot.json";
    std::filesystem::create_directories(fixture.parent_path());
    {std::ofstream file(fixture);file<<snapshot.dump(2)<<'\n';if(!file)throw std::runtime_error("Cannot save mock UI snapshot fixture");}
    check(snapshot.at("capabilities").at("basic_encoders")==25 && snapshot.at("capabilities").at("matrix_supported")==1,
          "SDK capabilities not projected");
    check(snapshot.dump().size()<16384,"Full peripheral snapshot exceeds terminal result budget");
    auto text=controllers::export_pokeys_settings(snapshot);
    check(controllers::import_pokeys_settings(text,snapshot)==snapshot,"Export/import altered settings");
    mutation=Json::parse(text);mutation["snapshot"]["configuration"]["core"]["pin_function"][9]=2;
    rejects([&]{controllers::import_pokeys_settings(mutation.dump(),snapshot);});
    rejects([&]{controllers::import_pokeys_settings(std::string(131073,'x'),snapshot);});
    auto foreign=snapshot;foreign["identity"]["serial"]=555;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,foreign);});
    const auto writes=pkm_writes(), reads=pkm_status_reads();
    check(std::async(std::launch::async,[&]{try{c->idle_diagnostics();return false;}catch(...){return true;}}).get(),
          "Idle scan permitted outside owner thread");
    check(pkm_status_reads()==reads,"Idle cross-thread check happened after I/O");
    auto noChange=c->apply_settings({{"before",snapshot},{"after",snapshot}});
    check(noChange==snapshot && pkm_writes()==writes,"No-op settings transaction wrote hardware");
    mutation=snapshot;mutation["configuration"]["core"]["pwm_duty"][5]=100;
    const auto beforeReads=pkm_status_reads();
    rejects([&]{c->apply_settings({{"before",snapshot},{"after",mutation}});});
    check(pkm_writes()==writes && pkm_status_reads()==beforeReads,"Invalid document performed I/O before rejection");
    mutation=snapshot;mutation["configuration"]["extended"]["mpg_encoder"][0]=1;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][9]=true;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["unexpected"]=1;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["failsafe_ticks"]=10;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["emergency_pin"]=52;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["emergency_polarity"]=2;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["emergency_polarity"]=1;
    auto inverted=controllers::validate_pokeys_settings_edit(snapshot,mutation);
    check(inverted.at("configuration").at("core").at("emergency_polarity")==1,
          "E-stop inversion must be editable independently of routing");
    check(!controllers::pokeys_coordinate_mapping_changed(snapshot,inverted),
          "E-stop inversion must not discard the machine reference");
    mutation=snapshot;mutation["configuration"]["core"]["axis_config"][0]=5;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][9]=4;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["extended"]["encoder_options"][0]=1;
    mutation["configuration"]["extended"]["encoder_a"][0]=19;mutation["configuration"]["extended"]["encoder_b"][0]=20;
    // Enabled PWM channel 2 uses physical pin 20: conflict must reject.
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["extended"]["matrix_configuration"]=1;
    mutation["configuration"]["extended"]["matrix_rows"]=1;mutation["configuration"]["extended"]["matrix_columns"]=1;
    mutation["configuration"]["extended"]["matrix_row_pin"][0]=10;
    mutation["configuration"]["extended"]["matrix_column_pin"][0]=10;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][18]=130;
    check(!controllers::pokeys_coordinate_mapping_changed(snapshot,mutation),"Input inversion invalidated coordinate mapping");
    mutation["configuration"]["core"]["axis_config"][2]=3;
    check(controllers::pokeys_coordinate_mapping_changed(snapshot,mutation),"Motor direction change did not invalidate mapping");
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][9]=2;
    auto validated=controllers::validate_pokeys_settings_edit(snapshot,mutation);
    check(controllers::pokeys_settings_diff(snapshot,validated).size()==1,"Diff includes hashes or omits pin edit");
    auto counts=c->status().all_counts;
    auto after=c->apply_settings({{"before",snapshot},{"after",validated}});
    check(after==validated && pkm_writes()==writes+1 && c->status().all_counts==counts && pkm_submits()==0,
          "Pin setting did not verify without movement");
    snapshot=after;mutation=snapshot;mutation["configuration"]["extended"]["filter_home"][0]=5;
    after=c->apply_settings({{"before",snapshot},{"after",mutation}});
    check(after.at("configuration").at("extended").at("filter_home")[0]==5,"Homing filter was not applied");
    snapshot=after;mutation=snapshot;
    mutation["configuration"]["extended"]["encoder_options"][0]=3;
    mutation["configuration"]["extended"]["encoder_a"][0]=29;mutation["configuration"]["extended"]["encoder_b"][0]=30;
    mutation["configuration"]["core"]["pin_function"][29]=2;mutation["configuration"]["core"]["pin_function"][30]=2;
    after=c->apply_settings({{"before",snapshot},{"after",mutation}});
    check(after.at("configuration").at("extended").at("encoder_options")[0]==3,"Encoder was not applied");
    snapshot=after;mutation=snapshot;mutation["configuration"]["extended"]["matrix_configuration"]=1;
    mutation["configuration"]["extended"]["matrix_row_pin"][0]=40;mutation["configuration"]["extended"]["matrix_column_pin"][0]=41;
    after=c->apply_settings({{"before",snapshot},{"after",mutation}});
    check(after.at("configuration").at("extended").at("matrix_configuration")==1,"Matrix was not applied");
    const auto idle=c->idle_diagnostics();
    check(idle.at("pins").size()==55 && idle.at("source")=="explicit_disabled_scan","Idle input fields missing");
    auto statusReads=pkm_status_reads();auto backlashReads=pkm_backlash_reads();c->diagnostics();c->diagnostics();
    check(pkm_status_reads()==statusReads,"Cached diagnostics performed status scans");
    check(pkm_backlash_reads()==backlashReads,"Cached diagnostics queried compensation during runtime");
    pkm_state(100);
    check(c->idle_diagnostics().at("engine_state")==100,"Disabled limit-stop inputs cannot be diagnosed");
    auto faultRead=c->settings_snapshot();auto faultWrites=pkm_writes();
    check(c->apply_settings({{"before",faultRead},{"after",faultRead}})==faultRead,
          "Unchanged settings review rejected in a stopped limit state");
    auto faultEdit=faultRead;faultEdit["configuration"]["core"]["emergency_polarity"]=
        1u-faultRead.at("configuration").at("core").at("emergency_polarity").get<unsigned>();
    rejects([&]{c->apply_settings({{"before",faultRead},{"after",faultEdit}});});
    check(pkm_writes()==faultWrites,"Settings written while controller was limit-stopped");
    pkm_state(101);
    check(c->idle_diagnostics().at("engine_state")==101,"Disabled E-stop inputs cannot be diagnosed");
    check(c->settings_snapshot()==faultRead,"Read-only settings unavailable in known E-stop state");
    check(c->apply_settings({{"before",faultRead},{"after",faultRead}})==faultRead,
          "Unchanged settings review rejected in a stopped watchdog/E-stop state");
    check(pkm_writes()==faultWrites && pkm_engine_state()==101,
          "Read-only review cleared a fault or changed an output");
    {
      // Without watchdog protection an edit may not reset the emergency state. It is refused
      // before any write and reported as a refusal, not as an uncertain outcome.
      pkm_failsafe(0);
      const auto unprotected=c->settings_snapshot();auto unprotectedEdit=unprotected;
      unprotectedEdit["configuration"]["core"]["emergency_polarity"]=
          1u-unprotected.at("configuration").at("core").at("emergency_polarity").get<unsigned>();
      bool refused=false;
      try{c->apply_settings({{"before",unprotected},{"after",unprotectedEdit}});}
      catch(const controllers::SettingsRefused &e){refused=std::string(e.what()).find("watchdog is off")!=std::string::npos;}
      check(refused && pkm_writes()==faultWrites && pkm_engine_state()==101,
            "Unprotected emergency state was cleared, written, or not reported as a plain refusal");
      pkm_failsafe(2);
      // Protected emergency with no E-stop input assigned (this fixture): the edit first
      // performs Prepare's outputs-OFF reset, then writes and verifies.
      const auto cleared=c->apply_settings({{"before",faultRead},{"after",faultEdit}});
      check(cleared.at("configuration").at("core").at("emergency_polarity")==
                faultEdit.at("configuration").at("core").at("emergency_polarity") &&
            pkm_engine_state()==0 && pkm_writes()>faultWrites && pkm_submits()==0,
            "Protected watchdog emergency still blocks an operator-confirmed settings write");
      check(c->apply_settings({{"before",cleared},{"after",faultRead}}).at("configuration")==
                faultRead.at("configuration"),"Polarity fixture was not put back");
    }
    pkm_state(0);
    pkm_state(1);auto beforeWrites=pkm_writes();backlashReads=pkm_backlash_reads();
    rejects([&]{c->settings_snapshot();});
    check(pkm_backlash_reads()==backlashReads,"Compensation query sent while firmware was running");
    check(pkm_writes()==beforeWrites,"Running settings request wrote hardware");pkm_state(0);
    snapshot=c->settings_snapshot();mutation=snapshot;mutation["configuration"]["core"]["pin_function"][10]=2;
    pkm_probe_pin_function(130);beforeWrites=pkm_writes();
    rejects([&]{c->apply_settings({{"before",snapshot},{"after",mutation}});});
    check(pkm_writes()==beforeWrites,"Stale snapshot wrote configuration");
    snapshot=c->settings_snapshot();mutation=snapshot;mutation["configuration"]["core"]["pin_function"][9]=130;
    pkm_settings_mismatch(1);rejects([&]{c->apply_settings({{"before",snapshot},{"after",mutation}});});
    check(c->status().fault && !c->status().armed && pkm_submits()==0,"Readback failure did not leave disabled/faulted");
    check(c->settings_snapshot().at("configuration").at("core").at("pin_function")[9]==0,"Failure readback invents success");
    domain::MachineConfig profile;
    const auto imported=controllers::import_mach3_profile_values({{"Units",0},{"Steps0",160.},{"Vel0",66.67},{"Acc0",200.},{"Plugin","ignored"}},profile);
    check(imported.at("config").at("steps_per_mm")[0]==160. &&
          imported.at("config").at("max_feed")[0].get<double>()==66.67*60. &&
          imported.at("ignored").size()==1 && imported.at("review_required")==true,"Mach3 tuning import units/review mismatch");
    rejects([&]{controllers::import_mach3_profile_values({{"Units",1},{"Steps0",1.}},profile);});
    c->disconnect();

    // E-stop is an encoded selector, never a freely editable human pin number.
    pkm_reset();c->connect({{"ip","192.168.1.2"},{"serial",12345}});pkm_settings_fixture();
    pkm_emergency_pin(1);pkm_gpio(52,2,1);snapshot=c->settings_snapshot();
    check(controllers::validate_pokeys_settings_edit(snapshot,snapshot)==snapshot,
          "Default E-stop selector 1 was confused with physical pin 1");
    check(controllers::import_pokeys_settings(controllers::export_pokeys_settings(snapshot),snapshot)==snapshot,
          "Unchanged E-stop export cannot be imported");
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][51]=0;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["switch_config"][0]=4;
    mutation["configuration"]["core"]["home_pin"][0]=52;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    // These are genuine captured snapshots with valid hashes, not malformed imports.
    pkm_emergency_pin(52);auto custom=c->settings_snapshot();
    rejects([&]{controllers::import_pokeys_settings(controllers::export_pokeys_settings(custom),snapshot);});
    pkm_emergency_pin(1);pkm_gpio(52,0,1);auto wrongRole=c->settings_snapshot();
    rejects([&]{controllers::import_pokeys_settings(controllers::export_pokeys_settings(wrongRole),snapshot);});
    pkm_gpio(52,2,1);pkm_emergency_pin(42);snapshot=c->settings_snapshot();
    mutation=snapshot;mutation["configuration"]["core"]["pin_function"][9]=2;
    rejects([&]{controllers::validate_pokeys_settings_edit(snapshot,mutation);});
    mutation=snapshot;mutation["configuration"]["core"]["probe_filter"]=3;
    check(controllers::validate_pokeys_settings_edit(snapshot,mutation).at("configuration").at("core").at("probe_filter")==3,
          "An undecoded E-stop selector prevents unrelated filter review");
    pkm_gpio(10,2,0);auto customRoute=c->settings_snapshot();
    rejects([&]{controllers::import_pokeys_settings(controllers::export_pokeys_settings(customRoute),snapshot);});
    c->disconnect();

    // Invoke only the explicitly named mock bridge, bypassing the C++ adapter.
    QLibrary bridge(QString::fromStdWString((root/"ContourPoKeysMock.dll").wstring()));
    if(!bridge.load())throw std::runtime_error(bridge.errorString().toStdString());
#define NATIVE(T,n) auto n=reinterpret_cast<T>(bridge.resolve(#n));if(!n)throw std::runtime_error("Missing native mock " #n)
    NATIVE(void*(*)(),pkc_create);NATIVE(void(*)(void*),pkc_destroy);
    NATIVE(int32_t(*)(void*,const uint8_t*,uint32_t),pkc_connect_ethernet);
    NATIVE(int32_t(*)(void*,pkc_settings*,uint32_t),pkc_get_settings);
    NATIVE(int32_t(*)(void*,const pkc_settings*,const pkc_settings*,pkc_settings*,uint32_t),pkc_apply_settings);
    NATIVE(const char*(*)(void*),pkc_error);
#undef NATIVE
    pkm_reset();std::unique_ptr<void,void(*)(void*)> handle(pkc_create(),pkc_destroy);
    const uint8_t address[4]={192,168,1,2};
    check(handle && pkc_connect_ethernet(handle.get(),address,12345)==0,"Native mock connect failed");
    pkm_settings_fixture();pkm_emergency_pin(1);pkm_gpio(52,2,1);
    pkc_settings raw{},edited{},readback{};
    check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Native settings read failed");
    const auto nativeWrites=pkm_writes(),nativeReads=pkm_status_reads();
    auto nativeReject=[&](const pkc_settings &target,const char *reason) {
      check(pkc_apply_settings(handle.get(),&raw,&target,&readback,sizeof(raw))==PKC_CONFIG,
            "Native settings accepted a rejected E-stop request");
      check(std::string(pkc_error(handle.get())).find(reason)!=std::string::npos,
            "Native request was rejected for the wrong reason");
      check(pkm_writes()==nativeWrites && pkm_submits()==0,
            "Rejected native E-stop request changed settings or movement");
    };
    edited=raw;edited.core.emergency_pin=52;checksum(edited);nativeReject(edited,"firmware encoding");
    edited=raw;edited.core.emergency_polarity=2;checksum(edited);nativeReject(edited,"polarity");
    edited=raw;edited.core.pin_function[51]=0;checksum(edited);nativeReject(edited,"digital input pin 52");
    edited=raw;edited.core.home_pin[0]=52;edited.core.switch_config[0]=4;checksum(edited);
    nativeReject(edited,"conflicting pin");
    check(pkm_status_reads()==nativeReads,"Native E-stop validation ran after device I/O");
    pkm_emergency_pin(42);
    check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Custom-selector read failed");
    edited=raw;edited.core.pin_function[9]=2;checksum(edited);nativeReject(edited,"not decoded");
    pkm_matrix_dimensions(16,16,0);
    check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Dormant matrix read failed");
    const auto matrixReads=pkm_status_reads();
    edited=raw;edited.matrix_configuration=1;checksum(edited);
    check(pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw))==PKC_CONFIG,
          "Unsupported matrix dimensions were allowed to become active");
    check(pkm_status_reads()==matrixReads && pkm_writes()==nativeWrites,
          "Invalid matrix enable reached device I/O");
    for(const int stoppedState:{100,101}) {
      pkm_state(stoppedState);
      check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Known stopped fault disallows raw settings read");
      check(pkc_apply_settings(handle.get(),&raw,&raw,&readback,sizeof(raw))==0,
            "Native unchanged settings review rejected in a stopped fault state");
      edited=raw;edited.core.probe_filter=raw.core.probe_filter==0?1:0;checksum(edited);
      check(pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw))==PKC_STATE,
            "Native settings write allowed in a stopped fault state");
    }
    check(pkm_writes()==nativeWrites && pkm_submits()==0,"Fault-state settings tests wrote or moved hardware");
    {
      // The deadlock another host program (Mach3) leaves behind: watchdog emergency 101 plus
      // settings that need a write. Reset cannot clear 101 while the settings need review, so
      // a real edit first performs Prepare's guarded outputs-OFF reset. An active E-stop
      // input, a missing watchdog and a limit stop are still refused before any write.
      auto edit=[&]{
        check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Stop-state settings read failed");
        edited=raw;edited.core.probe_filter=raw.core.probe_filter==0?1:0;checksum(edited);
      };
      auto refusedFor=[&](const char *reason,const char *message){
        edit();const auto writes=pkm_writes();const auto state=pkm_engine_state();
        check(pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw))==PKC_STATE &&
              std::string(pkc_error(handle.get())).find(reason)!=std::string::npos &&
              pkm_writes()==writes && pkm_engine_state()==state && pkm_submits()==0,message);
      };
      pkm_failsafe(50);pkm_failsafe_bits(12);pkm_state(101); // watchdog on; custom E-stop selector
      refusedFor("cannot be checked","Emergency state was cleared with an E-stop selector that cannot be verified");
      pkm_emergency_pin(1); // default input on pin 52, which still reads active
      refusedFor("E-stop input is active","Emergency state was cleared with an active E-stop input");
      pkm_gpio(52,2,0);pkm_failsafe(0);
      refusedFor("watchdog is off","Emergency state was cleared without watchdog protection");
      pkm_failsafe(50);pkm_failsafe_bits(4);
      refusedFor("watchdog is off","Emergency state was cleared without pulse-engine watchdog stop");
      pkm_failsafe_bits(12);pkm_state(100);
      refusedFor("limit switch","A limit stop was cleared by a settings write");
      pkm_state(101);edit();const auto writes=pkm_writes();
      const auto permitted=pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw));
      check(permitted==0,("Protected emergency settings write failed: "+std::to_string(permitted)+" "+
                          pkc_error(handle.get())).c_str());
      check(readback.core.probe_filter==edited.core.probe_filter && pkm_engine_state()==0 &&
            pkm_writes()>writes && pkm_submits()==0,
            "Protected watchdog emergency with a released E-stop still blocks a settings write");
      // An unchanged review never resets anything, also where a reset would be permitted.
      pkm_state(101);edit();const auto reviewWrites=pkm_writes();
      check(pkc_apply_settings(handle.get(),&raw,&raw,&readback,sizeof(raw))==0 &&
            pkm_engine_state()==101 && pkm_writes()==reviewWrites,
            "Unchanged settings review cleared the emergency state");
      pkm_state(0);pkm_failsafe(0);pkm_failsafe_bits(0);pkm_gpio(52,2,1);
    }
    // Exercise the real bridge's global setup path with a link-only SDK.
    // Engine mode, chargepump, generator, buffer size and enable mask must survive.
    pkm_state(0);pkm_emergency_pin(1);pkm_setup_sentinels();
    check(pkc_get_settings(handle.get(),&raw,sizeof(raw))==0,"Polarity settings read failed");
    edited=raw;edited.core.emergency_polarity=raw.core.emergency_polarity?0:1;checksum(edited);
    const auto polarityWrites=pkm_writes();
    check(pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw))==0,
          "Editable E-stop inversion did not apply");
    check(readback.core.emergency_polarity==edited.core.emergency_polarity &&
          readback.core.emergency_pin==raw.core.emergency_pin,"Polarity readback changed routing");
    check(pkm_setup_value(0)==int(raw.core.axes|128) && pkm_setup_value(1)==1 &&
          pkm_setup_value(2)==int(raw.core.generator) && pkm_setup_value(3)==64 &&
          pkm_setup_value(4)==int(edited.core.emergency_polarity) &&
          pkm_setup_value(5)==int(raw.core.enable_state_mask),"E-stop edit changed unrelated setup fields");
    check(pkm_writes()==polarityWrites+1 && pkm_submits()==0,"Polarity edit wrote motion or additional outputs");
    raw=readback;edited=raw;edited.core.emergency_polarity=raw.core.emergency_polarity?0:1;checksum(edited);
    pkm_fail_event(16);
    check(pkc_apply_settings(handle.get(),&raw,&edited,&readback,sizeof(raw))==PKC_CONFIG,
          "Missing setup acknowledgement was reported as successful");
    check(pkm_writes()==polarityWrites+2 && pkm_submits()==0,
          "Uncertain E-stop setup write was retried or issued motion");
    handle.reset();
    std::cout<<checks<<" PoKeys settings checks passed (mock only)\n";return 0;
  } catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
