#include <contour/service.hpp>
#include <contour/planner/pin_holes.hpp>
#include <QCoreApplication>
#include <QThread>
#include <iostream>
#include <mutex>

using namespace contour;
using namespace contour::domain;
int main(int argc,char **argv) {
  QCoreApplication app(argc,argv); unsigned checks=0;
  try {
    if(argc<3)throw std::runtime_error("Expected engine and isolated data root");
    const auto root=path_from_utf8(argv[2])/unique_id();
    auto require=[&](bool ok,const std::string &why){if(!ok)throw std::runtime_error(why);++checks;};
    auto rejects=[&](auto task,const char *why){bool rejected=false;try{task();}catch(...){rejected=true;}require(rejected,why);};
    MachineConfig config;config.tool_length_mode="touch_off";
    persistence::Store(root).save_config(config);
    const std::string source="G21G90G94\nG1X11Y10Z-10F600\nG1Z-11\nG1Z-10\nG1X10\nM2\n";
    planner::PlanOptions opts;opts.engine_path=path_from_utf8(argv[1]);opts.cache_directory=root/"preview";
    auto plan=planner::plan(source,config,{10.,10.,-10.},config.get_work_offset(),opts);
    const auto place=planner::pin_placement(*plan,"Neck pins.nc",{{"physical",true},{"device_serial",10001}});
    auto record=pins::create(root,"Neck pins",source,place);
    const auto id=record.at("id").get<std::string>();
    require(pins::load(root,id)==record,"Pattern did not survive reopen");
    require(file_sha256(path_to_utf8(pins::source_path(root,id)))==plan->source_hash,"Immutable G-code copy differs");
    require(pins::list(root).size()==1,"Pattern missing from library");
    require(pins::warning(record,config,Json::object()).empty(),"Unchanged offsets warn");
    auto changed=config;changed.set_work_offset({2.,-3.,0.});
    const auto warning=pins::warning(record,changed,Json::object());
    require(warning.find("X+2.000")!=std::string::npos&&warning.find("Y-3.000")!=std::string::npos,"Offset warning lacks exact signed delta");
    require(pins::display_placement(record)==place,"Offset change moved saved overlay");
    rejects([&]{pins::load(root,"../config");},"Traversal identifier accepted");
    rejects([&]{pins::create(root,"Bad",source+"G0X3",place);},"Changed G-code accepted");
    auto bad=place;bad["machine_geometry"]["minimum"][0]=1e20;
    rejects([&]{pins::create(root,"Bad",source,bad);},"Unbounded placement accepted");
    auto begin=[&](bool physical,bool air,bool whole){
      record=pins::begin_run(root,id,record.at("revision"),plan->source_hash,place,
        {{"physical",physical},{"air_run",air},{"whole_run",whole},{"boot","fixture"},{"operation",1}});
    };
    auto finish=[&](bool complete){record=pins::finish_run(root,id,record.at("last_run").at("token"),complete,{{"stop_confirmed",true}});};
    begin(false,false,true);finish(true);
    require(!record.contains("completed_placement"),"Simulation certified physical milling");
    begin(true,true,true);finish(true);
    require(!record.contains("completed_placement"),"Air run certified physical milling");
    begin(true,false,false);finish(true);
    require(!record.contains("completed_placement")&&record.at("last_run").at("status")=="Segment complete","Suffix restart certified the omitted prefix");
    begin(true,false,true);finish(false);
    require(!record.contains("completed_placement"),"Stopped run certified milling");
    begin(true,false,true);finish(true);
    const auto completed=record.at("completed_placement");
    require(completed==place,"Full physical completion did not retain exact placement");
    begin(false,true,true);finish(true);
    require(record.at("completed_placement")==completed,"Later simulation overwrote physical placement");
    begin(true,false,true);
    require(pins::load(root,id).at("last_run").at("status")=="Running","Crash-era intent was not durable");
    require(pins::display_placement(pins::load(root,id))==completed,"Unfinished run replaced physical reference");
    rejects([&]{pins::finish_run(root,id,"wrong-token",true,{{"stop_confirmed",true}});},"Mismatched run token certified completion");
    finish(false);
    rejects([&]{pins::begin_run(root,id,1,plan->source_hash,place,{});},"Stale revision accepted");
    persistence::durable_bytes(pins::source_path(root,id),source+"(tampered)");
    rejects([&]{begin(true,false,true);},"Changed saved source accepted");
    persistence::durable_bytes(pins::source_path(root,id),source);

    // Real service + real planner, strictly simulator-only. Verify that the
    // service owns binding and completion without adding preview points to IPC.
    std::mutex mutex;std::map<std::uint64_t,Json> results;std::size_t largest{};
    service::Options options;options.data=root;options.engine=opts.engine_path;options.simulation_only=true;options.simulation_speed=1;
    service::Core core(options,[&](const ipc::Envelope &e){std::lock_guard lock(mutex);
      if(e.kind==ipc::Kind::Result&&e.body.value("status","")!="Accepted")results[e.command]=e.body;
      if(e.kind==ipc::Kind::Telemetry)largest=std::max(largest,std::size_t(ipc::encode(e).size()));});
    core.start();std::uint64_t sequence{};
    auto send=[&](Json body,bool motion=false,bool expected=true){
      auto s=core.snapshot();ipc::Envelope e{ipc::Kind::Command,core.boot(),s.at("generation"),s.at("operation"),++sequence,std::move(body)};
      require(core.enqueue(e),"Service refused command admission");
      if(motion){auto a=e;a.command=++sequence;a.operation=e.command;a.body={{"action","activate"}};require(core.enqueue(a),"Activation refused");}
      Json result;auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(20);
      while(std::chrono::steady_clock::now()<deadline){core.heartbeat();app.processEvents();
        {std::lock_guard lock(mutex);if(results.contains(e.command)){result=results.at(e.command);break;}}QThread::msleep(1);}
      require(!result.is_null(),"Service timed out: "+core.snapshot().dump());
      require(result.value("status","")==(expected?"Applied":"Rejected"),result.dump());core.acknowledge(e.command);return result;
    };
    send({{"action","connect"},{"provider","simulation"}});
    send({{"action","home"},{"position",{10.,10.,-10.}}});send({{"action","reset"}});
    config=MachineConfig::from_json(core.snapshot().at("config"));
    plan=planner::plan(source,config,{10.,10.,-10.},config.get_work_offset(),opts);
    Json request{{"action","run"},{"path",path_to_utf8(pins::source_path(root,id))},{"source_hash",plan->source_hash},
      {"preview_start",plan->start},{"config_signature",plan->config_signature},
      {"pin_pattern_id",id},{"pin_pattern_revision",record.at("revision")}};
    auto stale=request;stale["pin_pattern_revision"]=1;
    send(stale,true,false);
    require(core.snapshot().at("machine")==Json(plan->start),"Rejected pattern moved");
    send(request,true);
    record=pins::load(root,id);
    require(record.at("last_run").at("status")=="Complete","Service did not durably finish pin-hole run");
    require(record.at("last_run").at("evidence").at("physical")==false,"Simulation provenance lost");
    require(record.at("completed_placement")==completed,"Service simulation overwrote physical fixture");
    require(record.at("last_run").at("placement").at("placement").at("work_offsets")==Json(plan->work_offsets),"Service lost execution offsets");
    require(core.snapshot().at("pin_holes").at("revision")==record.at("revision"),"UI was not notified of completion");
    send({{"action","disconnect"}});core.shutdown();
    require(largest<65536,"Pin-hole geometry leaked into motion telemetry");
    std::cout<<Json{{"passed",checks},{"hardware_accessed",false},{"largest_snapshot_bytes",largest},{"data",path_to_utf8(root)}}.dump(2)<<'\n';
    return 0;
  }catch(const std::exception &e){std::cerr<<Json{{"passed",checks},{"error",e.what()}}.dump(2)<<'\n';return 1;}
}
