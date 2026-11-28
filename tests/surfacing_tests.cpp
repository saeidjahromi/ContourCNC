#include <contour/service.hpp>
#include <contour/surfacing.hpp>
#include <contour/planner/plan.hpp>
#include <QCoreApplication>
#include <QThread>
#include <cmath>
#include <iostream>
#include <fstream>
#include <mutex>
#include <limits>

using namespace contour;
using namespace contour::domain;
int main(int argc,char **argv) {
  QCoreApplication app(argc,argv);unsigned checks=0;
  auto require=[&](bool ok,const std::string &why){if(!ok)throw std::runtime_error(why);++checks;};
  auto rejects=[&](auto f,const char *why){bool bad=false;try{f();}catch(const std::exception&){bad=true;}require(bad,why);};
  try {
    if(argc<3)throw std::runtime_error("Expected engine and scratch folder");
    const auto root=std::filesystem::absolute(path_from_utf8(argv[2]))/unique_id();
    MachineConfig c;c.tool_length_mode="touch_off";c.max_feed={4000.,4000.,4000.};
    c.set_work_offset({30.,40.,-20.});
    surfacing::Settings s;s.corners={{100.,100.},{120.,115.}};s.top=-20.;s.diameter=6.;
    s.removal=2.5;s.stepdown=1.;s.feed=2500.;s.plunge=500.;
    const auto g=surfacing::geometry(s);
    require(g.width==20.&&g.length==15.&&g.layers==3,"Stock dimensions or non-divisible layer count wrong");
    require(g.minimum==surfacing::Point{96.,96.}&&g.maximum==surfacing::Point{124.,119.},"Radius and edge overrun not applied");
    for(std::size_t i=2;i<g.passes.size();i+=2)
      require(std::abs(g.passes[i][1]-g.passes[i-2][1])<=2.4+1e-8,"Stepover exceeds requested distance");
    planner::PlanOptions opts;opts.engine_path=path_from_utf8(argv[1]);opts.cache_directory=root/"preview";
    auto source=surfacing::generate(s,c,"abc123");
    auto plan=planner::plan(source,c,{100.,100.,-15.},c.get_work_offset(),opts);
    require(std::abs(plan->minimum[2]+22.5)<.01,"Planner final cutting depth differs from requested removal");
    require(std::abs(plan->maximum[2]+15.)<.01&&std::abs(plan->end[2]+15.)<.01,"Safe retract height wrong");
    require(std::abs(plan->minimum[0]-96.)<.01&&std::abs(plan->maximum[0]-124.)<.01,"Fixture offset shifted machine area");
    require(plan->spindle_used&&plan->spindle_peak_rpm==18000.,"Generated spindle settings missing");
    require(!plan->output_events.empty()&&plan->output_events.back().spindle==0,"Spindle not off at end");
    std::vector<double> depths;
    for(const auto &p:plan->points)if(p[2]<-20.5)depths.push_back(p[2]);
    require(!depths.empty(),"Generated plan did not cut");
    auto rotated=s;rotated.four_corners=true;rotated.removal=.1;rotated.stepdown=.1;
    rotated.corners={{150.,150.},{170.,170.},{160.,180.},{140.,160.}};
    const auto rg=surfacing::geometry(rotated);
    require(std::abs(rg.width-std::sqrt(800.))<1e-8&&std::abs(rg.length-std::sqrt(200.))<1e-8,"Rotated dimensions wrong");
    // Independent coverage oracle: sample stock interior and compare distance
    // to the generated line segments against the physical cutter radius.
    auto covered=[&](const surfacing::Settings &settings) {
      const auto shape=surfacing::geometry(settings);const auto &p=shape.stock;
      for(int i=0;i<=20;++i)for(int j=0;j<=20;++j) {
        const double a=i/20.,b=j/20.;surfacing::Point at{};
        for(int axis=0;axis<2;++axis)at[axis]=(1.-b)*((1.-a)*p[0][axis]+a*p[1][axis])+b*((1.-a)*p[3][axis]+a*p[2][axis]);
        double closest=1e20;
        for(std::size_t k=1;k<shape.passes.size();++k) {
          const auto x=shape.passes[k-1],y=shape.passes[k];const double dx=y[0]-x[0],dy=y[1]-x[1],length=dx*dx+dy*dy;
          const double t=length?std::clamp(((at[0]-x[0])*dx+(at[1]-x[1])*dy)/length,0.,1.):0.;
          closest=std::min(closest,std::hypot(at[0]-x[0]-t*dx,at[1]-x[1]-t*dy));
        }
        if(closest>settings.diameter/2.+1e-6)return false;
      }return true;
    };
    require(covered(s)&&covered(rotated),"Raster leaves unsurfaced stock between passes");
    auto clockwise=rotated;std::reverse(clockwise.corners.begin()+1,clockwise.corners.end());
    require(surfacing::geometry(clockwise).stock.size()==4,"Clockwise capture rejected");
    auto skew=rotated;skew.corners={{150.,150.},{172.,150.},{168.,170.},{149.,171.}};
    require(surfacing::geometry(skew).passes.size()>4,"Convex stock outline rejected");
    skew.stepover_percent=80.;require(covered(skew),"Wide stepover misses skewed stock corners");
    skew.along_y=true;require(covered(skew),"Crosswise raster misses stock");
    auto crossed=rotated;std::swap(crossed.corners[1],crossed.corners[2]);
    rejects([&]{surfacing::geometry(crossed);},"Crossed corners accepted");
    auto bad=s;bad.corners[1][0]=100.;rejects([&]{surfacing::geometry(bad);},"Zero-width stock accepted");
    bad=s;bad.diameter=0.;rejects([&]{surfacing::geometry(bad);},"Missing cutter accepted");
    bad=s;bad.feed=std::numeric_limits<double>::quiet_NaN();rejects([&]{surfacing::geometry(bad);},"Nonfinite feed accepted");
    bad=s;bad.corners={{0.,0.},{20.,20.}};rejects([&]{surfacing::generate(bad,c,"aa");},"Travel overrun accepted");
    bad=s;bad.top=-1.;rejects([&]{surfacing::generate(bad,c,"aa");},"Z clearance above travel accepted");
    bad=s;bad.feed=10000.;rejects([&]{surfacing::generate(bad,c,"aa");},"Motor speed exceeded");
    bad=s;bad.rpm=20000.;rejects([&]{surfacing::generate(bad,c,"aa");},"Spindle speed exceeded");
    auto table=c;table.tool_length_mode="table";rejects([&]{surfacing::generate(s,table,"aa");},"Unknown cutter length accepted");
    // Pure history fixtures: no physical controller is created by these calls.
    const Vec3 ref{7.,8.,9.};auto record=surfacing::create(root,s,c,true,ref);const auto hash=record.at("source_hash").get<std::string>();
    require(surfacing::latest(root)==record,"Generated job not durable");
    source=std::string();{std::ifstream input(surfacing::source_path(root,hash));source.assign(std::istreambuf_iterator<char>(input),{});}
    require(sha256(source)==hash,"Saved G-code changed");
    const auto binding=surfacing::run_binding(c,true,ref);
    auto start=[&](bool physical,bool air,bool whole){record=surfacing::begin_run(root,source,binding,{{"physical",physical},{"air_run",air},{"whole_run",whole}});};
    auto finish=[&](bool complete){record=surfacing::finish_run(root,hash,record.at("last_run").at("token"),complete,{{"stop_confirmed",true}});};
    start(true,true,true);finish(true);require(!surfacing::completed_depth(record,true),"Air run advanced physical depth");
    start(true,false,false);finish(true);require(!surfacing::completed_depth(record,true),"Suffix restart advanced physical depth");
    start(true,false,true);finish(false);require(!surfacing::completed_depth(record,true),"Stop advanced physical depth");
    start(true,false,true);record=surfacing::finish_run(root,hash,record.at("last_run").at("token"),true,{{"stop_confirmed",true},{"spindle_interrupted",true}});
    require(!surfacing::completed_depth(record,true),"Manual spindle OFF certified a finished cut");
    auto next=s;next.base_depth=2.5;next.removal=1.;
    rejects([&]{surfacing::create(root,next,c,true,ref,hash);},"Unfinished previous layer advanced");
    start(true,false,true);require(!surfacing::completed_depth(surfacing::load(root,hash),true),"Crash-era intent counted as complete");
    finish(true);require(surfacing::completed_depth(record,true)==2.5,"Completed cut did not retain depth");
    require(!surfacing::completed_depth(record,false),"Physical completion became simulated completion");
    const auto child=surfacing::create(root,next,c,true,ref,hash);
    require(child.at("settings").at("base_depth")==2.5,"Next layer is not based on completed surface");
    auto changed=c;changed.set_work_offset({1.,2.,3.});
    rejects([&]{surfacing::begin_run(root,source,surfacing::run_binding(changed,true,ref),{});},"Changed fixture ran stale surfacing source");
    require(!surfacing::create(root,next,changed,true,ref,hash).empty(),"Regeneration at new work offset lost fixed machine placement");
    rejects([&]{surfacing::create(root,next,c,true,{9.,8.,7.},hash);},"Changed Home retained previous cut");
    rejects([&]{surfacing::begin_run(root,source+"G0 X0\n",binding,{});},"Modified surfacing source was accepted");
    rejects([&]{surfacing::load(root,"../machine");},"Invalid history identity accepted");
    require(surfacing::begin_run(root,"G0X1\nM30",binding,{}).empty(),"Ordinary G-code affected by surfacing");

    // Complete a small generated program through the actual service and planner.
    const auto serviceRoot=root/"service";c.set_work_offset({100.,100.,-20.});persistence::Store(serviceRoot).save_config(c);
    std::mutex mutex;std::map<std::uint64_t,Json> results;
    service::Options options;options.data=serviceRoot;options.engine=opts.engine_path;options.simulation_only=true;
    service::Core core(options,[&](const ipc::Envelope &e){if(e.kind==ipc::Kind::Result&&e.body.value("status","")!="Accepted"){
      std::lock_guard guard(mutex);results[e.command]=e.body;}});
    core.start();std::uint64_t seq{};
    auto send=[&](Json body,bool motion=false,bool expect=true) {
      const auto state=core.snapshot();ipc::Envelope e{ipc::Kind::Command,core.boot(),state.at("generation"),state.at("operation"),++seq,std::move(body)};
      require(core.enqueue(e),"Service admission failed");
      if(motion){auto a=e;a.command=++seq;a.operation=e.command;a.body={{"action","activate"}};require(core.enqueue(a),"Activation failed");}
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(40);Json result;
      while(std::chrono::steady_clock::now()<deadline){core.heartbeat();app.processEvents();
        {std::lock_guard guard(mutex);if(results.contains(e.command)){result=results[e.command];break;}}QThread::msleep(1);}
      require(!result.is_null(),"Service command timed out");require(result.value("status","")==(expect?"Applied":"Rejected"),result.dump());
      core.acknowledge(e.command);return result;
    };
    send({{"action","connect"},{"provider","simulation"}});send({{"action","home"},{"position",{100.,100.,-15.}}});send({{"action","reset"}});
    auto ss=s;ss.corners={{100.,100.},{102.,102.}};ss.removal=.1;ss.stepdown=.1;ss.diameter=2.;ss.clearance=2.;ss.stepover_percent=80.;ss.feed=4000.;ss.plunge=2000.;
    const auto snapshot=core.snapshot();c=MachineConfig::from_json(snapshot.at("config"));
    auto job=surfacing::create(serviceRoot,ss,c,false,snapshot.at("reference").get<Vec3>());const auto sh=job.at("source_hash").get<std::string>();
    const auto codePath=surfacing::source_path(serviceRoot,sh);
    const auto code=[&]{std::ifstream f(codePath);return std::string(std::istreambuf_iterator<char>(f),{});}();
    {
      // The spindle starts at the beginning: after the lift clear of the stock, before any travel,
      // and nothing stops it until the end.
      const auto lift=code.find("\nG0 Z"),spindle=code.find("\nM3 S"),travel=code.find("\nG0 X"),stop=code.find("\nM5");
      require(lift!=std::string::npos&&spindle!=std::string::npos&&travel!=std::string::npos&&
              lift<spindle&&spindle<travel&&code.find("\nG1")>travel&&
              code.find("\nM3 S",spindle+1)==std::string::npos&&stop!=std::string::npos&&stop>travel&&
              code.find("\nM5",stop+1)==std::string::npos,
              "Surfacing program does not start the spindle after the lift and before its first travel");
    }
    auto actual=planner::plan(code,c,snapshot.at("machine").get<Vec3>(),c.get_work_offset(),opts);
    send({{"action","run"},{"path",path_to_utf8(codePath)},{"source_hash",sh},{"preview_start",actual->start},{"config_signature",actual->config_signature}},true);
    job=surfacing::load(serviceRoot,sh);
    require(job.at("last_run").at("status")=="Complete","Service did not finalize surfacing history");
    require(surfacing::completed_depth(job,false)==.1&&!surfacing::completed_depth(job,true),"Service completion mode incorrect");
    require(core.snapshot().value("spindle_rpm",-1.)==0.,"Service left simulated spindle on");
    send({{"action","work_set"},{"axis",0},{"value",1.}});
    auto shifted=core.snapshot();auto shiftedConfig=MachineConfig::from_json(shifted.at("config"));
    send({{"action","run"},{"path",path_to_utf8(codePath)},{"source_hash",sh},{"preview_start",shifted.at("machine")},
      {"config_signature",planner::config_signature(shiftedConfig)}},true,false);
    require(core.snapshot().at("machine")==shifted.at("machine"),"Stale surfacing placement moved before rejection");
    send({{"action","disconnect"}});core.shutdown();
    std::cout<<Json{{"passed",checks},{"hardware_accessed",false},{"data",path_to_utf8(root)}}.dump(2)<<'\n';return 0;
  }catch(const std::exception &e){std::cerr<<Json{{"passed",checks},{"error",e.what()}}.dump(2)<<'\n';return 1;}
}
