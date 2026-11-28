#include <contour/companion/host.hpp>
#include <contour/persistence.hpp>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <QTimer>
#include <iostream>
#include <fstream>
using namespace contour;
using domain::Json;
int main(int argc,char **argv){
  QCoreApplication app(argc,argv);unsigned checks{};std::string context="startup";
  try{
    if(argc<4)throw std::runtime_error("Expected service, engine, scratch");
    service::Options options;options.data=domain::path_from_utf8(argv[3])/domain::unique_id();
    options.engine=domain::path_from_utf8(argv[2]);options.simulation_only=true;
    persistence::Store store(options.data);domain::MachineConfig cfg;cfg.soft_limits_enabled=false;
    cfg.probe_setup={{"pin_number",19},{"active_low",true},{"plate_thickness",5.},{"first_travel",20.},
       {"first_feed",100.},{"second_feed",30.},{"start_delay_s",5.},{"require_contact_test",true},{"passes",2}};
    store.save_config(cfg);ipc::Client client;Json state;std::map<std::uint64_t,Json> receipts;
    companion::Host host(client,[&]()->const Json&{return state;},[&]{return Json{{"stale",false},{"filename","Companion simulation.nc"},
       {"lines",Json::array({{{"number",1},{"text","(OFFLINE SIMULATION)"}},{{"number",2},{"text","G21 G90"}},{{"number",3},{"text","G1 X10 Y10 F300"}},{{"number",4},{"text","M30"}}})},
       {"line",state.value("line",0u)},{"total_lines",4},{"complete",false},
       {"geometry_version","test"},{"geometry",{{0,0,0},{10,0,0},{10,10,0},{0,10,0},{0,0,0}}}};});
    auto require=[&](bool ok,const std::string &why){if(!ok)throw std::runtime_error(why);++checks;};
    std::string failure;
    QObject::connect(&client,&ipc::Client::connectionError,&app,[&](const QString &s){failure=s.toStdString();});
    QObject::connect(&client,&ipc::Client::received,&app,[&](const QByteArray &b){auto e=Json::parse(b.toStdString());
      if(e.at("kind")=="telemetry")state=e.at("body");
      else{host.result(e);if(e.at("body").value("status",std::string{})!="Accepted")receipts[e.at("command").get<std::uint64_t>()]=e.at("body");}
    });
    auto wait=[&](auto predicate,int ms=12000){QElapsedTimer t;t.start();while(!predicate()&&t.elapsed()<ms){app.processEvents();QThread::msleep(2);if(!failure.empty())throw std::runtime_error(failure);}require(predicate(),"Timeout: "+context);};
    auto applied=[&](Json body){auto id=client.command(std::move(body));wait([&]{return receipts.contains(id);});require(receipts[id].at("status")=="Applied",receipts[id].dump());};
    client.launch(QString::fromUtf8(argv[1]),options);wait([&]{return state.contains("phase");});
    applied({{"action","connect"},{"provider","simulation"}});applied({{"action","prepare"}});
    applied({{"action","home"},{"position",{0.,0.,0.}}});applied({{"action","reset"}});
    wait([&]{return state.value("phase",std::string{})=="Ready"&&state.value("armed",false);});
    if(argc>6 && std::string(argv[4])=="serve"){
      QObject::connect(&host,&companion::Host::changed,&app,[&]{
        Json j={{"url",host.link().toStdString()},{"status",host.detail().toStdString()},{"scratch",options.data.string()}};
        std::ofstream(domain::path_from_utf8(argv[3])/"session.json")<<j.dump(2);
      });
      host.start(QString::fromUtf8(argv[5]),QString::fromUtf8(argv[6]),QString::fromStdWString(options.data.wstring()),"127.0.0.1",8879);
      QTimer::singleShot(300000,&app,&QCoreApplication::quit);return app.exec();
    }
    host.request({{"type","browser_open"},{"browser","offline-test"}});
    std::uint64_t seq=0;
    auto request=[&](std::string action,Json extra=Json::object()){
      host.request({{"type","alive"},{"browser","offline-test"}});
      auto p=host.projection();Json j={{"type","command"},{"browser","offline-test"},{"seq",std::to_string(++seq)},
                                     {"action",action},{"ticket",p.value("ticket",std::string{})}};
      j.update(extra);return std::pair{j,host.request(j)};
    };
    context="monitoring is memory-only";auto before=state.value("operation",0ull);QElapsedTimer timer;timer.start();
    for(int i=0;i<5000;++i){auto p=host.projection();require(!p.contains("config")&&!p.contains("diagnostics"),"Whole device state leaked into monitoring payload");}
    auto projectionMs=timer.nsecsElapsed()/1e6;require(state.value("operation",0ull)==before,"Monitoring started an operation");
    context="action allowlist";for(const auto *action:{"run","reset_enable","work_zero","home","spindle","mdi","jog_intent"}){
      auto [j,r]=request(action);require(r.at("status")=="Rejected","Unsupported remote action admitted");}
    context="step bounds";for(double step:{0.,-1.,11.}){
      auto [j,r]=request("jog",{{"axis","X+"},{"step",step},{"feed",300.}});require(r.at("status")=="Rejected","Unbounded jog accepted");}
    context="one step / duplicate request";
    auto [j,r]=request("jog",{{"axis","X+"},{"step",1.},{"feed",300.}});
    require(r.at("status")=="Sent",r.dump());auto id=std::stoull(r.at("command").get<std::string>());
    require(host.request(j)==r,"Duplicate changed result");wait([&]{return receipts.contains(id);});
    require(receipts[id].at("status")=="Applied",receipts[id].dump());
    wait([&]{return state.at("machine")[0].get<double>()==1.;});
    require(host.request(j)==r,"Completed request replayed");
    context="review mismatch";auto p=host.projection();
    auto expected=client.state();expected["revision"]=9999;
    auto permit=std::make_shared<ipc::RemotePermit>();permit->expires_ms=ipc::RemotePermit::now()+1000;
    bool rejected=false;try{client.remote_command({{"action","jog"},{"step",1}},expected,permit);}catch(...){rejected=true;}
    require(rejected,"Stale expected identity retargeted");
    context="probe review guards";
    auto [pj,pr]=request("probe",{{"confirmed",false}});require(pr.at("status")=="Rejected","Probe skipped confirmation");
    auto [pj2,pr2]=request("probe",{{"confirmed",true},{"review","old"}});require(pr2.at("status")=="Rejected","Changed probe review accepted");
    context="probe control loss";
    auto [probeRequest,probeReply]=request("probe",{{"confirmed",true},{"review",host.projection().at("probe_review")}});
    require(probeReply.at("status")=="Sent",probeReply.dump());auto probeId=std::stoull(probeReply.at("command").get<std::string>());
    wait([&]{return state.value("operation",0ull)==probeId || receipts.contains(probeId);});
    host.request({{"type","browser_closed"}});
    wait([&]{return receipts.contains(probeId);});wait([&]{return !state.value("armed",true);});
    require(state.value("spindle_rpm",-1.)==0.,"Probe loss enabled spindle");
    context="one-way reset, including queued PC enable";
    host.request({{"type","browser_open"},{"browser","offline-test"}});seq=0;
    for(int i=0;i<8;++i){
      auto enable=client.command({{"action","reset"}});
      auto reset=client.remote_stop();wait([&]{return receipts.contains(enable)&&receipts.contains(reset);});
      wait([&]{return !state.value("armed",true);});
      auto again=client.remote_stop();wait([&]{return receipts.contains(again);});
      require(!client.state().value("armed",true),"Repeated iPad Reset enabled motion");
    }
    context="program independent of monitor lifecycle";
    applied({{"action","reset"}});wait([&]{return state.value("armed",false);});
    auto run=client.command({{"action","mdi"},{"source","G21G91G1X2F120\nM2"}});
    wait([&]{return state.value("phase",std::string{})=="Running";});
    host.request({{"type","browser_open"},{"browser","offline-test"}});host.projection();host.request({{"type","browser_closed"}});host.stop();
    wait([&]{return receipts.contains(run);});
    require(receipts[run].at("status")=="Applied",receipts[run].dump());
    wait([&]{return state.at("machine")[0].get<double>()==3.;});
    require(state.value("armed",false),"Monitoring disconnect disabled ordinary execution");
    Json evidence={{"checks",checks},{"projection_5000_ms",projectionMs},{"final_machine",state.at("machine")},
       {"probe_loss_result",receipts[probeId]},{"program_result",receipts[run]},
       {"physical_controller_access",false}};
    std::ofstream(options.data/"results.json")<<evidence.dump(2);std::cout<<evidence.dump(2)<<'\n';
    client.finish();client.wait(4000);return 0;
  }catch(const std::exception &e){std::cerr<<context<<": "<<e.what()<<'\n';return 1;}
}
