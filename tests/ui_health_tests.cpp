#include <contour/ui.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QLocalServer>
#include <QLocalSocket>
#include <QMessageBox>
#include <QPushButton>
#include <QLabel>
#include <QTest>
#include <fstream>
#include <iostream>
using namespace contour;
using domain::Json;
namespace fs = std::filesystem;
void require(bool value, const char *message) { if (!value) throw std::runtime_error(message); }
void settle(int ms) { QElapsedTimer t; t.start(); while(t.elapsed()<ms) { qApp->processEvents(); QThread::msleep(1); } }
template<class F> void until(F predicate, int timeout=6000) {
  QElapsedTimer t; t.start(); while(!predicate() && t.elapsed()<timeout) settle(5);
  require(predicate(),"Timed out waiting for scripted UI state");
}
// Authenticated local peer only: no controller, SDK or hardware transport.
int peer(QApplication &app) {
  auto args=app.arguments(); auto arg=[&](QString key){return args.at(args.indexOf(key)+1);};
  auto endpoint=arg("--endpoint"); auto token=arg("--token").toStdString();
  fs::path data(arg("--data").toStdWString()); auto name=data.filename().string();
  std::ofstream events(data/"peer.jsonl");
  auto record=[&](Json v){events<<v.dump()<<'\n';events.flush();};
  std::array<QLocalServer,3> servers; std::array<QLocalSocket*,3> sockets{};
  std::array<bool,3> hello{}; std::array<ipc::Decoder,3> dec{ipc::Decoder(false),ipc::Decoder(true),ipc::Decoder(false)};
  domain::MachineConfig config; domain::MachineState state;
  state.boot="ui-health-peer"; state.generation=1; state.operation=77;
  state.connected=state.prepared=state.armed=true; state.air_run=false;
  state.coordinates.trust=domain::ReferenceTrust::Confirmed; state.coordinates.homed={true,true,true};
  bool spindle=name.starts_with("spindle"), reject=name=="spindle-reject", pause_seen=false, muted=false;
  state.phase=spindle ? (name=="spindle-running" || name=="spindle-race" ? domain::Phase::Running : domain::Phase::Draining) : domain::Phase::Idle;
  state.spindle_rpm=spindle?9000.:0.; unsigned revision=1; bool started=false;
  auto write=[&](int i,ipc::Envelope e){if(sockets[i] && sockets[i]->state()==QLocalSocket::ConnectedState) {sockets[i]->write(ipc::encode(e,i==1));sockets[i]->flush();}};
  auto telemetry=[&] {
    if(muted)return;
    auto s=state.json(config); s["config"]=config.to_json(); s["snapshot_revision"]=++revision;
    auto caps=domain::Capabilities{}; caps.provider="scripted-health-peer"; s["capabilities"]=caps.json(); s["physical"]=false;
    write(2,{ipc::Kind::Telemetry,state.boot,1,state.operation,0,s});
  };
  QTimer tick; tick.setInterval(100); QObject::connect(&tick,&QTimer::timeout,&app,telemetry);
  for(int i=0;i<3;++i) {
    QObject::connect(&servers[i],&QLocalServer::newConnection,&app,[&,i]{
      auto socket=sockets[i]=servers[i].nextPendingConnection();
      QObject::connect(socket,&QLocalSocket::readyRead,&app,[&,i,socket]{
        for(auto &e:dec[i].append(socket->readAll())) {
          if(!hello[i]) {
            require(e.kind==ipc::Kind::Hello && e.body.at("token")==token,"Peer authentication failed");
            hello[i]=true; write(i,{ipc::Kind::Hello,state.boot,1,77,0,Json::object()});
            if(!started && hello[0] && hello[1] && hello[2]) {
              started=true;telemetry();tick.start();
              if(name=="spindle-race" || name=="spindle-operation") QTimer::singleShot(500,&app,[&]{
                if(name=="spindle-operation")state.operation=78;
                state.phase=domain::Phase::Draining;telemetry();
              });
              if(name=="telemetry-loss" || name=="telemetry-stale") QTimer::singleShot(800,&app,[&]{
                muted=true;record({{"event","telemetry_unavailable"}});
                if(name=="telemetry-loss") sockets[2]->disconnectFromServer();
                else {
                  QTimer::singleShot(2000,&app,[&]{write(0,{ipc::Kind::Result,state.boot,1,77,900,
                    {{"action","review"},{"status","Applied"},{"message","Earlier command complete"}}});});
                  QTimer::singleShot(3200,&app,[&]{muted=false;telemetry();});
                }
              });
            }
            continue;
          }
          if(e.kind==ipc::Kind::Heartbeat) {if(muted)record({{"event","heartbeat_after_loss"}});continue;}
          if(e.kind!=ipc::Kind::Command)continue;
          auto action=e.body.value("action",std::string{});
          record({{"action",action},{"command",e.command},{"phase",domain::phase_name(state.phase)}});
          if(action=="pause") {
            pause_seen=true;
            if(!reject) {
              state.phase=domain::Phase::Holding;
              // Unrelated old rejection must not cancel this pause/OFF intent.
              write(0,{ipc::Kind::Result,state.boot,1,77,e.command+1000,{{"action","pause"},{"status","Rejected"}}});
              QTimer::singleShot(150,&app,[&]{state.phase=domain::Phase::Held;telemetry();});
            }
          }
          if(action=="spindle_off") {require(pause_seen && state.phase==domain::Phase::Held,"Spindle stopped before held telemetry");state.spindle_rpm=0;telemetry();}
          write(0,{ipc::Kind::Result,state.boot,1,state.operation,e.command,
            {{"action",action},{"status",action=="pause" && reject ? "Rejected" : "Applied"},
             {"session",{{"boot",state.boot},{"generation",1},{"operation",state.operation},{"snapshot_revision",revision}}}}});
          if(action=="shutdown")QTimer::singleShot(10,&app,&QApplication::quit);
        }
      });
    });
    require(servers[i].listen(endpoint+QStringList{"-normal","-priority","-telemetry"}[i]),"Peer pipe unavailable");
  }
  QTimer::singleShot(30000,&app,&QApplication::quit); return app.exec();
}
Json run_case(const fs::path &scratch,const QString &resources,const std::string &name,bool render) {
  service::Options options;options.simulation_only=true;options.data=scratch/name;fs::create_directories(options.data);
  Json result;
  {
    ui::Console window(options,QCoreApplication::applicationFilePath(),resources);window.show();
    QPushButton *toggle=nullptr,*keyboard=nullptr,*stop=nullptr;
    for(auto b:window.findChildren<QPushButton*>()) {
      if(b->property("role").toString()=="spindleToggle")toggle=b;
      if(b->text()=="Keyboard jog")keyboard=b;
      if(b->accessibleName()=="Cycle Stop")stop=b;
    }
    require(toggle&&keyboard&&stop,"Controls missing");auto connection=window.findChild<QLabel*>("connectionStatus");
    until([&]{return connection->text().startsWith("Simulation");});
    if(render) {
      auto path=window.findChild<ui::Toolpath*>();auto geometry=std::make_shared<ui::Geometry>();geometry->path.moveTo(0,0);
      for(int i=1;i<=100000;++i){geometry->path.lineTo(i%500,std::sin(i*.002)*100);geometry->points.push_back({double(i%500),std::sin(i*.002)*100,double(i%25)});}
      geometry->minimum={0,-100,0};geometry->maximum={500,100,25};geometry->bounds=geometry->path.boundingRect();path->set(geometry);
      settle(1000);QImage image(window.size(),QImage::Format_ARGB32_Premultiplied);std::vector<double> samples;
      for(int i=0;i<120;++i){QElapsedTimer t;t.start();window.render(&image);samples.push_back(t.nsecsElapsed()/1e6);qApp->processEvents();}
      std::sort(samples.begin(),samples.end());result={{"p50",samples[60]},{"p95",samples[114]},{"p99",samples[118]},{"max",samples.back()}};
      image.save(QString::fromStdWString((scratch/"render.png").wstring()));
    } else if(name.starts_with("spindle")) {
      QTimer answer; answer.setInterval(name=="spindle-race" || name=="spindle-operation" ? 900 : 10);QObject::connect(&answer,&QTimer::timeout,&window,[]{
        if(auto box=qobject_cast<QMessageBox*>(QApplication::activeModalWidget()))box->button(QMessageBox::Yes)->click();
      });answer.start();toggle->click();answer.stop();
      until([&]{return toggle->text()!=("Pausing cycle");});settle(250);
      // Once OFF, a held cycle must use its existing guarded Resume flow;
      // manual spindle start correctly remains disabled in that active state.
      require(toggle->isEnabled()==(name=="spindle-reject" || name=="spindle-operation"),"Spindle readiness incorrect after pause/OFF");
      require(toggle->text()==(name=="spindle-reject" || name=="spindle-operation" ? "Spindle stop":"Spindle start"),"Pause/OFF outcome incorrect");
    } else {
      require(keyboard->isEnabled(),"Initial fresh peer did not enable keyboard controls");
      until([&]{return !keyboard->isEnabled();});
      require(!connection->text().startsWith("Simulation"),"Stale UI still says connected");
      require(window.findChild<QPushButton*>("workLCD")->text()==QString::fromUtf8("—"),"Stale position remains authoritative");
      if(name=="telemetry-stale") {
        require(stop->isEnabled(),"Stop unavailable while telemetry is stale");
        QTest::mousePress(stop,Qt::LeftButton);settle(100);
        std::ifstream in(options.data/"peer.jsonl");std::string line;bool stopped=false;
        while(std::getline(in,line)) if(Json::parse(line).value("action",std::string{})=="stop")stopped=true;
        require(stopped,"Stop not dispatched on mouse press while stale");QTest::mouseRelease(stop,Qt::LeftButton);
        auto reset=window.findChild<QPushButton*>("resetControl");require(reset && reset->isEnabled(),"Armed Reset unavailable while stale");
        QTest::mousePress(reset,Qt::LeftButton);settle(100);QTest::mouseRelease(reset,Qt::LeftButton);
        until([&]{return keyboard->isEnabled();});require(connection->text().startsWith("Simulation"),"Fresh telemetry did not recover UI");
        for(auto label:window.findChildren<QLabel*>())require(!label->text().contains("Status updates delayed"),"Recovered UI retained stale warning");
      }
      result["health_detected"]=true;
    }
    window.hide();
  }
  settle(30);std::ifstream in(options.data/"peer.jsonl");std::string line;Json events=Json::array();
  while(std::getline(in,line))if(!line.empty())events.push_back(Json::parse(line));
  if(name=="spindle-operation")for(const auto &event:events)require(event.value("action",std::string{})!="pause" && event.value("action",std::string{})!="spindle_off","Old OFF intent crossed operation boundary");
  if(name=="telemetry-stale") {
    int stops=0;for(const auto &event:events) {
      auto action=event.value("action",std::string{});if(action=="stop")++stops;
      require(action!="reset","Reset release re-enabled while telemetry stale");
    }
    require(stops>=2,"Stop and Reset did not both dispatch while stale");
  }
  result["events"]=events;return result;
}
int main(int argc,char **argv) {
  QApplication app(argc,argv);app.setQuitOnLastWindowClosed(false);
  if(app.arguments().contains("--endpoint"))return peer(app);
  try {
    require(argc>=3,"Usage: ui_health_tests scratch resources [render]");fs::path scratch=fs::path(QString::fromUtf8(argv[1]).toStdWString());
    Json report; bool render=argc>3;
    if(render)report["render"]=run_case(scratch,QString::fromUtf8(argv[2]),"render",true);
    else for(auto name:{"spindle-finishing","spindle-running","spindle-reject","spindle-race","spindle-operation","telemetry-loss","telemetry-stale"})report[name]=run_case(scratch,QString::fromUtf8(argv[2]),name,false);
    persistence::durable_json(scratch/"result.json",report);std::cout<<report.dump(2)<<std::endl;return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
}
