#include <contour/ipc/client.hpp>
#include <QCoreApplication>
#include <QLocalServer>
#include <QLocalSocket>
#include <QElapsedTimer>
#include <QTimer>
#include <fstream>
#include <iostream>
using namespace contour;
using domain::Json;
namespace {
void require(bool value,const char *why){if(!value)throw std::runtime_error(why);}
void settle(int ms){QElapsedTimer t;t.start();while(t.elapsed()<ms){qApp->processEvents();QThread::msleep(1);}}
template<class F>void until(F f,int ms=6000){QElapsedTimer t;t.start();while(!f()&&t.elapsed()<ms)settle(2);require(f(),"Timed out in companion gate fixture");}
int peer(QCoreApplication &app){
 auto args=app.arguments();auto arg=[&](const QString &key){return args.at(args.indexOf(key)+1);};
 const auto name=std::filesystem::path(arg("--data").toStdWString()).filename().string();
 std::ofstream log(std::filesystem::path(arg("--data").toStdWString())/"commands.jsonl");
 std::array<QLocalServer,3> servers;std::array<QLocalSocket*,3>sockets{};
 std::array<ipc::Decoder,3>dec{ipc::Decoder(false),ipc::Decoder(true),ipc::Decoder(false)};std::array<bool,3>hello{};
 std::uint64_t op=100,revision=0;bool armed=true,started=false;std::string phase="Ready";
 std::optional<ipc::Envelope> pending;
 auto session=[&]{return Json{{"boot","gate-peer"},{"generation",1},{"operation",op},{"snapshot_revision",revision}};};
 auto write=[&](int channel,const ipc::Envelope &e){if(sockets[channel]){sockets[channel]->write(ipc::encode(e,channel==1));sockets[channel]->flush();}};
 auto telemetry=[&]{++revision;auto s=session();s.update({{"phase",phase},{"connected",true},{"prepared",true},{"armed",armed},{"spindle_rpm",0.},{"revision",1},{"counts",{0,0,0}}});write(2,{ipc::Kind::Telemetry,"gate-peer",1,op,0,s});};
 auto result=[&](const ipc::Envelope &e,std::string status){write(0,{ipc::Kind::Result,"gate-peer",1,op,e.command,{{"action",e.body.at("action")},{"status",status},{"session",session()}}});};
 QTimer tick;tick.setInterval(100);QObject::connect(&tick,&QTimer::timeout,&app,telemetry);
 for(int i=0;i<3;++i){
  QObject::connect(&servers[i],&QLocalServer::newConnection,&app,[&,i]{
   auto sock=sockets[i]=servers[i].nextPendingConnection();QObject::connect(sock,&QLocalSocket::readyRead,&app,[&,i,sock]{
    for(auto &e:dec[i].append(sock->readAll())){
     if(!hello[i]){require(e.body.at("token")==arg("--token").toStdString(),"Authentication");hello[i]=true;write(i,{ipc::Kind::Hello,"gate-peer",1,100,0,Json::object()});
      if(!started&&hello[0]&&hello[1]&&hello[2]){started=true;telemetry();tick.start();
       if(name=="pre-reset"||name=="pre-expire")QTimer::singleShot(100,&app,[&]{write(0,{ipc::Kind::Result,"gate-peer",1,100,9999,{{"action","gate"},{"status","Applied"}}});});
      }continue;}
     if(e.kind!=ipc::Kind::Command)continue;
     const auto action=e.body.value("action",std::string{});log<<Json{{"action",action},{"operation",e.operation},{"command",e.command}}.dump()<<'\n';log.flush();
     if(action=="jog"||action=="probe"){
      pending=e;op=e.command;phase="Planning";telemetry();
      QTimer::singleShot(name=="accept-expire"?400:0,&app,[&,e]{result(e,"Accepted");});
     }else if(action=="activate"){
      phase="Running";telemetry();
      if(name=="jog-loss")QTimer::singleShot(500,&app,[&]{phase="Ready";result(*pending,"Applied");pending.reset();telemetry();});
     }else if(action=="stop"){
      if(e.operation!=op){result(e,"Rejected");continue;}
      armed=false;phase="Stopped";result(e,"Applied");
      if(pending){result(*pending,"Applied");pending.reset();}telemetry();
     }else if(action=="shutdown"){result(e,"Applied");QTimer::singleShot(10,&app,&QCoreApplication::quit);}
    }
   });
  });require(servers[i].listen(arg("--endpoint")+QStringList{"-normal","-priority","-telemetry"}[i]),"Cannot open fixture pipe");
 }
 QTimer::singleShot(15000,&app,&QCoreApplication::quit);return app.exec();
}
Json test(const std::filesystem::path &root,const std::string &name){
 service::Options options;options.simulation_only=true;options.data=root/name;std::filesystem::create_directories(options.data);
 std::atomic<bool> barrier{},release{};ipc::Client client;
 struct ReleaseOnExit {std::atomic<bool> &flag;~ReleaseOnExit(){flag=true;}} releaseOnExit{release};
 std::shared_ptr<ipc::RemotePermit> permit;
 std::map<std::uint64_t,Json> results;
 QObject::connect(&client,&ipc::Client::received,&client,[&](const QByteArray &packet){
  auto e=Json::parse(packet.toStdString());if(e.at("kind")!="result")return;auto b=e.at("body");
  if(b.value("action",std::string{})=="gate"){barrier=true;while(!release.load())QThread::msleep(1);}
  if(name=="activation-cancel"&&permit&&b.value("status",std::string{})=="Accepted")permit->cancelled=true;
 },Qt::DirectConnection);
 QObject::connect(&client,&ipc::Client::received,qApp,[&](const QByteArray &packet){auto e=Json::parse(packet.toStdString());
  if(e.at("kind")=="result" && e.at("body").value("status",std::string{})!="Accepted")results[e.at("command").get<std::uint64_t>()]=e.at("body");});
 client.launch(QCoreApplication::applicationFilePath(),options);until([&]{return client.state().value("phase",std::string{})=="Ready";});
 if(name=="pre-reset"||name=="pre-expire")until([&]{return barrier.load();});
 permit=std::make_shared<ipc::RemotePermit>();permit->probe=name=="probe-loss";
 permit->expires_ms=ipc::RemotePermit::now()+(name=="accept-expire"||name=="pre-expire"?100:2000);
 auto id=client.remote_command({{"action",permit->probe?"probe":"jog"},{"step",1.},{"vector",{1.,0.,0.}},{"feed",300.},{"input_generation",1}},client.state(),permit);
 std::uint64_t stop{};
 if(name=="pre-reset")stop=client.remote_stop();
 if(name=="pre-expire")QThread::msleep(150);
 release=true;
 if(name=="jog-loss"||name=="probe-loss"){
  until([&]{return client.state().value("phase",std::string{})=="Running";});permit->cancelled=true;
 }
 until([&]{return results.contains(id)&&(!stop||results.contains(stop));});settle(100);
 auto armed=client.state().value("armed",false);
 if(name=="pre-reset"||name=="accept-expire"||name=="activation-cancel"||name=="probe-loss")require(!armed,"Stop did not disable the intended operation");
 if(name=="jog-loss"||name=="pre-expire")require(armed,"Lost authorization stopped a committed bounded jog or idle machine");
 client.finish();client.wait(4000);settle(10);
 std::ifstream in(options.data/"commands.jsonl");std::string line;Json commands=Json::array();int activates=0,jogs=0,stops=0;
 while(std::getline(in,line)){auto j=Json::parse(line);commands.push_back(j);auto a=j.value("action",std::string{});activates+=a=="activate";jogs+=a=="jog";stops+=a=="stop";}
 if(name=="pre-reset"||name=="pre-expire")require(!jogs&&!activates,"Cancelled undispatched step reached service");
 if(name=="accept-expire"||name=="activation-cancel")require(!activates,"Cancelled reservation activated");
 if(name=="jog-loss")require(activates==1 && !stops,"Bounded jog was interrupted by browser loss");
 if(name=="pre-reset")for(auto &c:commands)if(c.at("action")=="stop")require(c.at("operation")==100,"Stop targeted an operation never created");
 return {{"case",name},{"armed",armed},{"commands",commands},{"passed",true}};
}
}
int main(int argc,char **argv){QCoreApplication app(argc,argv);
 try{if(app.arguments().contains("--endpoint"))return peer(app);require(argc>1,"Expected scratch");
  auto root=domain::path_from_utf8(argv[1])/domain::unique_id();Json cases=Json::array();
  for(auto name:{"pre-reset","pre-expire","accept-expire","activation-cancel","jog-loss","probe-loss"})cases.push_back(test(root,name));
  std::ofstream(root/"results.json")<<cases.dump(2);std::cout<<cases.dump(2)<<'\n';return 0;
 }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
