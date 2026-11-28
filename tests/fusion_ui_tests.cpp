#include <contour/ui.hpp>
#include <contour/fusion.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QCryptographicHash>
#include <QFile>
#include <QDir>
#include <QJsonDocument>
#include <QProcess>
#include <QListView>
#include <QAction>
#include <QDialog>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QThread>
#include <QUuid>
#include <iostream>
using namespace contour;
namespace {
void require(bool v,const char *s){if(!v)throw std::runtime_error(s);}
void settle(int ms){QElapsedTimer t;t.start();while(t.elapsed()<ms){qApp->processEvents();QThread::msleep(1);}}
template<class F>void until(F f,int ms=10000){QElapsedTimer t;t.start();while(!f()&&t.elapsed()<ms)settle(2);require(f(),"Timed out");}
void write(const QString&p,const QByteArray&bytes){QFile f(p);require(f.open(QIODevice::WriteOnly),"Cannot create fixture");require(f.write(bytes)==bytes.size(),"Short fixture write");}
QString job(const QString&data,const QByteArray&source){
 auto id=QUuid::createUuid().toString(QUuid::Id128);auto dir=data+"/fusion-inbox/"+id;QDir().mkpath(dir);
 write(dir+"/neck.tap",source);
 QJsonObject m{{"schema",1},{"id",id},{"file","neck.tap"},{"sha256",QString(QCryptographicHash::hash(source,QCryptographicHash::Sha256).toHex())},
 {"document","Guitar"},{"program","Back"},{"post","Test post"},{"created","2026-11-04T10:00:00Z"}};
 write(dir+"/manifest.json",QJsonDocument(m).toJson());return id;
}
QString deliver(const QString&helper,const QString&data,const QString&id){
 QProcess p;p.start(helper,{"--data",data,"--id",id,"--no-launch"});
 until([&]{return p.state()==QProcess::NotRunning;});
 const auto output=p.readAllStandardOutput()+p.readAllStandardError();
 require(p.exitCode()==0,output.constData());return QString::fromUtf8(output);
}
}
int main(int argc,char**argv){QApplication app(argc,argv);try{
 require(argc==6,"Expected helper service engine resources scratch");
 QString data=QString::fromUtf8(argv[5])+"/"+QUuid::createUuid().toString(QUuid::Id128);QDir().mkpath(data);
 const QByteArray originalBytes="G21 G90\nG1 X10 F60\nM30\n";
 const auto first=job(data,originalBytes);
 require(fusion::read_job(data,first).document=="Guitar","Metadata mismatch");
 {int requests=0;fusion::Receiver starting(data,[&](const QString&){
    if(++requests<3)return QJsonObject{{"ok",false},{"retry",true},{"message","Starting"}};
    return QJsonObject{{"ok",true},{"message","Ready"}};
  });require(deliver(argv[1],data,first).contains("Ready")&&requests==3,"Startup notification did not wait for readiness");}
 bool rejected=false;try{fusion::read_job(data,"../escape");}catch(...){rejected=true;}require(rejected,"Traversal accepted");
 const auto malformed=job(data,"M30\n");auto dir=data+"/fusion-inbox/"+malformed;
 write(dir+"/manifest.json",QByteArray(65537,'a'));rejected=false;try{fusion::read_job(data,malformed);}catch(...){rejected=true;}require(rejected,"Oversized manifest accepted");
 service::Options opts;opts.simulation_only=true;opts.data=data.toStdWString();opts.engine=QString::fromUtf8(argv[3]).toStdWString();
 domain::MachineConfig cfg;cfg.soft_limits_enabled=false;persistence::Store(opts.data).save_config(cfg);
 ui::apply_theme(app,argv[4]);ui::Console window(opts,argv[2],argv[4]);window.show();
 auto client=window.findChild<ipc::Client*>();domain::Json state;std::map<std::uint64_t,domain::Json> receipts;
 QObject::connect(client,&ipc::Client::received,&window,[&](const QByteArray&p){auto e=domain::Json::parse(p.toStdString());
 if(e.at("kind")=="telemetry")state=e.at("body");else if(e.at("body").value("status",std::string{})!="Accepted")receipts[e.at("command").get<std::uint64_t>()]=e.at("body");});
 until([&]{return state.contains("phase");});
 ui::CodeModel *code=nullptr;for(auto view:window.findChildren<QListView*>())if(auto model=dynamic_cast<ui::CodeModel*>(view->model()))code=model;require(code,"Missing code model");
 auto message=deliver(argv[1],data,first);until([&]{return code->lines.contains("G1 X10 F60");});
 require(!state.value("connected",true)&&!state.value("armed",true),"Transfer connected or armed controller");
 require(deliver(argv[1],data,first).contains("Already received"),"Duplicate transfer reloaded");
 auto apply=[&](domain::Json b){auto id=client->command(b);until([&]{return receipts.contains(id);});require(receipts[id].at("status")=="Applied","Simulation setup failed");};
 apply({{"action","connect"},{"provider","simulation"}});apply({{"action","prepare"}});
 apply({{"action","home"},{"position",{0.,0.,0.}}});apply({{"action","reset"}});until([&]{return state.value("armed",false);});
 const auto original=code->lines;
 const auto beforeStart=job(data,"G21 G90\nG1 X3 F600\nM30\n");
 require(deliver(argv[1],data,beforeStart).contains("current job stays"),"Enabled idle machine accepted an automatic load");
 require(code->lines==original,"Enabled idle source changed");
 auto command=client->command({{"action","run"},{"path",fusion::read_job(data,first).file.toStdString()},
    {"source_hash",QCryptographicHash::hash(originalBytes,QCryptographicHash::Sha256).toHex().toStdString()},
    {"preview_start",state.at("machine")},{"original_start",state.at("machine")},{"from_line",1},
    {"config_signature",planner::config_signature(domain::MachineConfig::from_json(state.at("config")))}});
 until([&]{return state.value("phase",std::string{})=="Running";});
 auto second=job(data,"G21 G90\nG1 X2 F600\nM30\n");
 require(deliver(argv[1],data,second).contains("current job stays"),"Running transfer not queued");
 require(code->lines==original,"Running job changed");require(state.value("phase",std::string{})=="Running","Transfer interrupted operation");
 apply({{"action","stop"}});until([&]{return !state.value("armed",true);});settle(300);
 require(code->lines==original,"Queued job auto-loaded after stop");
 const auto record=persistence::Store(opts.data / "simulation").recovery();
 require(record.value("origin",std::string{})=="run","File recovery missing");
 const auto saved=QString::fromStdString(record.at("source_path").get<std::string>());
 QFile retained(saved);require(retained.open(QIODevice::ReadOnly),"Recovery copy missing");
 require(retained.readAll()==originalBytes,"Recovery copy replaced by later Fusion job");retained.close();
 require(record.at("source_hash")==QCryptographicHash::hash(originalBytes,QCryptographicHash::Sha256).toHex().toStdString(),"Recovery identity changed");
 QString modalError;
 for(bool light:{false,true}){
   ui::apply_theme(app,argv[4],light);
   QTimer::singleShot(50,&window,[&]{try{
     auto d=qobject_cast<QDialog*>(QApplication::activeModalWidget());require(d,"Fusion dialog missing");
     auto load=d->findChild<QPushButton*>("loadFusionJob");require(load && load->isEnabled(),"Disabled idle machine cannot review transfer");
     require(d->width()<=1280&&d->height()<=720,"Fusion dialog exceeds operator screen");
     d->grab().save(data+(light?"/fusion-light.png":"/fusion-dark.png"));d->reject();
   }catch(const std::exception&e){modalError=e.what();if(auto d=qobject_cast<QDialog*>(QApplication::activeModalWidget()))d->reject();}});
   window.findChild<QAction*>("fusionTransfers")->trigger();require(modalError.isEmpty(),modalError.toUtf8().constData());
 }
 auto tampered=job(data,"G21\nM30\n");write(data+"/fusion-inbox/"+tampered+"/neck.tap","G21\nG1 X999 F600\nM30\n");
 deliver(argv[1],data,tampered);settle(700);require(!code->lines.contains("G1 X999 F600"),"Changed bytes accepted");
 window.close();
 require(persistence::Store(opts.data / "simulation").recovery().at("source_path")==record.at("source_path"),"Recovery identity lost on close");
 std::cout<<"PASS: metadata limits, local transfer, dedup, auto-load without motion, enabled/start guard, busy queue, no post-stop replacement, exact recovery copy after new send and close, checksum rejection, both themes\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}}

