#include <contour/ui.hpp>
#include <contour/companion/host.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QFile>
#include <QFutureWatcher>
#include <QLineEdit>
#include <QLabel>
#include <QPushButton>
#include <QSslCertificate>
#include <QTest>
#include <QWebSocket>
#include <algorithm>
#include <fstream>
#include <iostream>
using namespace contour;
using domain::Json;
namespace {
void require(bool v,const char *why){if(!v)throw std::runtime_error(why);}
void settle(int ms){QElapsedTimer t;t.start();while(t.elapsed()<ms){qApp->processEvents();QThread::msleep(1);}}
template<class F>void until(F f,int ms=10000){QElapsedTimer t;t.start();while(!f()&&t.elapsed()<ms)settle(2);require(f(),"Companion UI fixture timed out");}
double percentile(std::vector<double> v,double p){std::sort(v.begin(),v.end());return v[std::min(v.size()-1,size_t(v.size()*p))];}
QPushButton *button(QWidget &p,const QString &text){for(auto b:p.findChildren<QPushButton*>())if(b->text()==text||b->property("launchText")==text)return b;for(auto b:p.findChildren<QPushButton*>())if(b->accessibleName()==text)return b;throw std::runtime_error("Missing button "+text.toStdString());}
}
int main(int argc,char **argv){QApplication app(argc,argv);Json report;std::string context="startup";
 try{
  require(argc==5,"Expected service, engine, scratch, resources");
  auto scratch=domain::path_from_utf8(argv[3])/domain::unique_id();std::filesystem::create_directories(scratch);
  service::Options opts;opts.simulation_only=true;opts.data=scratch;opts.engine=domain::path_from_utf8(argv[2]);
  domain::MachineConfig cfg;cfg.soft_limits_enabled=false;persistence::Store(scratch).save_config(cfg);
  ui::apply_theme(app,argv[4]);ui::Console window(opts,QString::fromUtf8(argv[1]),QString::fromUtf8(argv[4]));
  window.resize(1280,720);window.show();
  auto client=window.findChild<ipc::Client*>();Json state;std::map<std::uint64_t,Json> receipts;
  QObject::connect(client,&ipc::Client::received,&window,[&](const QByteArray &p){auto e=Json::parse(p.toStdString());
   if(e.at("kind")=="telemetry")state=e.at("body");else if(e.at("body").value("status",std::string{})!="Accepted")receipts[e.at("command").get<std::uint64_t>()]=e.at("body");});
  until([&]{return state.contains("phase");});
  require(!window.findChild<companion::Host*>(),"Companion allocated before opt-in");
  auto applied=[&](Json body){auto id=client->command(body);until([&]{return receipts.contains(id);});require(receipts[id].at("status")=="Applied","Simulation setup rejected");};
  applied({{"action","connect"},{"provider","simulation"}});applied({{"action","prepare"}});
  applied({{"action","home"},{"position",{0.,0.,0.}}});applied({{"action","reset"}});
  until([&]{return state.value("armed",false);});
  auto path=window.findChild<ui::Toolpath*>();auto geometry=std::make_shared<ui::Geometry>();
  geometry->path.moveTo(0,0);
  for(int i=0;i<100000;++i){auto x=double(i%500),y=std::sin(i*.002)*100;geometry->path.lineTo(x,y);geometry->points.push_back({x,y,0.});}
  geometry->minimum={0,-100,0};geometry->maximum={500,100,0};geometry->bounds=geometry->path.boundingRect();path->set(geometry);
  until([&]{auto workers=path->findChildren<QFutureWatcherBase*>();return std::all_of(workers.begin(),workers.end(),[](auto p){return p->isFinished();});});settle(100);
  auto measure=[&]{std::vector<double> samples;QImage image(window.size(),QImage::Format_ARGB32_Premultiplied);
   for(int i=0;i<180;++i){QElapsedTimer timer;timer.start();window.render(&image);samples.push_back(timer.nsecsElapsed()/1e6);settle(10);}
   return Json{{"samples",samples.size()},{"p50",percentile(samples,.5)},{"p95",percentile(samples,.95)},{"p99",percentile(samples,.99)}};};
  context="baseline render";std::cerr<<context<<'\n';
  auto baseline=client->command({{"action","mdi"},{"source","G21 G91 G1 X20 F60\nM2"}});
  until([&]{return state.value("phase",std::string{})=="Running";});
  report["companion_off_running_render_ms"]=measure();
  until([&]{return receipts.contains(baseline);},25000);until([&]{return state.at("machine")[0].get<double>()==20.;});
  context="desktop pairing and trust reset";
  std::string modalFailure;QTimer::singleShot(0,&window,[&]{try{
    auto dialog=qobject_cast<QDialog*>(QApplication::activeModalWidget());require(dialog,"Companion dialog missing");
    auto address=dialog->findChild<QComboBox*>("companionAddress");address->setCurrentIndex(address->findData("127.0.0.1"));
    auto enable=dialog->findChild<QPushButton*>("enableCompanion");enable->click();
    auto host=window.findChild<companion::Host*>();until([&]{return !host->link().isEmpty();});
    auto link=dialog->findChild<QLineEdit*>("companionLink");require(!link->text().contains('#'),"Secret shown before trust review");
    settle(60);auto statusLabel=dialog->findChild<QLabel*>("companionStatus");
    dialog->grab().save(QString::fromStdWString((scratch/"pairing-layout.png").wstring()));
    require(statusLabel->text().count('\n')==2 && statusLabel->height()>=statusLabel->fontMetrics().lineSpacing()*3,"Fingerprint lines are clipped");
    for(auto label:dialog->findChildren<QLabel*>())if(label->wordWrap())require(label->height()>=label->heightForWidth(label->width()),("Pairing instructions clipped: "+label->text().left(30).toStdString()+" height "+std::to_string(label->height())+" needed "+std::to_string(label->heightForWidth(label->width()))).c_str());
    dialog->grab().save(QString::fromStdWString((scratch/"pairing-dark.png").wstring()));
    auto trusted=button(*dialog,"Certificate installed and trusted on my iPad");trusted->click();require(link->text().contains('#'),"Trusted identity did not reveal link");
    enable->click();until([&]{return !host->enabled();});enable->click();until([&]{return !host->link().isEmpty();});
    require(!trusted->isChecked()&&!link->text().contains('#'),"Trust persisted across listener restart");
    dialog->accept();
   }catch(const std::exception &e){modalFailure=e.what();if(auto d=qobject_cast<QDialog*>(QApplication::activeModalWidget()))d->reject();}});
  window.findChild<QPushButton*>("companionButton")->click();require(modalFailure.empty(),modalFailure.c_str());
  auto host=window.findChild<companion::Host*>();require(host&&host->enabled(),"Companion did not start");
  require(window.findChild<QPushButton*>("companionButton")->isChecked(),"Companion header does not show enabled");
  // Trust only this fixture's exported certificate in this socket, never the OS.
  context="strict certificate validation";std::cerr<<context<<'\n';
  QFile certificate(QString::fromStdWString((scratch/"companion"/"https-127.0.0.1.cer").wstring()));require(certificate.open(QIODevice::ReadOnly),"Public certificate missing");
  QSslCertificate cert(certificate.readAll(),QSsl::Der);require(!cert.isNull(),"Invalid certificate");
  QUrl url(host->link());const auto token=url.fragment();url.setFragment({});auto origin=url.toString();
  QWebSocket socket(origin);auto ssl=socket.sslConfiguration();ssl.addCaCertificate(cert);ssl.setPeerVerifyMode(QSslSocket::VerifyPeer);socket.setSslConfiguration(ssl);
  bool paired=false;std::string socketError;std::uint64_t samples=0,bytes=0,geometryMessages=0;Json latest;
  QObject::connect(&socket,&QWebSocket::errorOccurred,&window,[&]{socketError+=socket.errorString().toStdString();});
  QObject::connect(&socket,&QWebSocket::sslErrors,&window,[&](const QList<QSslError>&errors){for(auto &e:errors)socketError+=e.errorString().toStdString()+"; ";});
  QObject::connect(&socket,&QWebSocket::connected,&window,[&]{socket.sendTextMessage(QString::fromStdString(Json{{"type","auth"},{"token",token.toStdString()}}.dump()));});
  QObject::connect(&socket,&QWebSocket::textMessageReceived,&window,[&](const QString &s){auto j=Json::parse(s.toStdString());
   if(j.value("type",std::string{})=="paired")paired=true;
   if(j.value("type",std::string{})=="geometry")++geometryMessages;
   if(j.value("type",std::string{})=="state"){++samples;bytes+=s.toUtf8().size();latest=j.at("body");}});
  QTimer heartbeat;heartbeat.setInterval(500);QObject::connect(&heartbeat,&QTimer::timeout,&window,[&]{if(paired)socket.sendTextMessage("{\"type\":\"alive\"}");});heartbeat.start();
  url.setScheme("wss");url.setPath("/live");socket.open(url);until([&]{return paired||!socketError.empty();});require(socketError.empty(),socketError.c_str());until([&]{return samples>=3;});
  context="active companion render and program independence";std::cerr<<context<<'\n';
  auto run=client->command({{"action","mdi"},{"source","G21 G91 G1 X20 F60\nM2"}});until([&]{return state.value("phase",std::string{})=="Running";});
  QElapsedTimer elapsed;elapsed.start();auto initialSamples=samples,initialBytes=bytes;
  report["companion_on_running_render_ms"]=measure();
  report["monitor_samples"]=samples-initialSamples;report["monitor_payload_bytes_per_second"]=(bytes-initialBytes)*1000./elapsed.elapsed();
  std::vector<double> projectionTimes;
  for(int i=0;i<100;++i){QElapsedTimer timer;timer.start();auto payload=host->projection();payload["display"].erase("geometry");auto encoded=payload.dump();projectionTimes.push_back(timer.nsecsElapsed()/1e6);require(!encoded.empty(),"Missing monitor payload");}
  report["cached_status_projection_and_json_ms"]={{"samples",100},{"p95",percentile(projectionTimes,.95)},{"p99",percentile(projectionTimes,.99)}};
  report["geometry_messages"]=geometryMessages;require(geometryMessages==1,"Geometry retransmitted without change");
  require(!receipts.contains(run),"Program unexpectedly stopped while monitoring");
  until([&]{return receipts.contains(run);},25000);require(receipts[run].at("status")=="Applied","Monitoring interrupted program");
  until([&]{return state.at("machine")[0].get<double>()==40.;});
  context="local Stop remains responsive with live monitoring";std::cerr<<context<<'\n';
  auto run2=client->command({{"action","mdi"},{"source","G21 G91 G1 X20 F120\nM2"}});until([&]{return state.value("phase",std::string{})=="Running";});
  require(host->enabled()&&socket.state()==QAbstractSocket::ConnectedState,"Companion absent during Stop measurement");
  QElapsedTimer stopTime;stopTime.start();QTest::mousePress(button(window,"Cycle Stop"),Qt::LeftButton);until([&]{return !state.value("armed",true);},2000);
  report["local_stop_to_disabled_telemetry_ms"]=stopTime.elapsed();QTest::mouseRelease(button(window,"Cycle Stop"),Qt::LeftButton);
  until([&]{return receipts.contains(run2);});
  applied({{"action","reset"}});until([&]{return state.value("armed",false);});
  auto start=state.at("machine")[0].get<double>();
  auto independent=client->command({{"action","mdi"},{"source","G21 G91 G1 X2 F120\nM2"}});until([&]{return state.value("phase",std::string{})=="Running";});
  socket.close();host->stop();until([&]{return !host->enabled();});until([&]{return receipts.contains(independent);});
  require(receipts[independent].at("status")=="Applied","Gateway loss interrupted ordinary execution");
  until([&]{return std::abs(state.at("machine")[0].get<double>()-start-2.)<.001;});require(state.value("armed",false),"Gateway loss disabled PC-owned job");
  // Capture the other theme after the matched running benchmarks, so a global
  // stylesheet/cache reset is not introduced only between off/on samples.
  ui::apply_theme(app,argv[4],true);settle(100);
  QTimer::singleShot(0,&window,[&]{auto d=qobject_cast<QDialog*>(QApplication::activeModalWidget());if(d){settle(60);d->grab().save(QString::fromStdWString((scratch/"pairing-light.png").wstring()));d->accept();}});
  window.findChild<QPushButton*>("companionButton")->click();
  report["strict_tls_trust_passed"]=true;report["trust_ack_reset_passed"]=true;
  report["hardware_accessed"]=false;report["functional_checks_passed"]=true;report["scratch"]=scratch.string();
  report["render_budget_met"]=report["companion_on_running_render_ms"]["p95"].get<double>()<=16.7&&report["companion_on_running_render_ms"]["p99"].get<double>()<=33.;
  report["passed"]=report["render_budget_met"];
  std::ofstream(scratch/"results.json")<<report.dump(2);std::cout<<report.dump(2)<<'\n';
  require(report["render_budget_met"],"Active companion rendering exceeded the existing 16.7/33 ms targets");
  window.close();until([&]{return !client->isRunning();});return 0;
 }catch(const std::exception &e){std::cerr<<context<<": "<<e.what()<<'\n';return 1;}}
