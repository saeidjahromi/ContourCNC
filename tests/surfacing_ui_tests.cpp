#include <QMessageBox>
#include <contour/ui.hpp>
#include <contour/surfacing.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QAction>
#include <QDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QTabWidget>
#include <QElapsedTimer>
#include <QThread>
#include <QTest>
#include <iostream>
using namespace contour;
using namespace contour::domain;
int main(int argc,char **argv) {
  QApplication app(argc,argv);unsigned checks{};std::string stage="startup";
  auto require=[&](bool ok,const std::string &why){if(!ok){std::cerr<<"FAILED at "<<stage<<": "<<why<<std::endl;throw std::runtime_error(why);}++checks;};
  auto wait=[&](auto condition,int ms=30000){QElapsedTimer t;t.start();while(!condition()){
    app.processEvents(QEventLoop::AllEvents,5);QThread::msleep(2);if(t.elapsed()>ms){std::cerr<<"FAILED Timeout: "<<stage<<std::endl;throw std::runtime_error("Timeout: "+stage);}}};
  auto button=[&](QObject *p,const char *name){auto *b=p->findChild<QPushButton *>(name);require(b,std::string("Missing button: ")+name);return b;};
  try {
    if(argc<5)throw std::runtime_error("Expected service, engine, scratch and resources");
    const auto root=std::filesystem::absolute(path_from_utf8(argv[3]))/unique_id();
    MachineConfig cfg;cfg.tool_length_mode="touch_off";cfg.max_feed={4000.,4000.,4000.};cfg.set_work_offset({100.,100.,-20.});
    persistence::Store(root).save_config(cfg);
    const auto gcode_folder=root/"operator-gcode";
    std::filesystem::create_directories(gcode_folder);
    const Json file_history{{"last_folder",path_to_utf8(gcode_folder)},
                            {"recent",Json::array({path_to_utf8(gcode_folder/"neck.nc")})}};
    persistence::durable_json(root/"file-history.json",file_history);
    service::Options options;options.data=root;options.engine=path_from_utf8(argv[2]);options.simulation_only=true;
    ui::apply_theme(app,argv[4]);
    {
      ui::Console window(options,QString::fromLocal8Bit(argv[1]),QString::fromLocal8Bit(argv[4]));
      auto *client=window.findChild<ipc::Client *>();require(client,"Missing client");Json status;std::map<std::uint64_t,Json> replies;
      QObject::connect(client,&ipc::Client::received,&window,[&](const QByteArray &bytes){auto j=Json::parse(bytes.toStdString());
        if(j.at("kind")=="telemetry")status=j.at("body");
        if(j.at("kind")=="result"&&j.at("body").value("status","")!="Accepted")replies[j.at("command").get<std::uint64_t>()]=j.at("body");});
      window.resize(1280,720);window.show();wait([&]{return !status.empty();});
      auto send=[&](Json cmd){const auto n=client->command(cmd);wait([&]{return replies.contains(n);});require(replies[n].value("status","")=="Applied",replies[n].dump());};
      send({{"action","connect"},{"provider","simulation"}});send({{"action","home"},{"position",{100.,100.,-15.}}});send({{"action","reset"}});
      wait([&]{return status.value("armed",false);});
      button(&window,"surfaceStock")->click();auto *d=window.findChild<QDialog *>("surfacingDialog");require(d,"Wizard did not open");
      auto *tabs=d->findChild<QTabWidget *>("surfaceTabs");require(tabs&&tabs->count()==3,"Wizard steps missing");
      require(d->width()<=1000&&d->height()<=660,"Wizard too large for operator screen");
      require(!button(d,"surfaceGenerate")->isEnabled(),"Incomplete setup can generate");
      stage="record first corner";wait([&]{return button(d,"surfaceCorner1")->isEnabled();});
      const auto machine=status.at("machine");button(d,"surfaceCorner1")->click();button(d,"surfaceUseTop")->click();
      require(status.at("machine")==machine,"Capturing position moved simulated machine");
      {
        // Jog with the keyboard while this window stays open, to reach the
        // next corner without going back to the main window.
        stage="keyboard jog inside the surfacing window";
        auto *keyJog=button(d,"surfaceKeyboardJog");
        if(!keyJog->isChecked())keyJog->click();
        require(keyJog->isChecked(),"Keyboard jog did not turn on from the surfacing window");
        d->activateWindow();require(QTest::qWaitForWindowActive(d),"Surfacing window did not become active");QTest::qWait(150); // let the main window's deactivation arrive, as it has long before a real key press
        const double x0=status.at("machine")[0].get<double>();
        QTest::keyPress(d,Qt::Key_Right);QTest::qWait(350);const double xEarly=status.at("machine")[0].get<double>();QTest::qWait(400);const double xLate=status.at("machine")[0].get<double>();QTest::keyRelease(d,Qt::Key_Right);
        require(xLate>xEarly+.1,"A held key stopped jogging while the surfacing window was in front: x0="+std::to_string(x0)+" early="+std::to_string(xEarly)+" late="+std::to_string(xLate));
        wait([&]{return status.at("machine")[0].get<double>()>x0+.05&&status.value("phase",std::string{})=="Ready";},10000);
        require(d->isVisible(),"Jogging closed the surfacing window");
        keyJog->click();require(!keyJog->isChecked(),"Keyboard jog did not turn off from the surfacing window");
      }
      button(d,"surfaceJog")->click();require(!d->isVisible(),"Jog did not return to main window");
      send({{"action","mdi"},{"source","G21G90G54G1X2Y2F4000"}});
      wait([&]{return status.value("phase",std::string{})=="Ready";});
      button(&window,"surfaceStock")->click();require(window.findChild<QDialog *>("surfacingDialog")==d,"Reopening lost wizard draft");
      wait([&]{return button(d,"surfaceCorner2")->isEnabled();});button(d,"surfaceCorner2")->click();
      tabs->setCurrentIndex(2);
      auto set=[&](const char *name,double value){auto *f=d->findChild<QDoubleSpinBox *>(name);require(f,std::string("Missing field: ")+name);f->setValue(value);};
      set("surfaceDiameter",2.);set("surfaceRemoval",.1);set("surfaceStepdown",.1);set("surfaceClearance",2.);
      set("surfaceFeed",4000.);set("surfacePlunge",2000.);set("surfaceStepover",80.);
      stage="ready to generate";wait([&]{return button(d,"surfaceGenerate")->isEnabled();});
      require(d->findChild<QLabel *>("surfaceDimensions")->text().contains("2.00"),"Captured dimensions incorrect");
      require(!button(d,"surfaceAnotherLayer")->isEnabled(),"Next layer available before any completed job");
      stage="saved draft reopen";d->close();QCoreApplication::sendPostedEvents(nullptr,QEvent::DeferredDelete);
      button(&window,"surfaceStock")->click();d=window.findChild<QDialog *>("surfacingDialog");require(d,"Saved wizard did not reopen");
      tabs=d->findChild<QTabWidget *>("surfaceTabs");tabs->setCurrentIndex(2);
      wait([&]{return button(d,"surfaceGenerate")->isEnabled();});
      require(d->findChild<QDoubleSpinBox *>("surfaceDiameter")->value()==2.,"Saved cutter diameter lost");
      require(d->findChild<QLabel *>("surfaceTopReadout")->text().contains("-20.000"),"Saved stock top lost");
      stage="invalid travel message";set("surfaceDiameter",200.);button(d,"surfaceGenerate")->click();
      auto *notice=d->findChild<QLabel *>("surfaceNotice");
      wait([&]{return notice->text().contains("machine travel");});
      QTest::qWait(450);require(notice->text().contains("machine travel"),"Error vanished on the next telemetry refresh");
      set("surfaceDiameter",2.);
      d->grab().save(QString::fromStdWString((root/"surfacing-cutting-dark.png").wstring()));
      tabs->setCurrentIndex(0);d->grab().save(QString::fromStdWString((root/"surfacing-capture-dark.png").wstring()));
      auto *light=window.findChild<QAction *>("lightTheme");require(light,"Light theme missing");light->trigger();
      d->grab().save(QString::fromStdWString((root/"surfacing-capture-light.png").wstring()));
      tabs->setCurrentIndex(2);d->grab().save(QString::fromStdWString((root/"surfacing-cutting-light.png").wstring()));
      stage="generate surfacing";button(d,"surfaceGenerate")->click();wait([&]{return !d->isVisible();},90000); // generation can take >30 s on a fully loaded PC
      auto *plot=window.findChild<ui::Toolpath *>("mainToolpath");require(plot,"No main plot");
      QPushButton *cycle=nullptr;for(auto *b:window.findChildren<QPushButton *>())if(b->text()=="Cycle Start")cycle=b;
      require(cycle,"No cycle start");wait([&]{return plot->program_geometry()&&cycle->isEnabled();});
      require(persistence::read_json(root/"file-history.json")==file_history,"Surfacing replaced the normal G-code folder or recent files");
      auto *file_name=window.findChild<QLabel *>("fileName");
      require(file_name&&file_name->text()=="Stock surfacing","Generated job has an unreadable file title");
      require(status.at("machine")==Json(Vec3{102.,102.,-15.}),"Generating G-code moved machine");
      auto job=surfacing::latest(root);require(job.at("settings").at("top")==-20.,"Wizard used current Z instead of work Z0");
      const auto hash=job.at("source_hash").get<std::string>();
      stage="run generated surfacing";QTimer::singleShot(20, [] {
        if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
          if(box->windowTitle()=="Start cycle") box->button(QMessageBox::Yes)->click();
      });cycle->click();
      wait([&]{return status.value("phase",std::string{})=="Running";});
      wait([&]{return status.value("message",std::string{})=="Complete";});
      require(surfacing::completed_depth(surfacing::load(root,hash),false)==.1,"Simulation completion missing");
      button(&window,"surfaceStock")->click();tabs->setCurrentIndex(2);
      wait([&]{return button(d,"surfaceAnotherLayer")->isEnabled();});button(d,"surfaceAnotherLayer")->click();
      require(d->findChild<QLabel *>("surfaceDepthSummary")->text().contains("1.100"),"Another millimetre ignored previous completed depth");
      require(!button(d,"surfaceCorner1")->isEnabled(),"Follow-up layer permits accidental area change");
      d->grab().save(QString::fromStdWString((root/"surfacing-next-layer.png").wstring()));
      button(d,"surfaceNewStock")->click();require(!button(d,"surfaceGenerate")->isEnabled(),"New stock retained old captured area");
      tabs->setCurrentIndex(0);d->findChild<QComboBox *>("surfaceCaptureMode")->setCurrentIndex(1);
      require(button(d,"surfaceCorner4")->isVisible(),"Four-corner mode missing capture control");
      require(d->height()<=660,"Four-corner setup exceeds operator screen");
      d->grab().save(QString::fromStdWString((root/"surfacing-four-corners.png").wstring()));
      d->close();app.processEvents();
      require(!status.value("physical",true),"Physical controller reached");send({{"action","disconnect"}});window.close();
    }
    std::cout<<Json{{"passed",checks},{"hardware_accessed",false},{"data",path_to_utf8(root)}}.dump(2)<<'\n';return 0;
  }catch(const std::exception &e){std::cerr<<Json{{"passed",checks},{"stage",stage},{"error",e.what()}}.dump(2)<<'\n';return 1;}
}
