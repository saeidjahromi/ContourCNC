#include <QMessageBox>
#include <contour/ui.hpp>
#include <contour/planner/pin_holes.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QThread>
#include <iostream>
using namespace contour;
using namespace contour::domain;
int main(int argc,char **argv) {
  QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  QApplication app(argc,argv);unsigned checks{};std::string stage="startup";
  auto require=[&](bool ok,const char *why){if(!ok)throw std::runtime_error(why);++checks;};
  auto wait=[&](auto condition,int limit=20000){QElapsedTimer t;t.start();while(!condition()){
    app.processEvents(QEventLoop::AllEvents,5);QThread::msleep(2);
    if(t.elapsed()>limit)throw std::runtime_error("Timeout: "+stage);}};
  auto button=[&](QObject *parent,const char *name){auto *b=parent->findChild<QPushButton *>(name);require(b,"Missing pin-hole control");return b;};
  try {
    if(argc<5)throw std::runtime_error("Expected service, engine, scratch, resources");
    const auto root=std::filesystem::absolute(path_from_utf8(argv[3]))/unique_id();
    MachineConfig config;config.soft_limits_enabled=false;config.tool_length_mode="touch_off";
    persistence::Store(root).save_config(config);
    const std::string code="G21G90G94\nG1X11Y10Z-10F600\nG1Z-12\nG1Z-10\nG1X20\nG1Z-12\nG1Z-10\nM2\n";
    planner::PlanOptions opts;opts.engine_path=std::filesystem::absolute(path_from_utf8(argv[2]));opts.cache_directory=root/"preview";
    auto plan=planner::plan(code,config,{10.,10.,-10.},config.get_work_offset(),opts);
    auto record=pins::create(root,"Neck locating pins",code,planner::pin_placement(*plan,"neck-pins.nc",Json::object()));
    const auto id=record.at("id").get<std::string>();
    persistence::durable_json(root/"pin-holes-view.json",{{"selected",id},{"visible",true}});
    const auto mainFile=root/"neck-outline.nc";
    persistence::durable_bytes(mainFile,"G21G90G94\nG1X10Y10Z-10F600\nG1X30Y10\nG1X30Y40\nG1X10Y40\nG1X10Y10\nM2\n");
    service::Options options;options.data=root;options.engine=opts.engine_path;options.simulation_only=true;
    ui::apply_theme(app,argv[4]);
    {
      ui::Console window(options,QString::fromLocal8Bit(argv[1]),QString::fromLocal8Bit(argv[4]));
      Json status;std::map<std::uint64_t,Json> replies;
      auto *client=window.findChild<ipc::Client *>();require(client,"Missing client");
      QObject::connect(client,&ipc::Client::received,&window,[&](const QByteArray &bytes){
        auto j=Json::parse(bytes.toStdString());if(j.at("kind")=="telemetry")status=j.at("body");
        if(j.at("kind")=="result"&&j.at("body").value("status","")!="Accepted")replies[j.at("command").get<std::uint64_t>()]=j.at("body");});
      window.resize(1280,720);window.show();
      auto *path=window.findChild<ui::Toolpath *>("mainToolpath");require(path,"Missing plot");
      wait([&]{return !status.empty()&&path->pin_layer().geometry;});
      const auto fixed=path->pin_layer().geometry->points;
      require(path->pin_layer().visible,"Pin-hole visibility not restored");
      auto send=[&](Json command){auto n=client->command(command);wait([&]{return replies.contains(n);});
        if(replies[n].value("status","")!="Applied")throw std::runtime_error(replies[n].dump());};
      send({{"action","connect"},{"provider","simulation"}});
      wait([&]{return status.value("connected",false);});
      send({{"action","home"},{"position",{10.,10.,-10.}}});send({{"action","reset"}});
      wait([&]{return status.value("armed",false);});
      stage="main job preview";window.load_file(QString::fromStdWString(mainFile.wstring()));
      wait([&]{return bool(path->program_geometry());});
      require(path->pin_layer().geometry->points==fixed,"Loading main job moved reference pins");
      path->view(0.,90.);path->fit_job();
      stage="light theme";
      auto *light=window.findChild<QAction *>("lightTheme");
      auto *dark=window.findChild<QAction *>("darkTheme");require(light&&dark,"Theme choices missing");
      const auto revision=status.at("revision"), machine=status.at("machine");
      light->trigger();
      wait([&]{const auto jobs=path->findChildren<QFutureWatcherBase *>();
        return std::all_of(jobs.begin(),jobs.end(),[](auto *job){return job->isFinished();});});
      QElapsedTimer settled;settled.start();wait([&]{return settled.elapsed()>150;});
      require(app.property("contourLightTheme").toBool()&&light->isChecked(),"Light theme did not apply");
      require(path->grab().toImage().pixelColor(5,5)==QColor("#F9FAFB"),"Toolpath canvas did not use the Console Keys light palette");
      require(status.at("revision")==revision&&status.at("machine")==machine,"Theme change altered machine state");
      require(path->pin_layer().geometry->points==fixed,"Theme change moved reference geometry");
      window.smoke_screenshot(QString::fromStdWString((root/"light-console.png").wstring()));
      dark->trigger();require(!app.property("contourLightTheme").toBool(),"Dark theme did not restore");
      light->trigger();
      stage="offset notification";send({{"action","work_set"},{"axis",0},{"value",7.}});
      auto *notice=window.findChild<QLabel *>("pinPlacementNotice");require(notice,"Missing placement notice");
      wait([&]{return notice->isVisible()&&notice->text().contains("X+3.000");});
      require(path->pin_layer().geometry->points==fixed,"Changing work zero moved reference pins");
      require(!status.value("physical",true),"UI test reached a physical controller");
      window.smoke_screenshot(QString::fromStdWString((root/"pin-offset-warning.png").wstring()));
      send({{"action","work_set"},{"axis",0},{"value",10.}});
      wait([&]{return !notice->isVisible();});
      stage="pin library";button(&window,"pinHoles")->click();
      auto *dialog=window.findChild<QDialog *>("pinHolesDialog");require(dialog,"Pin library did not open");
      auto *selection=dialog->findChild<QComboBox *>("pinPatternSelection");
      wait([&]{return selection->count()==2;});
      require(selection->currentData().toString().toStdString()==id,"Saved pattern selection not restored");
      require(dialog->width()<=1280&&dialog->height()<=720,"Pin library exceeds operator screen");
      auto *show=dialog->findChild<QCheckBox *>("showPinHoles");show->setChecked(false);
      require(!path->pin_layer().visible,"Hide pin layer failed");show->setChecked(true);
      window.smoke_screenshot(QString::fromStdWString((root/"pin-library.png").wstring()));
      dialog->grab().save(QString::fromStdWString((root/"pin-dialog.png").wstring()));
      stage="pin milling load";wait([&]{return button(dialog,"loadPinForMilling")->isEnabled();});
      button(dialog,"loadPinForMilling")->click();
      QPushButton *cycle=nullptr;for(auto *b:window.findChildren<QPushButton *>())if(b->text()=="Cycle Start")cycle=b;
      require(cycle,"Missing Cycle Start");wait([&]{return cycle->isEnabled();});
      require(path->pin_layer().geometry->points==fixed,"Load for milling moved reference");
      QTimer::singleShot(20, [] {
        if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
          if(box->windowTitle()=="Start cycle") box->button(QMessageBox::Yes)->click();
      });cycle->click();stage="pin simulator completion";
      wait([&]{return status.value("pin_holes",Json::object()).value("status",std::string{})=="Complete";});
      require(!pins::load(root,id).contains("completed_placement"),"UI simulation certified cutting");
      require(status.at("message")=="Complete","Pin-hole simulator job incomplete");
      stage="independent pin import";button(&window,"pinHoles")->click();
      dialog=window.findChild<QDialog *>("pinHolesDialog");require(dialog,"Library did not reopen");
      const auto imported=root/"second-pin-pattern.nc";
      persistence::durable_bytes(imported,code);
      auto before=path->program_geometry();
      QTimer::singleShot(40,dialog,[&]{if(auto *picker=qobject_cast<QFileDialog *>(QApplication::activeModalWidget())){
        picker->selectFile(QString::fromStdWString(imported.wstring()));QMetaObject::invokeMethod(picker,"accept",Qt::DirectConnection);}});
      button(dialog,"addPinGcode")->click();
      selection=dialog->findChild<QComboBox *>("pinPatternSelection");
      wait([&]{return selection->count()==3;});
      require(path->program_geometry()==before,"Independent pin import replaced main program");
      require(pins::list(root).size()==2,"Imported pattern was not saved");
      require(!status.value("physical",true),"Import accessed real machine");
      stage="capture binds current program";
      // Generate is needed only if the service revision changed after movement.
      dialog->close();button(&window,"generateToolpath")->click();
      wait([&]{return bool(path->program_geometry())&&button(&window,"generateToolpath")->isEnabled();});
      button(&window,"pinHoles")->click();dialog=window.findChild<QDialog *>("pinHolesDialog");
      wait([&]{return button(dialog,"capturePinPattern")->isEnabled();});button(dialog,"capturePinPattern")->click();
      stage="capture saved to library";
      selection=dialog->findChild<QComboBox *>("pinPatternSelection");wait([&]{return selection->count()==4;});
      const auto captured=selection->currentData().toString().toStdString();
      stage="captured pattern completes";dialog->close();wait([&]{return cycle->isEnabled();});QTimer::singleShot(20, [] {
        if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
          if(box->windowTitle()=="Start cycle") box->button(QMessageBox::Yes)->click();
      });cycle->click();wait([&]{const auto p=status.value("pin_holes",Json::object());return p.value("id",std::string{})==captured&&p.value("status",std::string{})=="Complete";});
      require(pins::load(root,captured).contains("last_run"),"Capture current toolpath failed to bind its run");
      send({{"action","disconnect"}});window.close();wait([&]{return !window.isVisible();});
    }
    stage="reopen saved pattern";
    {
      ui::Console restored(options,QString::fromLocal8Bit(argv[1]),QString::fromLocal8Bit(argv[4]));restored.show();
      auto *path=restored.findChild<ui::Toolpath *>("mainToolpath");wait([&]{return bool(path->pin_layer().geometry);});
      require(path->pin_layer().visible,"Pin layer not remembered across app close");
      require(app.property("contourLightTheme").toBool()&&restored.findChild<QAction *>("lightTheme")->isChecked(),"Light preference did not survive restart");
      restored.close();wait([&]{return !restored.isVisible();});
    }
    std::cout<<Json{{"passed",checks},{"hardware_accessed",false},{"data",path_to_utf8(root)}}.dump(2)<<'\n';return 0;
  }catch(const std::exception &e){std::cerr<<Json{{"passed",checks},{"stage",stage},{"error",e.what()}}.dump(2)<<'\n';return 1;}
}
