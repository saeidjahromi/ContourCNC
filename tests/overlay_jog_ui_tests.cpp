#include <contour/ui.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QTest>
#include <QThread>
#include <iostream>
using namespace contour;
using namespace contour::domain;
int main(int argc,char **argv) {
  QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  QApplication app(argc,argv); unsigned checks{};std::string stage="startup";
  auto require=[&](bool ok,const char *why){if(!ok)throw std::runtime_error(why);++checks;};
  auto wait=[&](auto condition,int limit=6000){QElapsedTimer t;t.start();while(!condition()){
    app.processEvents(QEventLoop::AllEvents,5);QThread::msleep(2);
    if(t.elapsed()>limit)throw std::runtime_error("Timeout: "+stage);}};
  auto settle=[&](int ms){QElapsedTimer t;t.start();wait([&]{return t.elapsed()>=ms;});};
  auto named=[&](QObject *p,const char *name){auto *b=p->findChild<QPushButton *>(name);require(b,"Missing named control");return b;};
  auto button=[&](QObject *p,const QString &text){for(auto *b:p->findChildren<QPushButton *>())if(b->text()==text||b->property("launchText").toString()==text)return b;throw std::runtime_error("Missing button: "+text.toStdString());};
  try {
    if(argc<5)throw std::runtime_error("Expected service, engine, scratch, resources");
    const auto root=std::filesystem::absolute(path_from_utf8(argv[3]))/unique_id();
    MachineConfig config;config.steps_per_mm.fill(160);config.max_feed.fill(4000);config.acceleration.fill(150);
    config.tool_length_mode="touch_off";config.set_work_offset({30.,40.,-10.},"G54");
    persistence::Store(root).save_config(config);
    const auto reference=root/"reference.nc",main=root/"main.nc";
    const std::string code="G21G90G94\nG1X1Y2Z-1F600\nG1X4Y5Z-2\nM2\n";
    persistence::durable_bytes(reference,code);persistence::durable_bytes(main,"G21G90G94\nG1X2Y3Z-2F600\nM2\n");
    service::Options options;options.data=root;options.engine=std::filesystem::absolute(path_from_utf8(argv[2]));options.simulation_only=true;
    ui::apply_theme(app,argv[4]);ui::Console window(options,QString::fromLocal8Bit(argv[1]),QString::fromLocal8Bit(argv[4]));
    Json status;std::map<std::uint64_t,Json> replies;auto *client=window.findChild<ipc::Client *>();require(client,"Missing client");
    QObject::connect(client,&ipc::Client::received,&window,[&](const QByteArray &bytes){auto j=Json::parse(bytes.toStdString());
      if(j.at("kind")=="telemetry")status=j.at("body");
      if(j.at("kind")=="result"&&j.at("body").value("status","")!="Accepted")replies[j.at("command").get<std::uint64_t>()]=j.at("body");});
    auto send=[&](Json command){auto n=client->command(command);wait([&]{return replies.contains(n);});
      if(replies[n].value("status","")!="Applied")throw std::runtime_error(replies[n].dump());};
    window.resize(1280,720);window.show();wait([&]{return !status.empty();});
    send({{"action","connect"},{"provider","simulation"}});send({{"action","home"},{"position",{40.,50.,-20.}}});send({{"action","reset"}});
    wait([&]{return status.value("armed",false);});
    auto *feed=window.findChild<QDoubleSpinBox *>("jogFeed");
    if(!feed)for(auto *n:window.findChildren<QDoubleSpinBox *>())if(n->accessibleName().startsWith("Jog feed"))feed=n;
    require(feed,"Missing jog feed");feed->setValue(4000.);
    auto *keyboard=button(&window,"Keyboard jog");if(!keyboard->isChecked())keyboard->click();
    auto *mouseStep=button(&window,"Mouse step");if(mouseStep->isChecked())mouseStep->click();
    window.activateWindow();window.setFocus();settle(30);
    stage="nearly simultaneous keyboard XY";
    const auto before=status.at("machine").get<Vec3>();
    QTest::keyPress(&window,Qt::Key_Right);QTest::keyPress(&window,Qt::Key_Up);
    wait([&]{return status.at("machine")[0].get<double>()>before[0]+.3&&status.at("machine")[1].get<double>()>before[1]+.3;});
    QTest::keyRelease(&window,Qt::Key_Right);
    settle(900);const auto oneAxis=status.at("machine").get<Vec3>();
    wait([&]{return status.at("machine")[1].get<double>()>oneAxis[1]+1.;});
    require(std::abs(status.at("machine")[0].get<double>()-oneAxis[0])<.013,"Releasing X failed to keep only Y moving");
    QTest::keyRelease(&window,Qt::Key_Up);wait([&]{return status.value("phase","")=="Ready";});
    require(status.value("armed",false),"Keyboard diagonal required Reset");
    stage="mouse release preserves held keyboard axis";
    QTest::keyPress(&window,Qt::Key_Up);auto *xplus=button(&window,"X+");QTest::mousePress(xplus,Qt::LeftButton);
    settle(900);QTest::mouseRelease(xplus,Qt::LeftButton);settle(900);
    const auto mouseEnd=status.at("machine").get<Vec3>();
    wait([&]{return status.at("machine")[1].get<double>()>mouseEnd[1]+1.;});
    require(std::abs(status.at("machine")[0].get<double>()-mouseEnd[0])<.013,"Mouse release kept X moving");
    QTest::keyRelease(&window,Qt::Key_Up);wait([&]{return status.value("phase","")=="Ready";});
    auto stopped=status.at("machine");settle(200);require(stopped==status.at("machine"),"Release left motion running");
    stage="main preview";window.load_file(QString::fromStdWString(main.wstring()));
    auto *plot=window.findChild<ui::Toolpath *>("mainToolpath");require(plot,"Missing drawing");
    wait([&]{return bool(plot->program_geometry())&&named(&window,"generateToolpath")->isEnabled();});
    named(&window,"compareOverlay")->click();auto *d=window.findChild<QDialog *>("comparisonOverlayDialog");require(d,"Missing comparison window");
    auto load=[&](bool previous,bool expected_previous,const char *shot){
      QCoreApplication::sendPostedEvents(nullptr,QEvent::DeferredDelete);
      settle(30);
      std::cout<<stage<<std::endl;
      auto *loadButton=named(d,"loadReferenceGcode");wait([&]{return loadButton->isEnabled();});
      QTimer watchdog;watchdog.setSingleShot(true);watchdog.setInterval(5000);
      QObject::connect(&watchdog,&QTimer::timeout,d,[&]{
        if(auto *modal=QApplication::activeModalWidget()){
          std::cerr<<"Modal timeout: "<<modal->metaObject()->className()<<" "<<modal->objectName().toStdString()<<" "<<modal->windowTitle().toStdString()<<std::endl;
          for(auto *child:modal->findChildren<QLabel *>())std::cerr<<child->text().toStdString()<<std::endl;
          modal->grab().save(QString::fromStdWString((root/"timeout.png").wstring()));
          if(auto *dialog=qobject_cast<QDialog *>(modal))dialog->reject();
        }
      });watchdog.start();
      QTimer fileChooser;fileChooser.setInterval(30);
      QObject::connect(&fileChooser,&QTimer::timeout,d,[&]{if(auto *picker=qobject_cast<QFileDialog *>(QApplication::activeModalWidget())){
        if(!picker->isVisible())return;
        picker->selectFile(QString::fromStdWString(reference.wstring()));
        if(auto *entry=picker->findChild<QLineEdit *>("fileNameEdit"))
          entry->setText(QString::fromStdWString(reference.wstring()));
        QMetaObject::invokeMethod(picker,"accept",Qt::DirectConnection);
        if(!picker->isVisible())fileChooser.stop();
      }});
      fileChooser.start();
      bool chosen=false;std::exception_ptr failure;QTimer chooser;chooser.setInterval(15);
      QObject::connect(&chooser,&QTimer::timeout,d,[&]{if(auto *choice=d->findChild<QDialog *>("referencePlacementChoice")){
        chooser.stop();try{
          auto *current=choice->findChild<QRadioButton *>("referenceUseCurrentZero"),*saved=choice->findChild<QRadioButton *>("referenceUsePreviousZero");
          require(current&&saved,"Missing zero choices");require(current->isChecked(),"Current zero is not default");
          require(saved->isEnabled()==expected_previous,"Incorrect previous-placement availability");
          if(previous)saved->setChecked(true);
          choice->grab().save(QString::fromStdWString((root/shot).wstring()));
          chosen=true;choice->accept();
        }catch(...){failure=std::current_exception();choice->reject();}}});
      chooser.start();loadButton->click();wait([&]{return failure||(chosen&&loadButton->isEnabled());});
      if(failure)std::rethrow_exception(failure);
      watchdog.stop();
      fileChooser.stop();chooser.stop();
      require(!plot->reference_record().empty(),"Overlay not generated");
    };
    stage="current work zero import";const auto program=plot->program_geometry();const auto machine=status.at("machine"),revision=status.at("revision");
    load(false,false,"choose-current.png");
    auto saved=plot->reference_record();require(saved.at("placement").at("work_offsets").at("G54")==Json({30.,40.,-10.}),"Current-zero placement incorrect");
    require(plot->program_geometry()==program&&status.at("machine")==machine&&status.at("revision")==revision,"Comparison changed machine or loaded program");
    stage="previous placement remains fixed";
    send({{"action","work_set"},{"axis",0},{"value",0.}});wait([&]{return status.at("revision")!=revision;});
    window.load_file(QString::fromStdWString(main.wstring()));wait([&]{return named(&window,"generateToolpath")->isEnabled()&&bool(plot->program_geometry());});
    load(true,true,"choose-saved.png");require(plot->reference_record().at("machine_geometry")==saved.at("machine_geometry"),"Saved zero moved with current offset");
    stage="explicit current zero after offset change";load(false,true,"choose-current-changed.png");
    require(plot->reference_record().at("placement").at("work_offsets").at("G54")==status.at("config").at("work_offsets").at("G54"),"Current zero ignored changed offset");
    stage="previous zero still retained";load(true,true,"choose-retained.png");
    require(plot->reference_record().at("machine_geometry")==saved.at("machine_geometry"),"Current import overwrote saved placement");
    stage="same filename different contents";persistence::durable_bytes(reference,code+"(changed)\n");load(false,false,"changed-source.png");
    stage="recorded previous run";
    auto priorConfig=config;priorConfig.set_work_offset({90.,80.,-30.},"G54");
    persistence::durable_json(root/"last-program.json",{{"kind","program"},{"source_hash",sha256(code+"(changed)\n")},
      {"config",priorConfig.to_json()},{"original_start",{90.,80.,-30.}},{"outcome","Stopped"},{"air_run",true},{"recorded","2026-11-01T12:00:00Z"}});
    load(true,true,"previous-air-run.png");
    require(plot->reference_record().at("placement").at("work_offsets").at("G54")==Json({90.,80.,-30.}),"Saved run zero not restored for comparison");
    require(!status.value("physical",true),"Test accessed physical controller");
    d->close();send({{"action","disconnect"}});window.close();
    std::cout<<checks<<" overlay and combined-key checks passed; simulation only; "<<root<<"\n";return 0;
  }catch(const std::exception&e){std::cerr<<stage<<": "<<e.what()<<'\n';return 1;}
}
