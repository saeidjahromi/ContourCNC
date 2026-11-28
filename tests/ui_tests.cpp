#include <QApplication>
#include <contour/ui/console_keys.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QAction>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QDockWidget>
#include <QToolButton>
#include <QComboBox>
#include <QCheckBox>
#include <QKeyEvent>
#include <QKeySequenceEdit>
#include <QElapsedTimer>
#include <QLabel>
#include <QListView>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QMouseEvent>
#include <QProgressBar>
#include <QSpinBox>
#include <QMenuBar>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTableWidget>
#include <QFileDialog>
#include <QInputDialog>
#include <QFutureWatcher>
#include <QTest>
#include <QThread>
#include <algorithm>
#include <cmath>
#include <contour/persistence.hpp>
#include <contour/ui.hpp>
#include <contour/ui/setup_dialog.hpp>
#include <contour/ui/pokeys_settings.hpp>
#include <functional>
#include <iostream>
#include <set>

using namespace contour;
static int checks;
static domain::Json events = domain::Json::array();
static std::string context = "startup";
static domain::Json last_status;
static std::string connection_error;
static void check(bool ok, const char *message) {
  ++checks;
  if (!ok)
    throw std::runtime_error(message);
}
static void wait_until(const std::function<bool()> &condition, int limit = 10000) {
  QElapsedTimer timer;
  timer.start();
  while (!condition()) {
    QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    QThread::msleep(2);
    if (timer.elapsed() > limit)
      throw std::runtime_error("UI wait expired: " + context);
  }
}
static QPushButton *button(QWidget &parent, const QString &text) {
  for (auto *b : parent.findChildren<QPushButton *>())
    if (b->text() == text || b->property("launchText").toString() == text)
      return b;
  // 1.14: the Cycle panel Stop reads "Stop · Esc" like the header Stop; it is found by its
  // accessible name "Cycle Stop".
  for (auto *b : parent.findChildren<QPushButton *>())
    if (b->accessibleName() == text)
      return b;
  throw std::runtime_error(("Missing button: " + text).toStdString());
}
static void start_cycle(QWidget &window) {
  QTimer::singleShot(20, [] {
    auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
    if(box && box->windowTitle()=="Start cycle") box->button(QMessageBox::Yes)->click();
  });
  button(window,"Cycle Start")->click();
}
static void settle(int ms) {
  QElapsedTimer timer;
  timer.start();
  while (timer.elapsed() < ms) {
    QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    QThread::msleep(2);
  }
}
static double percentile(std::vector<double> values, double p) {
  std::sort(values.begin(), values.end());
  return values[std::min(values.size() - 1, std::size_t(p * values.size()))];
}
int main(int argc, char **argv) {
  QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  QApplication app(argc, argv);
  domain::Json report = {{"hardware_accessed", false},
                         {"platform", QGuiApplication::platformName().toStdString()}};
  try {
    if (argc < 5)
      throw std::runtime_error("Expected service, engine, root, resources");
    auto scratch = std::filesystem::absolute(argv[3]) / domain::unique_id();
    std::filesystem::create_directories(scratch);
    ui::apply_theme(app, argv[4]);
    {
      // 1.12.0 plain Home wording: a kept position is a quiet note; review says what to do;
      // nothing says "stationary".
      const auto kept = ui::reference_notice(1, true, true, "Controller restarted; last position kept");
      check(kept.text == "Last position kept" && !kept.warning, "Kept Home is not a quiet note");
      const auto review = ui::reference_notice(2, false, true, "The last session ended without a verified stop");
      check(review.text == "Check the machine position" && review.warning &&
                review.tooltip.contains("The last session ended without a verified stop") &&
                review.tooltip.contains("Nothing is blocked"),
            "Home review notice is not plain or lost its reason");
      check(ui::reference_notice(1, true, false, {}).text == "Machine Home retained" &&
                ui::reference_notice(0, false, false, {}).text == "Set Home once at the physical reference" &&
                ui::reference_notice(-1, false, false, {}).text == "Home mapping loads on connection",
            "Home notice texts changed unexpectedly");
      for (const auto &n : {kept, review})
        check(!n.text.contains("stationary") && !n.tooltip.contains("stationary"),
              "Home notice still says stationary");
    }
    domain::MachineConfig config;
    config.minimum = {-100, -100, -100};
    config.maximum = {100, 100, 100};
    config.steps_per_mm = {160, 160, 160};
    config.max_feed = {4000, 4000, 4000};
    config.acceleration = {150, 150, 150};
    if(argc>5&&(std::string(argv[5])=="probe-only"||std::string(argv[5])=="settings-only")) {
      config.steps_per_mm={160.123456,160.234567,160.345678};
      config.set_work_offset({12.1234567,7.2345678,-3.3456789},"G55");
      config.tool_lengths={{"1",12.3456789},{"32",9.8765432}};
    }
    if(argc>5&&std::string(argv[5])=="features-only") {
      config.set_work_offset({12.,7.,0.},"G55");
      // Explicit saved assignment for the offline controller-role view.
      config.probe_setup={{"pin_number",19},{"active_low",true}};
    }
    if(argc>5&&std::string(argv[5])=="boundary-only") {
      config.soft_limits_enabled=false;config.set_work_offset({40.,20.,-5.},"G54");
    }
    persistence::Store(scratch).save_config(config);
    if((argc>5&&std::string(argv[5])=="light") || qEnvironmentVariableIsSet("CONTOUR_TEST_LIGHT"))
      persistence::durable_json(scratch/"appearance.json",{{"theme","light"}});
    service::Options options;
    options.data = scratch;
    options.engine = std::filesystem::absolute(argv[2]);
    options.simulation_only = true;
    ui::Console window(options, QString::fromLocal8Bit(argv[1]), QString::fromLocal8Bit(argv[4]));
    domain::Json status;
    auto *client = window.findChild<ipc::Client *>();
    check(client, "IPC client is not owned by console");
    QObject::connect(client, &ipc::Client::received, &window, [&](const QByteArray &data) {
      auto j = domain::Json::parse(data.toStdString());
      if (j.at("kind") == "telemetry") {
        status = j.at("body");
        last_status = status;
      } else if (j.at("kind") == "result")
        events.push_back(j);
    });
    QObject::connect(client, &ipc::Client::connectionError, &window,
                     [&](const QString &error) { connection_error = error.toStdString(); });
    window.resize(1280, 720);
    window.show();
    window.activateWindow();
    window.setFocus();
    wait_until([&] { return !status.empty(); });
    settle(100);
    check(window.findChild<QWidget *>("headerBar"),"Keys header missing");
    check(window.findChild<QWidget *>("headerSeparator"),"Keys header separator missing");
    auto *presets=window.findChild<ui::keys::StepPresetBar *>("jogStepPresets");
    auto *stepField=window.findChild<QDoubleSpinBox *>("jogStepSize");
    check(presets&&stepField,"Keys jog step controls missing");
    check(!window.findChild<ui::keys::JogStepReadout *>(),"1.14 removed the step box between the jog arrows");
    stepField->setValue(.37);
    check(presets->current_index()==-1,"Custom step must have no lit preset");
    const double presetValues[]{.01,.1,1.,10.};
    const auto presetButtons=presets->findChildren<QPushButton *>();
    check(presetButtons.size()==4,"Step preset choices changed");
    for(int i=0;i<4;++i) {
      presetButtons[i]->click();
      check(stepField->value()==presetValues[i]&&presets->current_index()==i,"Step preset did not synchronize");
    }
    stepField->setValue(.1);
    auto *feedDial=window.findChild<ui::keys::FeedDial *>("feedDial");
    check(feedDial&&feedDial->focusPolicy()==Qt::NoFocus,"Feed dial must not take jog focus");
    QSpinBox *feedPercent=nullptr;
    for(auto *spin:window.findChildren<QSpinBox *>())if(spin->suffix()==" %")feedPercent=spin;
    check(feedPercent,"Feed percent field missing");
    QTest::mousePress(feedDial,Qt::LeftButton,Qt::NoModifier,QPoint(60,30));
    check(feedDial->isSliderDown(),"Feed dial did not begin drag");
    QTest::mouseRelease(feedDial,Qt::LeftButton,Qt::NoModifier,QPoint(60,30));
    check(!feedDial->isSliderDown(),"Feed dial did not finish drag on release");
    feedDial->setValue(115);check(feedPercent->value()==115,"Dial did not update percent");
    feedPercent->setValue(100);check(feedDial->value()==100,"Percent did not update dial");
    for(auto *dock:window.findChildren<QDockWidget *>())
      check(dock->titleBarWidget()&&dock->titleBarWidget()->objectName()=="panelTitleBar","Dock title bar missing");
    for(auto *b:window.findChildren<QPushButton *>())
      if(b->property("launchText").isValid()) {
        check(!b->text().endsWith(QChar(0x2026)),"Launch button retained ellipsis");
        check(!b->icon().isNull()&&!b->accessibleName().isEmpty(),"Launch button lost icon or accessible name");
      }
    if(argc>5 && std::string(argv[5])=="docks-only") {
      context="panel drag and compact layout";
      auto *workspace=window.findChild<QMainWindow *>("operatorWorkspace");
      // Cockpit: the old Machine panel is gone; Toolpath (top row) is the drag target now.
      auto *machine=window.findChild<QDockWidget *>("toolpathDock");
      auto *jog=window.findChild<QDockWidget *>("jogDock");
      auto *feed=window.findChild<QDockWidget *>("feedDock");
      auto *tabs=window.findChild<QAction *>("allowPanelTabDrops");
      auto *defaults=window.findChild<QAction *>("restorePanelDefaults");
      auto *save=window.findChild<QAction *>("savePanelLayout");
      check(workspace&&jog&&machine&&feed&&tabs&&defaults&&save,"Dock controls missing");
      check(!tabs->isChecked()&&!workspace->dockOptions().testFlag(QMainWindow::AllowTabbedDocks),"Drag should split by default");
      auto drag=[&](QDockWidget *dock,QDockWidget *target,bool below) {
        auto *title=dock->titleBarWidget();
        const QPoint origin=title->mapToGlobal(QPoint(24,title->height()/2));
        auto mouse=[&](QEvent::Type type,const QPoint &global,Qt::MouseButton button,Qt::MouseButtons buttons) {
          QMouseEvent event(type,QPointF(title->mapFromGlobal(global)),QPointF(global),button,buttons,Qt::NoModifier);
          QApplication::sendEvent(title,&event);settle(15);
        };
        mouse(QEvent::MouseButtonPress,origin,Qt::LeftButton,Qt::LeftButton);
        mouse(QEvent::MouseMove,origin+QPoint(30,30),Qt::NoButton,Qt::LeftButton);
        // In a pre-existing tab group the target was hidden until unplugging.
        // Use its now-visible rectangle, not the inactive tab's parked position.
        QPoint destination=target->mapToGlobal(QPoint(target->width()/2,
            below?target->height()-20:20));
        for(int i=1;i<=8;++i)mouse(QEvent::MouseMove,origin+(destination-origin)*i/8,Qt::NoButton,Qt::LeftButton);
        // 1.14: the drop preview moves the target while the panel is dragged; aim at where the
        // target is now, not where it was halfway through the drag.
        for(int i=0;i<2;++i) {
          destination=target->mapToGlobal(QPoint(target->width()/2,below?target->height()-20:20));
          mouse(QEvent::MouseMove,destination,Qt::NoButton,Qt::LeftButton);
        }
        mouse(QEvent::MouseButtonRelease,destination,Qt::LeftButton,Qt::NoButton);
        settle(80);
        window.grab().save(QString::fromStdWString((scratch/"last-drag.png").wstring()));
        report["drag"]={{"target",{target->x(),target->y(),target->width(),target->height()}},
                        {"panel",{dock->x(),dock->y(),dock->width(),dock->height()}},
                        {"drop",{destination.x(),destination.y()}},{"below",below}};
        check(!dock->isFloating(),"Dragged panel remained floating");
      };
      for(bool light:{false,true}) {
        window.findChild<QAction *>(light?"lightTheme":"darkTheme")->trigger();
        defaults->trigger();window.resize(1536,960);settle(80);
        // Start with the unwanted existing tab group, as in a reported case.
        workspace->tabifyDockWidget(machine,feed);machine->raise();settle(40);
        check(workspace->tabifiedDockWidgets(machine).contains(feed),"Existing tab fixture missing");
        feed->raise();settle(40);
        drag(feed,machine,true);
        check(workspace->tabifiedDockWidgets(machine).isEmpty(),"Drag retained unwanted Toolpath/Feed tabs");
        check(feed->geometry().top()>machine->geometry().bottom(),"Feed did not stack below Toolpath");
        check(std::abs(feed->x()-machine->x())<3,"Stacked panels do not share a column");
        window.grab().save(QString::fromStdWString((scratch/(light?"below-light.png":"below-dark.png")).wstring()));
        const auto below=workspace->saveState(1);
        drag(feed,machine,false);
        check(feed->geometry().bottom()<machine->geometry().top(),"Feed did not stack above Toolpath");
        check(workspace->restoreState(below,1),"Stacked state restore failed");settle(40);
        check(feed->geometry().top()>machine->geometry().bottom(),"Saved below placement not restored");
        tabs->setChecked(true);save->trigger();
        check(persistence::read_json(scratch/"panel-layout.json").at("tab_drops")==true,"Tab-drop preference not saved");
        check(workspace->dockOptions().testFlag(QMainWindow::AllowTabbedDocks),"Optional tab grouping did not enable");
        tabs->setChecked(false);
        defaults->trigger();window.resize(1280,720);settle(80);
        check(window.size()==QSize(1280,720),"Default operator layout no longer fits 1280x720");
        check(button(window,"Reset")->isVisible()&&button(window,"Cycle Start")->isVisible(),"Layout hid operating controls");
        window.grab().save(QString::fromStdWString((scratch/(light?"default-light.png":"default-dark.png")).wstring()));
        window.resize(1150,760);settle(80);
        check(window.width()==1150,"Cockpit does not fit a 1150 px wide window");
        check(workspace->tabifiedDockWidgets(jog).contains(feed),"Narrow window did not group Jog, Feed and Spindle");
        window.resize(1080,680);settle(80);
        check(workspace->tabifiedDockWidgets(jog).contains(feed),"Compact mode lost automatic grouping");
        defaults->trigger();settle(50);
        check(workspace->tabifiedDockWidgets(jog).contains(feed),"Compact restore lost grouping");
        window.resize(1280,720);settle(80);
        check(workspace->tabifiedDockWidgets(jog).isEmpty(),"Wide restore retained compact tabs");
        check(!workspace->dockOptions().testFlag(QMainWindow::AllowTabbedDocks),"Compact mode enabled tab drops");
      }
      window.close();wait_until([&]{return !client->isRunning();});
      std::cout<<domain::Json{{"passed",true},{"checks",checks},{"artifacts",scratch.string()},{"hardware_accessed",false}}.dump(2);return 0;
    }
    if(argc>5 && std::string(argv[5])=="keys-visual") {
      QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
      for(bool light:{false,true}) {
        const auto dir=scratch/(light?"light":"dark");std::filesystem::create_directories(dir);
        window.findChild<QAction *>(light?"lightTheme":"darkTheme")->trigger();settle(60);
        check((ui::theme_color(QColor("#05080B")).lightnessF()>.8)==light,"Light-mode input wells must be pale; dark wells stay black");
        check(window.width()==1280&&window.height()==720,"Console exceeds 1280x720");
        window.grab().save(QString::fromStdWString((dir/"console.png").wstring()));
        auto visit=[&](const QString &name,auto open) {
          context="Keys dialog: "+name.toStdString();bool captured=false;std::exception_ptr failure;
          QString slug=name;slug.replace("/","-");slug.remove(QChar(0x2026));
          QTimer timer;timer.setInterval(80);
          QObject::connect(&timer,&QTimer::timeout,&window,[&] {
            for(auto *top:QApplication::topLevelWidgets())if(auto *d=qobject_cast<QDialog *>(top);d&&d->isVisible()) {
              timer.stop();
              try {
                for(auto *b:d->findChildren<QPushButton *>())check(!b->text().endsWith(QChar(0x2026)),"Dialog launch button missed conversion");
                auto *tabs=d->findChild<QTabWidget *>();const int count=tabs?tabs->count():1;
                for(int i=0;i<count;++i) {
                  if(tabs)tabs->setCurrentIndex(i);settle(15);
                  check(d->grab().save(QString::fromStdWString((dir/(slug.toStdString()+"-"+std::to_string(i)+".png")).wstring())),"Dialog screenshot failed");
                }
              }catch(...){failure=std::current_exception();}
              captured=true;d->reject();break;
            }
          });
          timer.start();open();wait_until([&]{return captured;});timer.stop();if(failure)std::rethrow_exception(failure);
        };
        for(auto name:{"controlConfiguration","pokeysConfiguration","probeSettings","keyboardSettings","guitarProject","diagnostics","toolChange","importMach3Tuning"}) {
          auto *action=window.findChild<QAction *>(name);check(action,"Dialog action missing");visit(name,[&]{action->trigger();});
        }
        for(auto name:{"Spindle setup","Fixtures / tools","Work offsets"}) {
          QAction *action=nullptr;for(auto *a:window.findChildren<QAction *>())if(a->text()==name)action=a;
          check(action,"Named settings action missing");visit(name,[&]{action->trigger();});
        }
        for(auto name:{"Connection…","Compare overlay…","Pin holes…","Surface stock…"})visit(name,[&]{button(window,name)->click();});
        button(window,"History")->click();settle(40);window.grab().save(QString::fromStdWString((dir/"history.png").wstring()));
        window.findChild<QDockWidget *>("messagesDock")->hide();
        window.resize(1080,680);settle(80);
        auto *workspace=window.findChild<QMainWindow *>("operatorWorkspace");
        auto *work=window.findChild<QDockWidget *>("jogDock");
        check(!workspace->tabifiedDockWidgets(work).empty(),"Compact mode did not group panels into tabs");
        window.findChild<QAction *>("restorePanelDefaults")->trigger();settle(50);
        check(!workspace->tabifiedDockWidgets(work).empty(),"Restore defaults broke compact mode");
        window.grab().save(QString::fromStdWString((dir/"compact.png").wstring()));
        window.resize(1280,720);settle(80);
        check(workspace->tabifiedDockWidgets(work).empty(),"Wide layout did not restore");
      }
      window.close();wait_until([&]{return !client->isRunning();});
      std::cout<<domain::Json{{"passed",true},{"checks",checks},{"artifacts",scratch.string()},{"hardware_accessed",false}}.dump(2);return 0;
    }
    if(argc>5 && std::string(argv[5])=="completion-only") {
      context="verified program-end display";
      auto command=[&](const domain::Json &body) {
        const auto id=client->command(body);domain::Json result;
        wait_until([&] {
          for(const auto &event:events)
            if(event.value("command",0ull)==id && event.at("body").value("status",std::string{})!="Accepted") {
              result=event.at("body");return true;
            }
          return false;
        });
        check(result.value("status",std::string{})=="Applied",result.dump().c_str());
      };
      command({{"action","connect"},{"provider","simulation"}});
      wait_until([&]{return status.value("connected",false);});
      command({{"action","home"},{"position",{0.,0.,0.}}});
      command({{"action","reset"}});
      wait_until([&]{return status.value("armed",false);});
      auto *editor=window.findChild<QListView *>("gcodeView");
      auto *notice=window.findChild<QLabel *>("cycleNotice");
      auto *phase=window.findChild<QLabel *>("runState");
      auto *progress=window.findChild<QProgressBar *>("cycleProgress");
      check(editor&&notice&&phase&&progress,"Program display controls missing");
      for(const std::string end:{"M2","M30"}) {
        const auto file=scratch/("complete-"+end+".nc");
        persistence::durable_bytes(file,"G21G90G94\nG1X5F600\nG1X0\nM5\n"+end+"\nG1X2\n");
        const auto previous=status.value("operation",0ull);
        window.load_file(QString::fromStdWString(file.wstring()));
        wait_until([&]{return button(window,"Cycle Start")->isEnabled();});
        check(!notice->text().startsWith("Complete"),"Previous completion leaked into a newly loaded file");
        start_cycle(window);
        wait_until([&]{return status.value("operation",0ull)>previous &&
          status.value("phase",std::string{})=="Ready" &&
          status.value("run_timing",domain::Json::object()).value("complete",false);},10000);
        check(status.at("progress").at("confirmed_complete_line")==5,"Service did not confirm terminal source line");
        check(status.at("line").get<unsigned>()<5,"Fixture did not distinguish motion submission from program end");
        // Final telemetry and its terminal command receipt are independent IPC
        // messages. Allow the receipt-driven UI to process both before asserting.
        wait_until([&]{return phase->text().startsWith("Complete");},2000);
        check(editor->currentIndex().row()==4,"Completed highlight did not reach M2/M30");
        check(phase->text()=="Complete · L5","Completed phase label still displays Ready/last movement");
        check(notice->text().startsWith("Complete"),"Completion banner was replaced by Ready");
        check(progress->value()==1000,"Verified completion is not 100 percent");
        check(window.findChild<QSpinBox *>("fromLine")->value()==1,"Following program end changed restart selection");
        check(std::abs(status.at("machine")[0].get<double>())<1e-9,"Post-end sentinel motion executed");
        // The durable completion flag remains authoritative even if a later
        // telemetry update replaces the transient status message.
        auto update=status;update["message"]="Feed override updated";
        const QByteArray packet=QByteArray::fromStdString(domain::Json{{"kind","telemetry"},{"body",update}}.dump());
        QMetaObject::invokeMethod(client,"received",Qt::DirectConnection,Q_ARG(QByteArray,packet));
        check(phase->text()=="Complete · L5"&&notice->text().startsWith("Complete"),
              "A later status message hid confirmed completion");
        window.smoke_screenshot(QString::fromStdWString((scratch/("completed-"+end+".png")).wstring()));
      }
      const auto interrupted=scratch/"interrupted.nc";
      persistence::durable_bytes(interrupted,"G21G90G94\nG1X50F60\nM30\n");
      window.load_file(QString::fromStdWString(interrupted.wstring()));
      wait_until([&]{return button(window,"Cycle Start")->isEnabled();});
      start_cycle(window);
      wait_until([&]{return status.value("phase",std::string{})=="Running";});
      button(window,"Cycle Stop")->click();
      wait_until([&]{return !status.value("armed",true);});
      check(!phase->text().startsWith("Complete")&&!notice->text().startsWith("Complete"),
            "Stopped program was reported as complete");
      check(progress->value()<1000,"Stopped program received 100 percent completion");
      window.close();wait_until([&]{return !client->isRunning();});
      report["passed"]=true;report["checks"]=checks;report["artifacts"]=scratch.string();
      std::cout<<report.dump(2)<<'\n';return 0;
    }
    if(argc>6 && std::string(argv[5])=="settings-only") {
      context="direct configuration windows";
      std::exception_ptr failure;
      auto visit=[&](const char *name,const std::function<void(ui::MachineSetupDialog *)> &fn){
        auto *action=window.findChild<QAction *>(name);check(action&&action->isEnabled(),"Configuration menu entry missing");
        QTimer::singleShot(70,&window,[&]{
          auto *dialog=dynamic_cast<ui::MachineSetupDialog *>(QApplication::activeModalWidget());
          try{check(dialog,"Configuration did not open directly");fn(dialog);}catch(...){failure=std::current_exception();}
          if(dialog&&dialog->isVisible())dialog->reject();
        });action->trigger();if(failure)std::rethrow_exception(failure);
      };
      const auto before=persistence::Store(scratch).load_config().to_json();
      visit("controlConfiguration",[&](ui::MachineSetupDialog *d){
        check(d->pages->count()==6,"Control configuration tab count changed");
        for(auto *checkBox:d->findChildren<QCheckBox *>())check(dynamic_cast<ui::SetupToggle *>(checkBox),"A settings checkbox was not converted to a toggle");
        auto *enable=d->findChild<QCheckBox *>("motorEnabled0");const bool wasEnabled=enable->isChecked();QTest::keyClick(enable,Qt::Key_Space);
        check(enable->isChecked()!=wasEnabled,"Toggle switch lost keyboard access");QTest::keyClick(enable,Qt::Key_Space);
        auto *speed=d->findChild<QDoubleSpinBox *>("motorSetting0_1");check(speed,"Motor speed control missing");
        const auto original=speed->value();speed->setValue(3500.);
        d->findChild<QPushButton *>("applySettings")->click();
        wait_until([&]{return !d->property("savingSettings").toBool();});
        check(d->isVisible()&&persistence::Store(scratch).load_config().max_feed[0]==3500.,"Apply did not save while keeping the window open");
        wait_until([&]{return status.at("config").at("max_feed")[0]==3500.;});
        speed->setValue(original);d->findChild<QPushButton *>("applySettings")->click();
        wait_until([&]{return !d->property("savingSettings").toBool();});
        check(persistence::Store(scratch).load_config().to_json()==before,"Apply then restore failed, or rounded an untouched setting");
        wait_until([&]{return status.at("config").at("max_feed")[0]==original;});
        auto *shortcut=d->findChild<QKeySequenceEdit *>("keyBinding7");check(shortcut,"Reset shortcut missing");
        shortcut->setKeySequence(QKeySequence(Qt::Key_Right));d->findChild<QPushButton *>("applySettings")->click();
        check(d->findChild<QLabel *>("setupSaveError")->text().contains("same key"),"Duplicate key binding did not block Apply");
        check(!std::filesystem::exists(scratch/"keyboard-bindings.json"),"Invalid shortcut wrote its file");
        shortcut->setKeySequence(QKeySequence(Qt::Key_F2));d->findChild<QPushButton *>("applySettings")->click();
        wait_until([&]{return !d->property("savingSettings").toBool();});
        check(ui::KeyboardBindings::from_json(persistence::read_json(scratch/"keyboard-bindings.json")).keys[7]==Qt::Key_F2,"Apply did not save keyboard shortcuts");
        shortcut->setKeySequence(QKeySequence(Qt::Key_F3));
        for(int i=0;i<d->pages->count();++i){d->pages->setCurrentIndex(i);settle(20);d->grab().save(QString::fromStdWString((scratch/("control-"+std::to_string(i)+".png")).wstring()));}
        speed->setValue(3100.);d->reject();
      });
      check(persistence::Store(scratch).load_config().to_json()==before,"Cancel wrote the configuration draft");
      check(ui::KeyboardBindings::from_json(persistence::read_json(scratch/"keyboard-bindings.json")).keys[7]==Qt::Key_F2,"Cancel saved an unapplied keyboard edit");
      const auto snapshot=persistence::read_json(domain::path_from_utf8(argv[6]));
      visit("pokeysConfiguration",[&](ui::MachineSetupDialog *d){
        const QStringList names{"PoKeys mapping","Pulse engine","PoStep configuration","Spindle","Encoders","Matrix keyboard","Pendant","Miscellaneous","Import / export"};
        check(d->pages->count()==names.size(),"PoKeys top-level tabs missing");
        for(int i=0;i<names.size();++i)check(d->pages->tabText(i)==names[i],"PoKeys tabs do not match the documented plugin grouping");
        check(!d->collect_firmware,"Disconnected settings pretended to be a live controller read");
        // Build the actual views from an exported mock snapshot; the service
        // stays simulation-only and no controller I/O is possible.
        if(argc>7) {
          const auto reconnectSnapshot=persistence::read_json(domain::path_from_utf8(argv[7]));
          check(reconnectSnapshot.is_object(),"Missing captured reconnect settings fixture");
          auto invalidMatrix=reconnectSnapshot;
          invalidMatrix["configuration"]["extended"]["matrix_configuration"]=1;
          bool matrixRejected=false;
          try { controllers::validate_pokeys_settings_edit(reconnectSnapshot,invalidMatrix); }
          catch(const std::exception &e) { matrixRejected=std::string(e.what()).find("matrix dimensions")!=std::string::npos; }
          check(matrixRejected,"Retained dormant dimensions became an active unsupported keyboard");
          ui::populate_pokeys_settings(d,reconnectSnapshot,config);
          const auto unexpected=d->collect_firmware(config);
          if(unexpected)
            throw std::runtime_error("Opening and applying unchanged controller settings proposed writes: "+
                controllers::pokeys_settings_diff(unexpected->at("before"),unexpected->at("after")).dump());
          check(true,"Unchanged device review wrote firmware");
        }
        ui::populate_pokeys_settings(d,snapshot,persistence::Store(scratch).load_config());
        check(!d->collect_firmware(config),"Opening controller pages changed the firmware draft");
        auto *inversion=d->findChild<QCheckBox *>("emergencyPolarity");check(inversion,"E-stop polarity is not directly editable");
        const bool initial=inversion->isChecked();inversion->setChecked(!initial);
        auto changed=d->collect_firmware(config);check(changed&&changed->at("after").at("configuration").at("core").at("emergency_polarity")==unsigned(!initial),"E-stop polarity edit was not collected");
        inversion->setChecked(initial);check(!d->collect_firmware(config),"Undoing a firmware edit left unintended changes");
        auto *aux=dynamic_cast<ui::SetupRecords *>(d->findChild<QWidget *>("pulseAuxiliaryFaults"));check(aux,"Auxiliary feedback controls were dropped");
        auto *auxFlag=qobject_cast<QCheckBox *>(aux->cellWidget(0,1));check(auxFlag,"Auxiliary checkbox missing");
        auxFlag->setChecked(!auxFlag->isChecked());
        check(d->findChild<QCheckBox *>("fault_misc_error_mask_0")->isChecked()==auxFlag->isChecked(),"Fault proxy did not update the profile draft");
        auxFlag->setChecked(!auxFlag->isChecked());
        auto *probe=d->findChild<QComboBox *>("pulseProbeInput");check(probe,"Probe input selector missing on Pulse engine");
        probe->setCurrentIndex(probe->findData(20));check(d->findChild<QSpinBox *>("probePin")->value()==20,"Probe selection has a different owner from touch-off");probe->setCurrentIndex(probe->findData(19));
        check(d->findChild<QWidget *>("controllerFallbackBytes"),"Fallback byte editor was dropped");
        for(auto *checkBox:d->findChildren<QCheckBox *>())check(dynamic_cast<ui::SetupToggle *>(checkBox),"A PoKeys checkbox was not converted to a toggle");
        for(int i=0;i<d->pages->count();++i){d->pages->setCurrentIndex(i);settle(35);
          check(d->width()<=1280&&d->height()<=720,"PoKeys settings grew beyond the supported desktop");
          for(auto *b:d->findChildren<QPushButton *>())if(b->isVisible())check(d->rect().contains(QRect(b->mapTo(d,QPoint()),b->size())),"Configuration action was clipped");
          d->grab().save(QString::fromStdWString((scratch/("pokeys-"+std::to_string(i)+".png")).wstring()));
        }
        auto *polarity=d->findChild<QCheckBox *>("probeActiveLow");polarity->setChecked(false);
        d->findChild<QPushButton *>("applySettings")->click();wait_until([&]{return !d->property("savingSettings").toBool();});
        check(!persistence::Store(scratch).load_config().probe_setup.at("active_low").get<bool>(),"Probe polarity did not save from Pulse engine");
      });
      check(!status.value("connected",true),"Settings inspection connected a controller");
      window.findChild<QAction *>("lightTheme")->trigger();
      visit("pokeysConfiguration",[&](ui::MachineSetupDialog *d){
        ui::populate_pokeys_settings(d,snapshot,persistence::Store(scratch).load_config());d->pages->setCurrentIndex(1);settle(30);
        d->grab().save(QString::fromStdWString((scratch/"pokeys-pulse-light.png").wstring()));
      });
      // Late/cached reads cannot reopen settings or overwrite a new draft.
      client->received(QByteArray::fromStdString(domain::Json{{"kind","result"},{"command",999999},{"body",{{"action","controller_settings_read"},{"status","Applied"},{"details",{{"snapshot",snapshot}}}}}}.dump()));
      settle(20);check(!QApplication::activeModalWidget(),"Unowned controller result opened a settings window");
      {
        // Mach3's PoKeys plugin rewrote the controller: the refused Reset offers Restore.
        // Presentation only: telemetry and results are injected; the service never connects.
        context="restore approved controller settings";
        QSignalBlocker quiet(client);
        // A window opened by an injected result runs its own event loop inside that emit, so
        // each window callback blocks the real service's replies again before it does anything.
        auto inject=[&](const domain::Json &envelope){
          client->blockSignals(false);client->received(QByteArray::fromStdString(envelope.dump()));client->blockSignals(true);};
        auto result=[&](qulonglong command,const char *action,const char *state,domain::Json details,const char *message=""){
          inject({{"kind","result"},{"command",command},{"body",{{"action",action},{"status",state},{"message",message},{"details",details}}}});};
        const auto core=snapshot.at("configuration").at("core");
        domain::Json mapping{{"serial",snapshot.at("identity").at("serial")},{"axes",core.at("axes")},
            {"controlled_axes_mask",7},{"pwm_channel",-1},{"enable_pe_output",-1},{"pwm_pin_number",0},
            {"enable_pin",0},{"direction_pin",0},{"enable_active_high",true},{"cw_level",1},
            {"pwm_frequency_hz",20000}};
        const auto approved=controllers::prepared_pokeys_configuration(core,mapping);
        mapping["fingerprint"]=approved.at("fingerprint");mapping["approval_snapshot"]=approved;
        auto foreign=snapshot;
        foreign["configuration"]["core"]["switch_config"][1]=68;
        foreign["configuration"]["core"]["enable_inverted"][2]=core.at("enable_inverted")[2].get<unsigned>()?0:1;
        foreign=controllers::validate_pokeys_settings_edit(snapshot,foreign,mapping);
        auto connected=status;connected["connected"]=true;connected["armed"]=false;
        for(auto it=mapping.begin();it!=mapping.end();++it)connected["config"]["hardware"][it.key()]=it.value();
        inject({{"kind","telemetry"},{"body",connected}});settle(20);
        std::exception_ptr restoreFailure;bool promptSeen=false,restored=false;
        QTimer::singleShot(80,&window,[&]{
          client->blockSignals(true);
          auto *prompt=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
          try{
            // Real telemetry may have arrived while this prompt's event loop ran unblocked.
            inject({{"kind","telemetry"},{"body",connected}});
            check(prompt&&prompt->objectName()=="controllerReviewPrompt","Refused Reset did not open the review prompt");
            auto *restore=prompt->findChild<QPushButton *>("restoreApprovedSettings");
            check(restore&&prompt->findChild<QPushButton *>("reviewCurrentSettings")&&prompt->defaultButton()==restore,
                  "Review prompt does not offer Restore approved settings first, with review kept");
            promptSeen=true;
            QTimer::singleShot(80,&window,[&]{
              auto *dialog=qobject_cast<QDialog *>(QApplication::activeModalWidget());
              try{
                check(dialog&&dialog->objectName()=="restoreControllerSettings","Restore window did not open");
                auto *apply=dialog->findChild<QPushButton *>("restoreApply");
                auto *note=dialog->findChild<QLabel *>("restoreNote");
                auto *list=dialog->findChild<QPlainTextEdit *>("restoreChanges");
                const auto read=dialog->property("readCommand").toULongLong();
                check(apply&&note&&list&&read&&!apply->isEnabled()&&!list->isVisible(),
                      "Restore could be confirmed before the controller was read");
                result(read,"controller_settings_read","Applied",{{"snapshot",foreign}});settle(20);
                check(apply->isEnabled()&&list->isVisible()&&
                      list->toPlainText().contains("Y  limit and home switch setup: 68")&&
                      list->toPlainText().contains("Z  motor enable polarity")&&
                      list->toPlainText().split('\n').size()==2&&note->text().contains("2 values"),
                      ("Restore window does not list exactly the changed values in plain words: "+
                       note->text().toStdString()+" | "+list->toPlainText().toStdString()).c_str());
                dialog->grab().save(QString::fromStdWString((scratch/"restore-approved-settings.png").wstring()));
                apply->click();settle(20);
                const auto write=dialog->property("applyCommand").toULongLong();
                check(write&&write!=read&&!apply->isEnabled(),"Restore did not send one apply, or can be sent twice");
                result(write,"controller_settings_apply","Applied",{{"snapshot",snapshot}});settle(20);
                check(note->text().contains("restored and verified")&&note->text().contains("Reset")&&
                      !apply->isVisible()&&!dialog->property("applyCommand").toULongLong(),
                      "Verified restore did not tell the operator to press Reset");
                dialog->grab().save(QString::fromStdWString((scratch/"restore-approved-done.png").wstring()));
                restored=true;
              }catch(...){restoreFailure=std::current_exception();}
              if(dialog&&dialog->isVisible())dialog->reject();
            });
            restore->click();
          }catch(...){restoreFailure=std::current_exception();if(prompt&&prompt->isVisible())prompt->reject();}
        });
        result(999998,"reset","Rejected",domain::Json::object(),
               "Controller settings need review: motor or input/output settings differ from the saved configuration. Open Controller mapping to review the change. No outputs were changed.");
        if(restoreFailure)std::rethrow_exception(restoreFailure);
        check(promptSeen&&restored&&!QApplication::activeModalWidget(),"Restore flow did not complete and close");
        // Without a saved approval there is nothing to restore: only review is offered.
        connected["config"]["hardware"].erase("approval_snapshot");
        inject({{"kind","telemetry"},{"body",connected}});settle(20);
        bool reviewOnly=false;
        QTimer::singleShot(80,&window,[&]{
          client->blockSignals(true);
          auto *prompt=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
          reviewOnly=prompt&&!prompt->findChild<QPushButton *>("restoreApprovedSettings")&&
                     prompt->findChild<QPushButton *>("reviewCurrentSettings");
          if(prompt)prompt->reject();
        });
        result(999997,"reset","Rejected",domain::Json::object(),"Controller settings need review: changed");
        check(reviewOnly,"Restore was offered without a saved approval");
        {
          // A retained Home that may be wrong is a standing warning with its reason, never a block.
          auto review=connected;review["reference_trust"]=2;review["reference_review_ack"]=false;
          review["reference_reason"]="Controller position counters changed";
          inject({{"kind","telemetry"},{"body",review}});settle(30);
          auto *notice=window.findChild<QLabel *>("referenceNotice");
          check(notice&&notice->isVisible()&&notice->property("state").toString()=="warning"&&
                notice->text()=="Check the machine position"&&notice->toolTip().contains("Controller position counters changed")&&
                notice->toolTip().contains("Nothing is blocked"),
                "Home under review is not shown as a standing warning with its reason");
          window.grab().save(QString::fromStdWString((scratch/"home-warning.png").wstring()));
          review["reference_trust"]=1;
          inject({{"kind","telemetry"},{"body",review}});settle(30);
          check(notice->property("state").toString()=="normal"&&!notice->text().contains("Warning")&&notice->toolTip().isEmpty(),
                "Home warning stayed after Home was confirmed");
        }
        inject({{"kind","telemetry"},{"body",status}});settle(20);
      }
      window.close();wait_until([&]{return !client->isRunning();});report["passed"]=true;report["checks"]=checks;report["artifacts"]=scratch.string();std::cout<<report.dump(2)<<'\n';return 0;
    }
    if(argc>5 && std::string(argv[5])=="features-only") {
      auto demo=projects::make_project("Offline guitar comparison");
      demo.stock={60,80,20};demo.flip.pivot={30,40};demo.locating_pins={{10,10,0},{50,70,0}};
      demo.centerline={domain::Vec3{30,0,0},domain::Vec3{30,80,0}};
      demo.clamps=domain::Json::array({{{"title","Left clamp"},
          {"minimum",domain::Vec3{-8,10,-20}},{"maximum",domain::Vec3{-2,30,8}}}});
      const auto projectPath=scratch/"comparison.contourproject";
      for(int i=0;i<2;++i) {
        const auto sourcePath=scratch/(i==0?"front.nc":"back.nc");
        persistence::durable_bytes(sourcePath,"G21G90G94\nG0X0Y0Z5\nG1X20Y0Z0F600\nG1X20Y30Z-2\nG1X0Y30Z0\nG1X0Y0Z0\nM2\n");
        if(i==1)persistence::durable_bytes(sourcePath,"G21G90G94\nG55G1X2Y3Z-1F600\nG54G1X4Y5Z-2\nM2\n");
        projects::Operation op;op.id=domain::unique_id();op.title=i==0?"Front carving":"Back carving";
        op.setup_id=demo.setups[i].id;op.tool=1;op.recovery={{"prior_review","offline evidence"}};op.source=projects::identify_source(sourcePath,projectPath);demo.operations.push_back(op);
      }
      demo.operations.front().context={{"offline_fixture",true}};
      projects::begin_operation(demo,0,projectPath,demo.operations.front().context);
      projects::finish_operation(demo,0,true,{{"stop_confirmed",true},{"offline_evidence","completed fixture"}});
      projects::save_project(projectPath,demo);
      std::exception_ptr failure;
      auto visit=[&](QAction *action,const QString &objectName,const QString &stem) {
        check(action&&action->isEnabled(),"Review action unavailable");
        QTimer::singleShot(60,&window,[&] {
          const auto actualName=(objectName=="probeDialog"||objectName=="keyboardDialog")
              ? QString("machineSettingsDialog") : objectName;
          auto *dialog=window.findChild<QDialog *>(actualName);
          try {
            check(dialog&&dialog->isVisible(),"Feature dialog did not open");
            check(dialog->width()<=1280&&dialog->height()<=720,"Feature dialog exceeds supported desktop");
            auto *tabs=dialog->findChild<QTabWidget *>();
            if(objectName=="projectDialog") {
              QTimer::singleShot(40,dialog,[&] {
                if(auto *picker=qobject_cast<QFileDialog *>(QApplication::activeModalWidget())) {
                  picker->selectFile(QString::fromStdWString(projectPath.wstring()));
                  QMetaObject::invokeMethod(picker,"accept",Qt::DirectConnection);
                }
              });
              button(*dialog,"Open")->click();
              auto *operations=dialog->findChild<QTableWidget *>("projectOperations");
              wait_until([&]{return operations->rowCount()==2;});
              tabs->setCurrentIndex(3);button(*dialog,"Generate comparison")->click();
              auto *notice=dialog->findChild<QLabel *>("projectNotice");
              context="project comparison generation";
              wait_until([&]{return !notice->text().startsWith("Planning independent");},30000);
              if(!notice->text().startsWith("Comparison generated"))throw std::runtime_error(notice->text().toStdString());
              check(!status.value("connected",true),"Project comparison connected a controller");
              auto *comparison=dialog->findChild<ui::Toolpath *>("projectOverlay");
              const auto &layers=comparison->overlay_layers();
              auto backLayer=std::find_if(layers.begin(),layers.end(),[](const auto &layer){return layer.title=="Back";});
              check(backLayer!=layers.end()&&!backLayer->geometry->points.empty(),"Back comparison layer missing");
              const auto endpoint=backLayer->geometry->points.back();
              check(std::abs(endpoint[0]-56.)<.01&&std::abs(endpoint[1]-5.)<.01&&std::abs(endpoint[2]+18.)<.01,
                    "G55/G54 fixture coordinates were misinterpreted in the physical back-side overlay");
              auto clamp=std::find_if(layers.begin(),layers.end(),[](const auto &layer){return layer.title=="Clamps / fixtures";});
              check(clamp!=layers.end()&&std::distance(clamp,layers.end())>=4,"Clamp box layers missing");
              std::set<std::pair<domain::Vec3,domain::Vec3>> edges;
              const auto lo=demo.clamps[0].at("minimum").get<domain::Vec3>();
              const auto hi=demo.clamps[0].at("maximum").get<domain::Vec3>();
              for(int part=0;part<4;++part) {
                const auto &points=(clamp+part)->geometry->points;
                for(std::size_t i=1;i<points.size();++i) {
                  auto a=points[i-1],b=points[i];int changing=0;
                  for(int axis=0;axis<3;++axis) {
                    changing+=a[axis]!=b[axis];
                    check((a[axis]==lo[axis]||a[axis]==hi[axis])&&
                          (b[axis]==lo[axis]||b[axis]==hi[axis]),"Clamp edge left its physical bounds");
                  }
                  check(changing==1,"Clamp boundary contains a diagonal or zero-length edge");
                  if(b<a)std::swap(a,b);edges.insert({a,b});
                }
              }
              check(edges.size()==12,"Clamp does not display all twelve unique box edges");
            }
            if(objectName=="diagnosticsDialog") {
              // Only inject cache snapshots; never connect a controller or ask
              // the service to scan hardware from this presentation test.
              const auto original=status;
              QSignalBlocker quiet(client);
              auto snapshot=original;
              snapshot["connected"]=true;snapshot["armed"]=false;snapshot["phase"]="Connected";
              snapshot["config"]["probe_setup"]["pin_number"]=19;
              snapshot["config"]["probe_setup"]["active_low"]=true;
              snapshot["config"]["hardware"]["approval_snapshot"]["switch_config"]={7,7,7};
              auto *contact=dialog->findChild<QLabel *>("diagnosticProbeLamp");
              auto *home=dialog->findChild<QLabel *>("diagnosticInput_0_0");
              auto publish=[&](const domain::Json &sample) {
                quiet.unblock();
                client->received(QByteArray::fromStdString(domain::Json{{"kind","telemetry"},{"body",sample}}.dump()));
                quiet.reblock();settle(550);
              };
              snapshot["diagnostics"]={{"input_sample_age_ms",0},{"inputs",{{"pins",domain::Json::array({{{"pin",19},{"raw",0}}})},{"home",1}}}};
              publish(snapshot);
              check(contact->text()=="CONTACT"&&home->text()=="ACTIVE","Full input scan did not show mapped probe/home state");
              snapshot["diagnostics"]["inputs"]={{"probe",{{"pin",19},{"raw",1},{"active",true}}}};
              publish(snapshot);
              check(contact->text()=="OPEN","Probe-only physical reading ignored current active-low polarity");
              check(home->text()=="Unavailable"&&home->styleSheet().contains("#303A42"),"Probe-only scan reused old home/GPIO evidence");
              snapshot["config"]["probe_setup"]["active_low"]=false;
              publish(snapshot);
              check(contact->text()=="CONTACT","Active-high probe-only reading not interpreted correctly");
              snapshot["diagnostics"]["inputs"]["probe"]["pin"]=20;
              publish(snapshot);
              check(contact->text()=="Unavailable","Different probe pin was treated as configured input");
              snapshot["diagnostics"]["inputs"]["probe"]["pin"]=19;
              snapshot["diagnostics"]["inputs"]["probe"]["raw"]=nullptr;
              publish(snapshot);
              check(contact->text()=="Unavailable","Unknown physical level was treated as a contact");
              snapshot["diagnostics"]["inputs"]["probe"]["raw"]=1;
              snapshot["diagnostics"]["input_sample_age_ms"]=2000;
              publish(snapshot);
              check(contact->text()=="Stale: CONTACT"&&contact->styleSheet().contains("#303A42"),"Old probe sample was shown as fresh");
              snapshot["diagnostics"]["input_sample_age_ms"]=0;snapshot["connected"]=false;
              publish(snapshot);
              check(contact->text()=="Stale: CONTACT"&&!dialog->findChild<QPushButton *>("diagnosticsReadInputs")->isEnabled(),"Disconnected sample was shown as live or scannable");
              publish(original);
            }
            const bool selectedOnly=objectName=="probeDialog"||objectName=="keyboardDialog";
            if(selectedOnly)check(tabs&&tabs->tabText(tabs->currentIndex())==
                (objectName=="probeDialog"?"Probe":"Keyboard"),"Setup action opened the wrong tab");
            const int count=selectedOnly?1:tabs?tabs->count():1;
            for(int index=0;index<count;++index) {
              if(tabs&&!selectedOnly)tabs->setCurrentIndex(index);settle(70);
              if(objectName=="probeDialog") {
                auto *note=dialog->findChild<QLabel *>("probeSequenceLimits");
                check(note&&note->height()>=note->heightForWidth(note->width()),"Probe sequence explanation is clipped");
              }
              for(auto *b:dialog->findChildren<QPushButton *>())if(b->isVisible())
                check(dialog->rect().contains(QRect(b->mapTo(dialog,QPoint()),b->size())),"Dialog button inaccessible");
              dialog->grab().save(QString::fromStdWString((scratch/(stem.toStdString()+"-"+std::to_string(index)+".png")).wstring()));
            }
            if(objectName=="projectDialog") {
              tabs->setCurrentIndex(3);
              dialog->findChild<ui::Toolpath *>("projectOverlay")->view(35,35);
              settle(150);
              dialog->grab().save(QString::fromStdWString((scratch/"project-clamp-3d.png").wstring()));
              tabs->setCurrentIndex(0);
              dialog->findChild<QTableWidget *>("projectOperations")->selectRow(0);
              const auto oldSource=projects::load_project(projectPath).operations.front();
              button(*dialog,"Review and load selected")->click();
              check(dialog->isVisible()&&dialog->findChild<QLabel *>("projectNotice")->text().startsWith("This operation is complete"),"Completed project operation was rebound for execution");
              check(projects::load_project(projectPath).operations.front().context==oldSource.context,"Completed operation historical context changed");
              persistence::durable_bytes(scratch/"front.nc","G21G90G94\nG1X21Y0F600\nG1X0Y0\nM2\n");
              QTimer::singleShot(40,dialog,[&] {
                if(auto *picker=qobject_cast<QFileDialog *>(QApplication::activeModalWidget())) {
                  picker->selectFile(QString::fromStdWString((scratch/"front.nc").wstring()));
                  QMetaObject::invokeMethod(picker,"accept",Qt::DirectConnection);
                }
              });
              QTimer acceptReplacement;
              acceptReplacement.setInterval(20);
              QObject::connect(&acceptReplacement,&QTimer::timeout,dialog,[&] {
                if(auto *question=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
                  question&&question->windowTitle()=="Review updated source")question->button(QMessageBox::Yes)->click();
              });
              acceptReplacement.start();
              button(*dialog,"Update source")->click();
              wait_until([&]{return dialog->findChild<QLabel *>("projectNotice")->text().startsWith("Source updated.");});
              acceptReplacement.stop();
              const auto updated=projects::load_project(projectPath).operations.front();
              check(updated.id==oldSource.id&&updated.source.sha256!=oldSource.source.sha256,"Source repair lost operation ID or accepted old hash");
              check(updated.recovery==oldSource.recovery,"Source repair discarded prior evidence");
              QTimer::singleShot(40,dialog,[&] {
                if(auto *question=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))question->button(QMessageBox::Yes)->click();
              });
              button(*dialog,"Review and load selected")->click();
              wait_until([&]{return !dialog->isVisible();});
              const auto saved=projects::load_project(projectPath);
              check(saved.operations[0].context.contains("config_signature"),"Project load did not bind reviewed config");
              check(saved.operations[0].context.at("reference")==status.at("reference"),"Project load bound a different reference");
              check(saved.operations[0].context.at("fixture")==status.at("fixture"),"Project fixture binding missing");
              check(saved.operations[0].context.at("tool")==1&&saved.operations[0].context.at("air_run")==true,"Project tool/Air run review missing");
              check(saved.operations[0].context.at("physical")==false,"Simulation project review did not bind its controller mode");
            }
          }catch(...){failure=std::current_exception();}
          if(dialog&&dialog->isVisible())dialog->reject();
        });
        action->trigger();if(failure)std::rethrow_exception(failure);
      };
      visit(window.findChild<QAction *>("keyboardSettings"),"keyboardDialog","keyboard");
      visit(window.findChild<QAction *>("guitarProject"),"projectDialog","project");
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();});
      button(window,"Generate toolpath")->click();
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();},30000);
      visit(window.findChild<QAction *>("diagnostics"),"diagnosticsDialog","diagnostics");
      visit(window.findChild<QAction *>("probeSettings"),"probeDialog","probe");
      visit(window.findChild<QAction *>("toolChange"),"toolChangeDialog","toolchange");
      auto *motors=window.findChild<QAction *>("controlConfiguration");
      visit(motors,"machineSettingsDialog","motors");
      if(argc>6) {
        const auto snapshot=persistence::read_json(domain::path_from_utf8(argv[6]));
        check(snapshot.is_object(),"Missing offline PoKeys settings fixture");
        QTimer::singleShot(60,&window,[&] {
          auto *dialog=qobject_cast<QDialog *>(QApplication::activeModalWidget());
          try {
            check(dialog&&dialog->windowTitle()=="PoKeys57CNC configuration","PoKeys menu did not open the configuration window");
            auto *setup=dynamic_cast<ui::MachineSetupDialog *>(dialog);check(setup,"Unexpected settings shell");
            ui::populate_pokeys_settings(setup,snapshot,config);
            check(dialog->width()<=1280&&dialog->height()<=720,"PoKeys editor exceeds supported desktop");
            auto *tabs=dialog->findChild<QTabWidget *>();check(tabs&&tabs->count()>1,"PoKeys configuration pages missing");
            auto *polarity=dialog->findChild<QCheckBox *>("emergencyPolarity");
            check(polarity && polarity->isEnabled(),"E-stop inversion control is missing or read-only");
            auto *roles=dynamic_cast<ui::SetupRecords *>(dialog->findChild<QWidget *>("controllerPinRoles"));
            auto *role=roles?qobject_cast<QLabel *>(roles->cellWidget(18,4)):nullptr;
            check(role&&role->text().contains("Probe"),"Pin 19 has no visible CNC probe role");
            for(int i=0;i<tabs->count();++i) {tabs->setCurrentIndex(i);settle(70);
              dialog->grab().save(QString::fromStdWString((scratch/("pokeys-settings-"+std::to_string(i)+".png")).wstring()));}
          }catch(...){failure=std::current_exception();}
          if(dialog)dialog->reject();
        });
        window.findChild<QAction *>("pokeysConfiguration")->trigger();
        if(failure)std::rethrow_exception(failure);
        check(!status.value("connected",true),"Cached settings receipt connected hardware");
      }
      for(QSize size:{QSize(1280,720),QSize(1536,864)}) {
        window.resize(size);settle(80);
        check(window.size()==size,"Console minimum layout exceeded the requested supported size");
        for(auto *b:window.findChildren<QPushButton *>())if(b->isVisible())
          check(window.rect().contains(QRect(b->mapTo(&window,QPoint()),b->size())),"Main control inaccessible after expansion");
        window.smoke_screenshot(QString::fromStdWString((scratch/("main-"+std::to_string(size.width())+".png")).wstring()));
      }
      window.close();wait_until([&]{return !client->isRunning();});
      report["passed"]=true;report["checks"]=checks;report["artifacts"]=scratch.string();
      std::cout<<report.dump(2)<<'\n';return 0;
    }
    if (argc > 5 && std::string(argv[5]) == "probe-only") {
      std::exception_ptr failure;
      const auto beforeProbe=status.at("config");
      auto *action = window.findChild<QAction *>("probeSettings");
      check(action && action->isEnabled(), "Probe settings unavailable before preparation");
      QTimer::singleShot(100, &window, [&] {
        auto *dialog = window.findChild<QDialog *>("machineSettingsDialog");
        try {
          check(dialog && dialog->isVisible(), "Probe dialog did not open");
          check(dialog->findChild<QSpinBox *>("probePin")->value() == 19,
                "Probe input does not default to dedicated pin 19");
          check(!dialog->findChild<QPushButton *>("probeMonitor")->isEnabled(),
                "Physical contact test offered without a physical connection");
          check(dialog->findChild<QLabel *>("probeContact")->text() == "INPUT TEST IDLE",
                "Disconnected probe shows a live contact reading");
          auto *setupTabs=dialog->findChild<QTabWidget *>("machineSetupTabs");
          check(setupTabs&&setupTabs->count()==6&&setupTabs->tabText(setupTabs->currentIndex())=="Probe",
                "Probe action should select the unified Probe page");
          check(dialog->findChild<QDoubleSpinBox *>("probeThickness")->isVisible(),
                "Saved plate thickness is not visible from the contact tab");
          check(!button(*dialog, "Start Z touch-off")->isEnabled(),
                "Touch-off must remain disabled without a connection");
          check(dialog->height() <= 720 && dialog->width() <= 1280,
                "Probe dialog does not fit the supported desktop");
          dialog->grab().save(QString::fromStdWString((scratch / "probe-contact.png").wstring()));
          dialog->findChild<QDoubleSpinBox *>("probeThickness")->setValue(12.345);
          dialog->findChild<QDoubleSpinBox *>("probeStartDelay")->setValue(7.5);
          dialog->findChild<QCheckBox *>("probeRequireContactTest")->setChecked(false);
          dialog->findChild<QComboBox *>("probePasses")->setCurrentIndex(0);
          check(!dialog->findChild<QDoubleSpinBox *>("probeSecondFeed")->isEnabled(),"One-pass probe still exposes active second pass");
          dialog->findChild<QDoubleSpinBox *>("probeFirstFeed")->setValue(80.);
          dialog->findChild<QDoubleSpinBox *>("probeSecondFeed")->setValue(15.);
          dialog->findChild<QDoubleSpinBox *>("probeAgreement")->setValue(.08);
          dialog->findChild<QPushButton *>("saveMachineProfile")->click();
        } catch (...) {
          failure = std::current_exception();
        }
        if (dialog && failure)
          dialog->reject();
      });
      action->trigger();
      if (failure)
        std::rethrow_exception(failure);
      wait_until([&] {
        return status.at("config").at("probe_setup").value("plate_thickness", 0.) == 12.345;
      });
      auto afterProbe=status.at("config"),otherBefore=beforeProbe;
      afterProbe.erase("probe_setup");otherBefore.erase("probe_setup");
      check(afterProbe==otherBefore,"Probe-only Save changed other tabs or rounded their saved values");
      QTimer::singleShot(100, &window, [&] {
        auto *dialog = window.findChild<QDialog *>("machineSettingsDialog");
        try {
          check(dialog->findChild<QDoubleSpinBox *>("probeThickness")->value() == 12.345,
                "Saved plate thickness was lost when reopening Probe");
          check(dialog->findChild<QDoubleSpinBox *>("probeStartDelay")->value()==7.5,"Probe start delay was not saved");
          check(!dialog->findChild<QCheckBox *>("probeRequireContactTest")->isChecked(),"Probe manual precheck preference lost");
          check(dialog->findChild<QComboBox *>("probePasses")->currentData().toInt()==1,"Probe pass count lost");
          check(dialog->findChild<QDoubleSpinBox *>("probeFirstFeed")->value()==80.&&dialog->findChild<QDoubleSpinBox *>("probeSecondFeed")->value()==15.,"Probe feeds lost");
          check(dialog->findChild<QDoubleSpinBox *>("probeAgreement")->value()==.08,"Probe agreement lost");
          check(!button(*dialog, "Start Z touch-off")->isEnabled(),
                "Disconnected UI permits probing");
          dialog->grab().save(QString::fromStdWString((scratch / "probe-touch-off.png").wstring()));
        } catch (...) {
          failure = std::current_exception();
        }
        if (dialog)
          dialog->reject();
      });
      action->trigger();
      window.close();
      wait_until([&] { return !client->isRunning(); });
      if (failure)
        std::rethrow_exception(failure);
      std::cout << "Probe UI: persistent plate thickness, dedicated input, disconnected/disabled "
                   "guard, contact tab and layout "
                   "passed. "
                << "Screenshot: " << (scratch / "probe-contact.png").string() << '\n';
      return 0;
    }
    if (argc > 5 && std::string(argv[5]) == "probe-lamp") {
      // A simulated touch-off: the live probing window's lamp must read "Probe open" first
      // and turn green ("PROBE CONTACT") when the search touches the plate.
      context = "probe contact lamp";
      button(window, "Connect")->click();
      wait_until([&] { return status.value("connected", false); });
      QTimer::singleShot(20, [] {
        if (auto *d = qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
          d->button(QMessageBox::Yes)->click();
      });
      button(window, "Set Home here…")->click();
      wait_until([&] { return status.value("reference_trust", 0) == 1; });
      if (status.at("config").value("soft_limits_enabled", false)) {
        button(window, "Soft limits")->click();
        wait_until([&] { return !status.at("config").value("soft_limits_enabled", true); });
      }
      button(window, "Reset")->click();
      wait_until([&] { return status.value("armed", false); });
      std::exception_ptr failure;
      bool started = false, sawOpen = false, sawContact = false;
      QTimer lamp;
      lamp.setInterval(15);
      QObject::connect(&lamp, &QTimer::timeout, &window, [&] {
        try {
          if (!started) {
            auto *dialog = window.findChild<QDialog *>("machineSettingsDialog");
            if (!dialog || !dialog->isVisible())
              return;
            dialog->findChild<QDoubleSpinBox *>("probeThickness")->setValue(10.);
            dialog->findChild<QCheckBox *>("probeRequireContactTest")->setChecked(false);
            dialog->findChild<QComboBox *>("probePasses")->setCurrentIndex(0);
            dialog->findChild<QDoubleSpinBox *>("probeFirstTravel")->setValue(45.);
            check(dialog->findChild<QDoubleSpinBox *>("probeFirstTravel")->value() == 45.,
                  "Search distance above 20 mm was not accepted");
            settle(60);
            auto *run = dialog->findChild<QPushButton *>("probeStart");
            check(run && run->isEnabled(), "Simulated touch-off is not offered");
            started = true;
            run->click();
            return;
          }
          auto *progress = window.findChild<QDialog *>("probeProgress");
          if (!progress || !progress->isVisible())
            return;
          auto *label = progress->findChild<QLabel *>("probeContactLamp");
          check(label, "Live probing window has no contact lamp");
          if (label->property("contact").toBool()) {
            if (!sawContact) {
              check(sawOpen, "Contact lamp was green before any contact");
              check(label->text() == "PROBE CONTACT" && label->styleSheet().contains("#2A8F4F"),
                    "Contact is not shown in green");
              progress->grab().save(
                  QString::fromStdWString((scratch / "probe-contact-lamp.png").wstring()));
            }
            sawContact = true;
          } else {
            check(label->text() == "Probe open", "Open probe is mislabelled");
            sawOpen = true;
          }
          auto *close = button(*progress, "Close");
          if (close->isEnabled()) {
            lamp.stop();
            close->click();
          }
        } catch (...) {
          failure = std::current_exception();
          lamp.stop();
          for (auto *top : QApplication::topLevelWidgets())
            if (auto *d = qobject_cast<QDialog *>(top); d && d->isVisible())
              d->reject();
        }
      });
      lamp.start();
      window.findChild<QAction *>("probeSettings")->trigger(); // settings, then the live window
      lamp.stop();
      if (failure)
        std::rethrow_exception(failure);
      check(started && sawOpen && sawContact,
            "Contact lamp did not show open and then green contact");
      window.close();
      wait_until([&] { return !client->isRunning(); });
      std::cout << domain::Json{{"passed", true}, {"checks", checks},
                                {"artifacts", scratch.string()}, {"hardware_accessed", false}}
                       .dump(2);
      return 0;
    }
    if(argc>5 && std::string(argv[5])=="boundary-only") {
      context="travel outline with enforcement disabled";
      auto *path=window.findChild<ui::Toolpath *>("mainToolpath");
      check(path&&path->travel_outline(),"Configured travel outline missing before a program is loaded");
      check(path->travel_caption().contains("Home unconfirmed")&&path->travel_caption().contains("Soft limits OFF"),
            "Unconfirmed Home or disabled enforcement was hidden from the preview");
      const auto outline=path->travel_outline();
      check(outline->minimum==config.minimum&&outline->maximum==config.maximum,
            "Work offset incorrectly translated machine travel");
      const auto source=scratch/"crossing-travel.nc";
      persistence::durable_bytes(source,"G21G90G94\nG0X0Y0Z0\nG1X180Y40Z-5F600\nM2\n");
      window.load_file(QString::fromStdWString(source.wstring()));
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();});
      button(window,"Generate toolpath")->click();
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();},30000);
      check(path->program_geometry()&&path->program_geometry()->maximum[0]>219.99,
            "Translated G-code did not extend beyond the configured travel in machine space");
      check(path->travel_outline()==outline,"Generating the job rebuilt or shifted the machine outline");
      check(status.at("config").at("soft_limits_enabled")==false&&!status.value("connected",false),
            "Drawing the travel outline changed enforcement or connected hardware");
      path->view(0.,90.);settle(300);
      window.smoke_screenshot(QString::fromStdWString((scratch/"travel-off-home-unconfirmed.png").wstring()));
      auto *visibility=window.findChild<QAction *>("showMachineTravel");
      check(visibility&&visibility->isChecked(),"Machine travel outline is not visible by default");
      visibility->setChecked(false);settle(80);visibility->setChecked(true);settle(80);
      path->fit_job();settle(80);path->fit();settle(80);
      check(path->travel_outline()==outline&&status.at("config").at("soft_limits_enabled")==false,
            "View controls modified machine bounds or enforcement");
      auto send=[&](domain::Json command) {
        const auto id=client->command(std::move(command));domain::Json result;
        wait_until([&]{for(const auto &event:events)if(event.value("command",0ull)==id&&
          event.at("body").value("status",std::string{})!="Accepted"){result=event.at("body");return true;}return false;});
        check(result.value("status",std::string{})=="Applied","Travel fixture simulator setup failed");
      };
      send({{"action","connect"},{"provider","simulation"}});
      send({{"action","home"},{"position",{0.,0.,0.}}});
      send({{"action","reset"}});wait_until([&]{return status.value("armed",false);});
      button(window,"Generate toolpath")->click();
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();},30000);
      check(button(window,"Cycle Start")->isEnabled(),"Soft limits OFF still blocked an otherwise ready out-of-travel path");
      const auto notice=window.findChild<QLabel *>("cycleNotice");
      check(notice->property("state").toString()=="warning"&&notice->text().startsWith("Outside configured travel"),
            "Out-of-travel path with enforcement OFF lacks its non-blocking warning");
      check(path->travel_caption().contains("Home confirmed"),"Confirmed machine reference was not reflected in travel caption");
      path->view(0.,90.);settle(150);
      window.smoke_screenshot(QString::fromStdWString((scratch/"travel-off-ready-warning.png").wstring()));
      button(window,"Soft limits")->click();
      wait_until([&]{return status.at("config").at("soft_limits_enabled")==true;});
      button(window,"Generate toolpath")->click();
      wait_until([&]{return button(window,"Generate toolpath")->isEnabled();},30000);
      check(!button(window,"Cycle Start")->isEnabled()&&notice->property("state").toString()=="blocked",
            "Soft limits ON failed to block the same out-of-travel program");
      check(path->travel_outline()==outline,"Enabling soft limits changed the configured outline geometry");
      for(const auto &event:events)check(event.at("body").value("action",std::string{})!="run",
                                      "Readiness-only travel check started a program");
      window.close();wait_until([&]{return !client->isRunning();});
      report["passed"]=true;report["checks"]=checks;report["artifacts"]=scratch.string();
      std::cout<<report.dump(2)<<'\n';return 0;
    }
    if(argc>5 && std::string(argv[5])=="recovery-only") {
      auto send=[&](domain::Json command) {
        const auto id=client->command(std::move(command));domain::Json result;
        wait_until([&]{for(const auto &event:events)if(event.value("command",0ull)==id&&
          event.at("body").value("status",std::string{})!="Accepted"){result=event.at("body");return true;}return false;});
        check(result.value("status",std::string{})=="Applied","Recovery fixture service setup failed");
      };
      context="recovery simulator setup";
      send({{"action","connect"},{"provider","simulation"}});
      send({{"action","home"},{"position",{0.,0.,0.}}});
      send({{"action","reset"}});
      wait_until([&]{return status.value("armed",false);});
      const auto projectPath=scratch/"interrupted.contourproject",sourcePath=scratch/"original.nc",staged=scratch/"saved-job.nc";
      const std::string source="G21G90G94\nG1X0Y0Z0F600\nG1X1Y0Z0\nM2\n";
      persistence::durable_bytes(sourcePath,source);persistence::durable_bytes(staged,source);
      auto project=projects::make_project("Recovery fixture");
      projects::Operation operation;operation.id=domain::unique_id();operation.title="Interrupted carve";
      operation.setup_id=project.setups.front().id;operation.tool=1;
      operation.source=projects::identify_source(sourcePath,projectPath);
      operation.context={{"config_signature",planner::config_signature(domain::MachineConfig::from_json(status.at("config")))},
        {"fixture",status.at("fixture")},{"tool",1},{"reference",status.at("reference")},{"air_run",true},{"physical",false}};
      project.operations.push_back(operation);
      projects::begin_operation(project,0,projectPath,operation.context);
      projects::finish_operation(project,0,false,{{"stop_confirmed",true},{"fixture","interrupted offline"}});
      projects::save_project(projectPath,project);
      const domain::Vec3 originalStart{1.,2.,3.};
      domain::Json record={{"source_path",domain::path_to_utf8(staged)},{"source_hash",domain::sha256(source)},
        {"config",status.at("config")},{"reference",status.at("reference")},{"physical",false},{"air_run",true},
        {"engine_hash",domain::file_sha256(domain::path_to_utf8(options.engine))},{"original_start",originalStart},
        {"outcome","Stopped"},{"last_submitted_line",2},
        {"project",{{"path",domain::path_to_utf8(projectPath)},{"id",project.id},{"operation_id",operation.id},
          {"execution_fingerprint",project.operations.front().execution_fingerprint}}}};
      auto recoverAndRun=[&](const QString &expectedTitle,unsigned fromLine) {
        persistence::durable_json(scratch/"simulation"/"last-program.json",record);
        bool reviewed=false;QString actualTitle;
        QTimer decision;decision.setInterval(20);
        QObject::connect(&decision,&QTimer::timeout,&window,[&]{
          if(auto *question=qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
            actualTitle=question->windowTitle();reviewed=true;question->button(QMessageBox::Yes)->click();
          }
        });
        decision.start();button(window,"Load previous job")->click();
        wait_until([&]{return reviewed&&button(window,"Generate toolpath")->isEnabled();});
        decision.stop();
        check(actualTitle==expectedTitle,"Recovery omitted the required project/detached review");
        button(window,"Generate toolpath")->click();
        wait_until([&]{return button(window,"Generate toolpath")->isEnabled();},30000);
        check(button(window,"Cycle Start")->isEnabled(),"Recovered fixture could not generate a runnable preview");
        window.findChild<QSpinBox *>("fromLine")->setValue(int(fromLine));
        const auto oldEvents=events.size();
        start_cycle(window);
        domain::Json terminal;
        wait_until([&]{for(std::size_t i=oldEvents;i<events.size();++i){const auto &body=events[i].at("body");
          if(body.value("action",std::string{})=="run"&&body.value("status",std::string{})!="Accepted"){terminal=body;return true;}}
          return false;},30000);
        check(terminal.value("status",std::string{})=="Applied","Recovered UI job was rejected or failed");
        wait_until([&]{return status.value("phase",std::string{})=="Ready";});
        return persistence::read_json(scratch/"simulation"/"last-program.json");
      };
      context="compatible queued recovery";
      const auto resumed=recoverAndRun("Review interrupted project operation",3);
      check(resumed.at("project").at("id")==project.id&&resumed.at("project").at("operation_id")==operation.id,
            "Compatible UI recovery lost the queued project binding");
      check(resumed.at("original_start").get<domain::Vec3>()==originalStart,"Compatible UI recovery lost original program start");
      check(projects::load_project(projectPath).operations.front().status==projects::OperationStatus::Interrupted,
            "A resumed suffix incorrectly completed the entire project operation");
      check(status.value("air_run",false),"Recovery disabled Air run without operator action");
      context="changed project source recovery";
      persistence::durable_bytes(sourcePath,source+"(CAM edited)\n");
      const auto priorProject=projects::load_project(projectPath).to_json();
      const auto detached=recoverAndRun("Previous job context changed",1);
      check(!detached.contains("project"),"Changed source silently retained queued recovery binding");
      check(detached.at("original_start").get<domain::Vec3>()!=originalStart,"Detached recovery reused old program origin");
      check(projects::load_project(projectPath).to_json()==priorProject,"Detached job changed the interrupted project history");
      persistence::durable_bytes(sourcePath,source);
      project=projects::load_project(projectPath);project.operations.front().context["air_run"]=false;
      project.operations.front().execution_fingerprint=projects::operation_fingerprint(project,0);
      projects::save_project(projectPath,project);
      record["air_run"]=false;
      record["project"]["execution_fingerprint"]=project.operations.front().execution_fingerprint;
      context="Air run context mismatch recovery";
      const auto inhibited=recoverAndRun("Previous job context changed",1);
      check(!inhibited.contains("project")&&status.value("air_run",false),"Recovery rebound a different Air run context or removed inhibition");
      context="completed project recovery";
      project=projects::load_project(projectPath);project.operations.front().context["air_run"]=true;
      project.operations.front().execution_fingerprint=projects::operation_fingerprint(project,0);
      project.operations.front().status=projects::OperationStatus::Complete;
      projects::save_project(projectPath,project);
      record["air_run"]=true;record["project"]["execution_fingerprint"]=project.operations.front().execution_fingerprint;
      const auto completed=recoverAndRun("Previous job context changed",1);
      check(!completed.contains("project")&&projects::load_project(projectPath).operations.front().status==projects::OperationStatus::Complete,
            "Recovery reran or relabeled a completed project operation");
      context="explicit completed-operation mode review";
      project=projects::load_project(projectPath);project.operations.front().context["air_run"]=false;
      project.operations.front().execution_fingerprint=projects::operation_fingerprint(project,0);
      projects::save_project(projectPath,project);
      std::exception_ptr reviewFailure;
      QTimer::singleShot(60,&window,[&] {
        auto *dialog=window.findChild<QDialog *>("projectDialog");
        try {
          check(dialog&&dialog->isVisible(),"Project mode-review dialog unavailable");
          QTimer::singleShot(40,dialog,[&] {
            if(auto *picker=qobject_cast<QFileDialog *>(QApplication::activeModalWidget())) {
              picker->selectFile(QString::fromStdWString(projectPath.wstring()));
              QMetaObject::invokeMethod(picker,"accept",Qt::DirectConnection);
            }
          });
          button(*dialog,"Open")->click();
          auto *operations=dialog->findChild<QTableWidget *>("projectOperations");
          wait_until([&]{return operations->rowCount()==1&&dialog->findChild<QLabel *>("projectNotice")->text().startsWith("Source identity check complete");});
          operations->selectRow(0);
          bool modesShown=false;
          QTimer decision;decision.setInterval(20);
          QObject::connect(&decision,&QTimer::timeout,dialog,[&] {
            if(auto *question=qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
              modesShown=question->text().contains("Simulation / Air run OFF")&&question->text().contains("Simulation / Air run ON");
              question->button(QMessageBox::Yes)->click();
            }
          });
          decision.start();button(*dialog,"Review and load selected")->click();
          wait_until([&]{return !dialog->isVisible();});decision.stop();
          check(modesShown,"Completed-operation review hid the previous/new execution modes");
          const auto changed=projects::load_project(projectPath).operations.front();
          check(changed.status==projects::OperationStatus::NeedsReview&&changed.context.at("air_run")==true&&
            changed.context.at("physical")==false,"Mode review retained old completion or lost controller mode");
        } catch(...) {reviewFailure=std::current_exception();}
        if(dialog&&dialog->isVisible())dialog->reject();
      });
      window.findChild<QAction *>("guitarProject")->trigger();
      if(reviewFailure)std::rethrow_exception(reviewFailure);
      window.close();wait_until([&]{return !client->isRunning();});
      report["passed"]=true;report["checks"]=checks;report["artifacts"]=scratch.string();
      std::cout<<report.dump(2)<<'\n';return 0;
    }
    check(window.findChildren<QScrollArea *>().empty(), "Operator panels must not be scroll areas");
    // 1.12.1: each work row has its own amber "Set 0" key where "mm" was;
    // no Set XYZ 0; "Probe Z" starts the touch-off after one question; the Go to keys sit
    // below a divider. MACHINE has no go-home keys. Open, Recent and Close are one family.
    auto setKeys = window.findChildren<QPushButton *>("setWork");
    auto goKeys = window.findChildren<QPushButton *>("goWork");
    auto workReadouts = window.findChildren<QPushButton *>("workLCD");
    auto machineReadouts = window.findChildren<QPushButton *>("machineLCD");
    check(workReadouts.size()==3 && machineReadouts.size()==3,
          "Position panel must expose three separate Work and Machine readings");
    QStringList setTexts, goTexts;
    for (auto *k : setKeys) setTexts << k->text();
    for (auto *k : goKeys) goTexts << k->text();
    setTexts.sort(); goTexts.sort();
    check(setTexts == QStringList({"Probe Z", "Set 0", "Set 0", "Set 0"}) &&
              goTexts == QStringList({"Go to XY 0", "Go to Z 0"}),
          ("WORK key texts are not as asked: " + setTexts.join("|") + " / " + goTexts.join("|"))
              .toStdString().c_str());
    auto top = [&](QWidget *w) { return w->mapTo(&window, QPoint()).y(); };
    auto rect_of = [&](QWidget *w) { return QRect(w->mapTo(&window, QPoint()), w->size()); };
    for (int axis = 0; axis < 3; ++axis) {
      QPushButton *setKey = nullptr;
      for (auto *k : setKeys)
        if (k->accessibleName() == QString("Set work %1 to zero").arg("XYZ"[axis])) setKey = k;
      check(setKey != nullptr, "A work axis has no Set 0 key");
      const auto keyRect = rect_of(setKey), lcdRect = rect_of(workReadouts[axis]);
      check(keyRect.left() > lcdRect.right() &&
                std::abs(keyRect.center().y() - lcdRect.center().y()) <= 1,
            "A Set 0 key does not sit on its own work row, right of the number");
    }
    auto *workDock = window.findChild<QDockWidget *>("workDock");
    for (auto *l : workDock->findChildren<QLabel *>())
      check(l->text() != "mm", "WORK rows still show mm");
    for (auto *b : window.findChildren<QPushButton *>())
      check(b->text() != "Set XYZ 0" && !b->text().startsWith("Go home"),
            "Set XYZ 0 or a go-home key is still there");
    auto *goLabel = window.findChild<QLabel *>("goWorkGroup");
    auto *divider = window.findChild<QFrame *>("workDivider");
    check(goLabel && divider && goLabel->text() == "Move to work zero", "Go group label or divider missing");
    // Cockpit: the Set 0 keys end their axis rows; Probe Z heads the key column on the right,
    // above the divider and the go keys.
    int highestGo = 100000;
    QPushButton *probeKey = nullptr;
    for (auto *k : setKeys) if (k->text() == "Probe Z") probeKey = k;
    for (auto *k : goKeys) highestGo = std::min(highestGo, top(k));
    check(probeKey && top(probeKey) + probeKey->height() <= top(divider) &&
              top(divider) <= top(goLabel) && top(goLabel) < highestGo,
          "Probe Z and the go keys are not in separate groups, Probe Z above go");
    {
      const auto dockBottom = workDock->mapTo(&window, QPoint()).y() + workDock->height();
      for (auto *k : setKeys + goKeys)
        check(k->isVisible() && top(k) + k->height() <= dockBottom && k->height() >= 24 &&
                  k->visibleRegion().boundingRect().height() >= k->height() - 1,
              ("A WORK key is cut off or squeezed at 1280x720: " + k->text() + " h=" +
               QString::number(k->height()) + " visible=" +
               QString::number(k->visibleRegion().boundingRect().height()))
                  .toStdString().c_str());
    }
    {
      auto fileKeys = window.findChildren<QPushButton *>("fileKey");
      QStringList names;
      for (auto *k : fileKeys) names << k->text();
      names.sort();
      check(names == QStringList({"Close", "Open G-code", "Recent"}), "Open, Recent and Close are not one family");
      for (auto *k : fileKeys)
        check(k->height() == fileKeys.front()->height() && k->width() == fileKeys.front()->width() &&
                  std::abs(rect_of(k).center().y() - rect_of(fileKeys.front()).center().y()) <= 1,
              "Open, Recent and Close differ in size or row");
    }
    check(ui::theme_stylesheet("QPushButton#setWork { border-color: #B8892E; }").contains("setWork") &&
              qApp->styleSheet().contains("QPushButton#setWork") &&
              qApp->styleSheet().contains("QPushButton#goWork") &&
              qApp->styleSheet().contains("QPushButton#fileKey"),
          "Set, go and file keys have no distinct styles");
    window.smoke_screenshot(QString::fromStdWString((scratch / "console-startup.png").wstring()));
    for(int axis=0;axis<3;++axis) {
      const auto workRect=QRect(workReadouts[axis]->mapTo(&window,QPoint()),workReadouts[axis]->size());
      const auto machineRect=QRect(machineReadouts[axis]->mapTo(&window,QPoint()),machineReadouts[axis]->size());
      // Cockpit: work and machine numbers share each axis row, work first.
      check(std::abs(workRect.center().y()-machineRect.center().y())<=1 && machineRect.left()>workRect.right(),
            "Work and Machine readouts must share each axis row, Work on the left");
      check(window.findChild<QDockWidget *>("workDock")->isAncestorOf(machineReadouts[axis]),
            "Machine readout escaped the Position panel");
      check(QFontInfo(machineReadouts[axis]->font()).pixelSize()<QFontInfo(workReadouts[axis]->font()).pixelSize(),
            ("Machine numbers must be styled apart from (smaller than) work numbers: " +
             std::to_string(QFontInfo(machineReadouts[axis]->font()).pixelSize()) + " / " +
             std::to_string(QFontInfo(workReadouts[axis]->font()).pixelSize())).c_str());
      if(axis>0)check(workReadouts[axis]->y()>workReadouts[axis-1]->y(),"Work XYZ must form vertical rows");
    }
    check(button(window,"Generate toolpath")->isVisible(),"Generate toolpath is not visible");
    {
      const auto previousContext = context;
      context = "Cockpit layout";
      auto d = [&](const char *name) { auto *x = window.findChild<QDockWidget *>(name); check(x, name); return x; };
      auto g = [&](QDockWidget *x) { return QRect(x->mapTo(&window, QPoint()), x->size()); };
      const auto path = g(d("toolpathDock")), program = g(d("programDock")), position = g(d("workDock")),
                 jog = g(d("jogDock")), feed = g(d("feedDock")), spindle = g(d("spindleDock")), cycle = g(d("cycleDock"));
      check(std::abs(path.top() - program.top()) <= 1 && program.left() > path.right(),
            "Toolpath and Program must share the top row");
      for (auto r : {position, jog, feed, cycle})
        check(std::abs(r.top() - position.top()) <= 1 && r.top() > path.bottom(),
              "Position, Jog, Feed and Cycle must form the bottom deck");
      check(std::abs(spindle.left() - feed.left()) <= 1 && spindle.top() > feed.bottom(),
            "Spindle must sit under Feed in one column");
      const int gap = jog.left() - position.right();
      check(gap > 0 && feed.left() - jog.right() == gap && cycle.left() - feed.right() == gap &&
                spindle.top() - feed.bottom() == gap && position.top() - path.bottom() == gap,
            ("Panel gaps differ: " + std::to_string(gap) + " " + std::to_string(feed.left() - jog.right()) + " " +
             std::to_string(cycle.left() - feed.right()) + " " + std::to_string(spindle.top() - feed.bottom()))
                .c_str());
      QSet<QRgb> accents;
      for (auto *name : {"workDock", "jogDock", "feedDock", "spindleDock", "cycleDock", "toolpathDock", "programDock"}) {
        auto *bar = static_cast<ui::keys::PanelTitleBar *>(d(name)->titleBarWidget());
        check(bar->accent().isValid() && bar->icon() != ui::keys::PanelIcon::None,
              "Every operator panel heading needs its colour and icon");
        accents.insert(bar->accent().rgb());
      }
      check(accents.size() == 7, "Panel heading colours must differ");
      for (const auto *name : {"Soft limits", "Air run", "Keyboard jog"})
        check(button(window, name)->objectName() == "stateToggle" && button(window, name)->isCheckable(),
              "Soft limits, Air run and Keyboard jog must be the same lit-strip toggles");
      for (auto *axis : window.findChildren<QLabel *>("lcdAxis"))
        check(QFontInfo(axis->font()).pixelSize() >= 20,
              ("X, Y and Z letters must be large: " + std::to_string(QFontInfo(axis->font()).pixelSize())).c_str());
      check(button(window, "Undo zero") != nullptr, "Undo zero key is missing");
      window.grab().save(QString::fromStdWString((scratch / "cockpit-1280x720.png").wstring()));
      context = previousContext;
    }
    for(auto *number:window.findChildren<QDoubleSpinBox *>())
      check(number->alignment().testFlag(Qt::AlignLeft),"Numeric editors must align left");
    for(auto *number:window.findChildren<QSpinBox *>())
      check(number->alignment().testFlag(Qt::AlignLeft),"Integer editors must align left");
    for (auto *b : window.findChildren<QPushButton *>())
      if (b->isVisible()) {
        auto rectangle = QRect(b->mapTo(&window, QPoint(0, 0)), b->size());
        check(window.rect().contains(rectangle),
              "A visible button falls outside the console at 1280x720");
      }
    for (auto name : {"workLCD", "machineLCD"}) {
      auto displays = window.findChildren<QPushButton *>(name);
      for (int i = 0; i < displays.size(); ++i)
        for (int j = i + 1; j < displays.size(); ++j) {
          auto a = QRect(displays[i]->mapTo(&window, QPoint()), displays[i]->size()),
               b = QRect(displays[j]->mapTo(&window, QPoint()), displays[j]->size());
          check(!a.intersects(b), "Coordinate LCDs overlap at 1280x720");
        }
    }
    check(!button(window, "Find controllers")->isEnabled(),
          "Simulation-only mode must disable physical discovery");
    window.smoke_screenshot(QString::fromStdWString((scratch / "console-1280x720.png").wstring()));
    context = "connect";
    button(window, "Connect")->click();
    wait_until([&] { return status.value("connected", false); });
    check(!status.value("prepared", false) && !status.value("armed", false),
          "Connect implicitly enabled or prepared the controller");
    auto *dock = window.findChild<QDockWidget *>("cycleDock");
    for (const auto *name : {"Cycle Start", "Cycle Pause", "Cycle Stop", "Generate toolpath", "Air run", "Reset"})
      check(dock && dock->isAncestorOf(button(window, name)), "A cycle key left the Cycle panel");
    check(top(button(window,"Reset")) > top(button(window,"Air run")),
          "Reset must appear at the bottom of the Cycle panel");
    check(button(window,"Reset")->height()>=60,"Reset target must be taller than ordinary buttons");
    for (const auto *name : {"Cycle Start", "Cycle Stop", "Generate toolpath", "Air run"})
      check(button(window,name)->height()>=42,"Cycle row keys must keep their 42 px height");
    check(!window.menuBar()->isVisible() && window.findChild<QToolButton *>("viewMenuButton") &&
          window.findChild<QToolButton *>("panelsMenuButton"),"Header View/Panels must replace duplicate menus");
    check(button(window,"Stop · Esc")->isVisible(),"Persistent header Stop is missing");
    auto *jogFeed = window.findChild<QDoubleSpinBox *>("jogFeed");
    auto *spindleSpeed = window.findChild<QDoubleSpinBox *>("spindleSpeed");
    check(jogFeed && jogFeed->value() == 4000., "Jog default is not 4000 mm/min");
    check(spindleSpeed && spindleSpeed->value() == 18000., "Spindle default is not 18000 RPM");
    check(status.value("air_run", false), "Air run did not start enabled");
    jogFeed->setValue(300.); // Keep this functional fixture's travel bounded.
    context = "home";
    QTimer::singleShot(20, [] {
      if (auto *d = qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
        d->button(QMessageBox::Yes)->click();
    });
    button(window, "Set Home here…")->click();
    wait_until([&] { return status.value("reference_trust", 0) == 1; });
    context = "keys that need enabled motion are greyed out";
    check(!button(window, "Go to XY 0")->isEnabled() && !button(window, "Go to Z 0")->isEnabled() &&
              [&] { for (auto *k : window.findChildren<QPushButton *>("setWork")) if (k->accessibleName() == "Set work X to zero") return k; return static_cast<QPushButton *>(nullptr); }()->isEnabled(),
          "Go keys must be disabled until motion is enabled; Zero keys need only a controller");
    context = "enable";
    button(window, "Reset")->click();
    wait_until([&] { return status.value("armed", false); });
    check(button(window, "Go to XY 0")->isEnabled(), "Go keys unavailable while armed and idle");
    context = "zero work asks first";
    {
      const auto before = status.value("revision", 0ull);
      QString title;
      bool cancelIsDefault = false;
      QTimer::singleShot(20, [&] {
        if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
          title = box->windowTitle();
          cancelIsDefault = static_cast<QAbstractButton *>(box->defaultButton()) ==
                            box->button(QMessageBox::Cancel);
          box->button(QMessageBox::Cancel)->click();
        }
      });
      [&] { for (auto *k : window.findChildren<QPushButton *>("setWork")) if (k->accessibleName() == "Set work X to zero") return k; return static_cast<QPushButton *>(nullptr); }()->click();
      settle(100);
      check(title == "Set X 0" && cancelIsDefault,
            "Set X 0 must ask first, with Cancel as the default");
      check(status.value("revision", 0ull) == before, "Cancelled Set X 0 changed the work zero");
    }
    context = "probe Z asks first, then starts without the settings window";
    {
      QString title;
      bool cancelIsDefault = false;
      QTimer::singleShot(20, [&] {
        if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget())) {
          title = box->windowTitle();
          cancelIsDefault = static_cast<QAbstractButton *>(box->defaultButton()) ==
                            box->button(QMessageBox::Cancel);
          box->button(QMessageBox::Cancel)->click();
        }
      });
      button(window, "Probe Z")->click();
      settle(150);
      check(title == "Probe Z" && cancelIsDefault && QApplication::activeModalWidget() == nullptr,
            "Probe Z must ask first (Cancel default) and open no settings window when cancelled");
    }
    context = "undo after a work zero change";
    {
      auto offset = [&] { return status.at("config").at("work_offset").get<domain::Vec3>(); };
      auto set_work = [&](int axis, double value) {
        QTimer::singleShot(20, [value] {
          if (auto *d = qobject_cast<QInputDialog *>(QApplication::activeModalWidget())) {
            d->setDoubleValue(value);
            d->accept();
          }
        });
        QPushButton *lcd = nullptr;
        for (auto *b : window.findChildren<QPushButton *>())
          if (b->accessibleName() == QString("Work %1 coordinate").arg("XYZ"[axis]))
            lcd = b;
        check(lcd != nullptr, "Work coordinate key missing");
        const auto was = offset();
        lcd->click();
        wait_until([&] { return offset() != was; });
      };
      const auto original = offset();
      set_work(0, 12.5);
      const auto after_x = offset();
      auto *undo = window.findChild<QPushButton *>("undoWorkZero");
      check(undo != nullptr, "No Undo key after a work zero change");
      wait_until([&] { return undo->isVisible(); });
      check(undo->text().startsWith("Undo") && undo->toolTip().contains("G54"),
            "Undo key does not say what it restores");
      set_work(1, 7.);
      undo->click();
      wait_until([&] { return offset() == after_x; });
      settle(50);
      check(!undo->isVisible() && QApplication::activeModalWidget() == nullptr,
            "Undo stayed visible after use or opened a window");
      // A later change made another way (a touch-off, the Offsets window) retires
      // the Undo, so it can never put back an older zero over that newer change.
      set_work(0, 5.);
      wait_until([&] { return undo->isVisible(); });
      {
        const auto was = offset();
        client->command({{"action", "work_set"}, {"axis", 2}, {"value", 3.}});
        wait_until([&] { return offset() != was; });
        settle(50);
        check(!undo->isVisible(), "Undo stayed armed after a later work zero change");
      }
      // Put the original zero back for the later checks (service Undo, exact).
      client->command({{"action", "work_restore"}, {"fixture", "G54"}, {"offset", original},
                       {"expected_offset", offset()}});
      wait_until([&] { return offset() == original; });
    }
    check(status.value("prepared", false), "Reset did not initialize before enabling");
    check(button(window, "Reset")->property("state").toString() == "enabled",
          "Reset must be steady while motion is enabled");
    check(button(window, "Keyboard jog")->isEnabled(), "Keyboard control unavailable while armed");
    context="single spindle start/stop target";
    QPushButton *spindleToggle=nullptr;
    for(auto *b:window.findChildren<QPushButton *>())
      if(b->property("role").toString()=="spindleToggle") spindleToggle=b;
    check(spindleToggle,"Spindle toggle missing");
    button(window,"Air run")->click();
    wait_until([&]{return !status.value("air_run",true) && spindleToggle->isEnabled();});
    auto confirmSpindle=[] {
      QTimer::singleShot(20, [] {
        auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
        if(box && box->windowTitle()=="Start spindle") box->button(QMessageBox::Yes)->click();
      });
    };
    QTimer::singleShot(20, [] {
      auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
      if(box) box->button(QMessageBox::Cancel)->click();
    });
    QTest::mouseClick(spindleToggle,Qt::LeftButton);
    check(status.value("spindle_rpm",0.)==0,"Cancel started spindle");
    confirmSpindle();
    QTest::mousePress(spindleToggle,Qt::LeftButton);
    wait_until([&]{return status.value("spindle_rpm",0.)>0;});
    QTest::mouseRelease(spindleToggle,Qt::LeftButton);
    wait_until([&]{return spindleToggle->text()=="Spindle stop";});
    check(spindleToggle->isChecked(),"Spindle active strip missing");
    QTest::mousePress(spindleToggle,Qt::LeftButton);
    wait_until([&]{return status.value("spindle_rpm",1.)==0;});
    check(spindleToggle->isDown(),"Spindle OFF waited for release");
    QTest::mouseRelease(spindleToggle,Qt::LeftButton);
    wait_until([&]{return spindleToggle->text()=="Spindle start";});
    confirmSpindle();
    QTest::mousePress(spindleToggle,Qt::LeftButton);
    QTest::mouseRelease(spindleToggle,Qt::LeftButton);
    QTest::mousePress(spindleToggle,Qt::LeftButton);
    QTest::mouseRelease(spindleToggle,Qt::LeftButton);
    settle(350);
    check(status.value("spindle_rpm",1.)==0,"Rapid start/OFF restarted spindle");
    context="guard spindle OFF during a moving cycle";
    auto spindleJob=scratch/"spindle-guard.nc";
    persistence::durable_bytes(spindleJob,"G21G90G94\nM3S9000\nG1X5F60\nM5\nM30\n");
    window.load_file(QString::fromStdWString(spindleJob.wstring()));
    wait_until([&]{return button(window,"Cycle Start")->isEnabled();},30000);
    start_cycle(window);
    wait_until([&]{return status.value("phase",std::string{})=="Running" && status.value("spindle_rpm",0.)>0;});
    {
      // Closing the window during a cycle must ask first; Cancel keeps the job running.
      bool asked = false;
      QTimer::singleShot(20, [&] {
        if (auto *box = qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
            box && box->windowTitle() == "Stop the job and close?") {
          asked = true;
          box->button(QMessageBox::Cancel)->click();
        }
      });
      window.close();
      check(asked && window.isVisible() && status.value("phase", std::string{}) == "Running",
            "Closing during a cycle must ask first and keep running on Cancel");
    }
    QTimer::singleShot(20, [] {
      if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
        box->button(QMessageBox::Cancel)->click();
    });
    QTest::mouseClick(spindleToggle,Qt::LeftButton);
    check(status.value("phase",std::string{})=="Running" && status.value("spindle_rpm",0.)>0,"Cancel interrupted spindle/cycle");
    QTimer::singleShot(20, [] {
      if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
        box->button(QMessageBox::Yes)->click();
    });
    QTest::mouseClick(spindleToggle,Qt::LeftButton);
    wait_until([&]{return status.value("phase",std::string{})=="Paused" && status.value("spindle_rpm",1.)==0;});
    const auto pausedCounts=status.at("counts");settle(100);
    check(status.at("counts")==pausedCounts,"Spindle OFF left cycle moving");
    button(window,"Cycle Stop")->click();
    wait_until([&]{return !status.value("armed",true);});
    button(window,"Reset")->click();
    wait_until([&]{return status.value("armed",false);});
    button(window,"Air run")->click();
    wait_until([&]{return status.value("air_run",false);});
    context="Cycle Start with an out-of-date toolpath warns and does not start";
    {
      // The stopped cycle left the machine away from where the loaded toolpath was
      // generated. Cycle Start must not run it, and must say why in a window.
      wait_until([&]{return button(window,"Cycle Start")->isEnabled();},30000);
      const auto before=status.value("operation",0ull);
      bool warned=false,offeredGenerate=false;
      QTimer::singleShot(40,&window,[&]{
        auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget());
        if(box&&box->objectName()=="staleToolpathWarning") {
          warned=box->text().contains("was not started");
          box->grab().save(QString::fromStdWString((scratch/"stale-toolpath-warning.png").wstring()));
          for(auto *b:box->buttons())if(b->text()=="Generate toolpath"){offeredGenerate=true;b->click();return;}
          box->reject();
        }
      });
      button(window,"Cycle Start")->click();
      check(warned&&offeredGenerate,"Out-of-date toolpath did not produce the warning window");
      settle(150);
      check(status.value("operation",0ull)==before&&status.value("phase",std::string{})!="Running",
            "Out-of-date toolpath started a cycle");
      // Generate from the warning updates the preview only; a normal Cycle Start then runs.
      wait_until([&]{return button(window,"Cycle Start")->isEnabled();},30000);
      start_cycle(window);
      wait_until([&]{return status.value("phase",std::string{})=="Running"&&status.value("operation",0ull)!=before;},30000);
      // Stop in the first instant of the cycle, while the service may still be waiting for
      // its first planner batch: an operator Stop, not a fault. Home stays trusted.
      button(window,"Cycle Stop")->click();
      wait_until([&]{return !status.value("armed",true);});
      check(status.value("reference_trust",0)==1&&status.value("fault",std::string{}).empty(),
            "A Stop at the very start of a cycle was treated as a fault and left Home for review");
      button(window,"Reset")->click();
      wait_until([&]{return status.value("armed",false);});
    }
    context="M0 pauses, marks its line, and Cycle Start continues without a window";
    {
      // Fails the check (instead of hanging in a modal window) if Cycle Start opens the spindle window.
      bool resumeWindow=false;
      auto watchForWindow=[&]{QTimer::singleShot(120,&window,[&]{
        if(auto *d=qobject_cast<QDialog *>(QApplication::activeModalWidget());d&&d->objectName()=="resumeSpindleDialog"){resumeWindow=true;d->reject();}});};
      auto pauseJob=scratch/"leading-m0.nc";
      persistence::durable_bytes(pauseJob,"G21G90G94\n(M0 in a comment is not a stop)\nM0\nM3S1000\nG1X2F600\nM00\nG1X8F600\nM30\n");
      window.load_file(QString::fromStdWString(pauseJob.wstring()));
      wait_until([&]{return button(window,"Cycle Start")->isEnabled();},30000);
      start_cycle(window);
      wait_until([&]{return status.value("phase",std::string{})=="Paused";},30000);
      auto *list=window.findChild<QListView *>("gcodeView");
      auto *startKey=button(window,"Cycle Start");
      auto marked=[&](int line){return list->model()->data(list->model()->index(line-1,0),Qt::BackgroundRole).isValid();};
      wait_until([&]{return marked(3);},3000);
      check(!list->currentIndex().isValid()&&list->visualRect(list->model()->index(2,0)).intersects(list->viewport()->rect()),
            "The waiting M0 line is hidden under a selection or scrolled out of view");
      wait_until([&]{return startKey->property("attention").toString()=="on";},3000);
      check(!window.findChild<QMessageBox *>("programPauseNotice")&&!QApplication::activeModalWidget(),
            "A program stop opened a window");
      check(!marked(2)&&!marked(6),"A comment was taken for the stop, or a later stop is marked already");
      window.grab().save(QString::fromStdWString((scratch/"program-pause-line.png").wstring()));
      watchForWindow();start_cycle(window);settle(200);
      check(!resumeWindow,"Continuing from M0 with the spindle off opened a window");
      // Second stop, written M00, after an M3: in air run there is still nothing to decide.
      wait_until([&]{return status.value("phase",std::string{})=="Paused"&&status.value("line",0u)>=5;},30000);
      wait_until([&]{return marked(6);},3000);
      check(!marked(3),"The first stop stayed marked at the second stop");
      watchForWindow();start_cycle(window);settle(200);
      check(!resumeWindow,"Air run after an M3 opened the spindle window");
      wait_until([&]{return status.value("phase",std::string{})!="Paused";},30000);
      wait_until([&]{return startKey->property("attention").toString()=="off";},3000);
      wait_until([&]{return status.value("phase",std::string{})=="Ready";},30000);
      check(!marked(6)||status.value("line",0u)==6,"A stop mark stayed after the job finished");
    }
    context="Settings Stop dispatches before mouse release";
    std::exception_ptr setupFailure;
    QTimer::singleShot(60,&window,[&] {
      auto *dialog=window.findChild<QDialog *>("machineSettingsDialog");
      try {
        check(dialog&&dialog->isVisible(),"Machine setup did not open");
        auto *stop=button(*dialog,"Stop · Esc");
        QTest::mousePress(stop,Qt::LeftButton);
        wait_until([&]{return !status.value("armed",true);},2000);
        check(stop->isDown(),"Setup Stop only dispatched after release");
        QTest::mouseRelease(stop,Qt::LeftButton);
      } catch(...) { setupFailure=std::current_exception(); }
      if(dialog)dialog->reject();
    });
    window.findChild<QAction *>("controlConfiguration")->trigger();
    if(setupFailure)std::rethrow_exception(setupFailure);
    button(window,"Reset")->click();
    wait_until([&]{return status.value("armed",false);});
    context = "keyboard X";
    window.activateWindow();
    jogFeed->setFocus();
    QTest::mouseClick(button(window, "Keyboard jog"), Qt::LeftButton);
    wait_until([&] { return window.hasFocus(); }, 1000);
    QElapsedTimer key_start;
    key_start.start();
    auto first_counts = status.at("counts");
    QTest::keyPress(&window, Qt::Key_Right);
    wait_until([&] { return status.at("counts") != first_counts; });
    report["key_press_to_observed_motion_ms"] = key_start.elapsed();
    wait_until([&] { return status.at("machine")[0].get<double>() > .5; });
    context = "simultaneous X/Y";
    const double x = status.at("machine")[0];
    QElapsedTimer transition;
    transition.start();
    QTest::keyPress(&window, Qt::Key_Up);
    wait_until([&] { return status.at("machine")[1].get<double>() > .3; }, 3000);
    report["jog_vector_transition_ms"] = transition.elapsed();
    check(status.at("machine")[0].get<double>() > x + .4,
          "Accepted jog receipt prematurely ended hold");
    check(status.at("machine")[1].get<double>() > .3,
          "Simultaneous X and Y keys did not jog both axes");
    context = "simultaneous XYZ";
    QTest::keyPress(&window, Qt::Key_PageDown);
    wait_until([&] { return status.at("machine")[2].get<double>() < -.2; }, 3000);
    context = "jog release";
    QElapsedTimer key_release;
    key_release.start();
    QTest::keyRelease(&window, Qt::Key_Right);
    QTest::keyRelease(&window, Qt::Key_Up);
    QTest::keyRelease(&window, Qt::Key_PageDown);
    wait_until([&] {
      return status.value("phase", std::string{}) == "Ready" ||
             status.value("phase", std::string{}) == "Stopped";
    });
    auto stopped = status.at("counts");
    report["key_release_to_ready_ms"] = key_release.elapsed();
    settle(350);
    check(status.at("counts") == stopped, "Key release did not leave stationary counters");
    context = "Ctrl single step without auto-repeat or modifier-release jog";
    auto *stepSize=window.findChild<QDoubleSpinBox *>("jogStepSize");
    check(stepSize,"Missing step selector");stepSize->setValue(.1);window.setFocus();
    const auto beforeStep=status.at("machine")[0].get<double>();
    QTest::keyPress(&window,Qt::Key_Right,Qt::ControlModifier);
    wait_until([&]{return status.at("machine")[0].get<double>()>beforeStep+.09 && status.value("phase",std::string{})=="Ready";},3000);
    const auto stepEnd=status.at("counts");
    QKeyEvent repeatStep(QEvent::KeyPress,Qt::Key_Right,Qt::ControlModifier,{},true);
    QApplication::sendEvent(&window,&repeatStep);
    QKeyEvent repeatAfterCtrl(QEvent::KeyPress,Qt::Key_Right,Qt::NoModifier,{},true);
    QApplication::sendEvent(&window,&repeatAfterCtrl);
    QTest::keyRelease(&window,Qt::Key_Control);
    settle(300);
    check(status.at("counts")==stepEnd,"Ctrl release or repeat started additional motion");
    check(std::abs(status.at("machine")[0].get<double>()-beforeStep-.1)<.007,"Ctrl press did not move exactly selected step");
    QTest::keyRelease(&window,Qt::Key_Right);
    QTest::keyClick(&window,Qt::Key_Right,Qt::ControlModifier);
    wait_until([&]{return status.at("machine")[0].get<double>()>beforeStep+.19 && status.value("phase",std::string{})=="Ready";},3000);
    stopped=status.at("counts");
    context="keyboard Step mode";
    auto *keyMode=window.findChild<QComboBox *>("keyboardJogMode");
    check(keyMode,"Keyboard mode missing");
    wait_until([&]{return keyMode->isEnabled();});
    check(!keyMode->isVisible()&&button(window,"Continuous")->isChecked()&&!button(window,"Step")->isChecked(),
          "Keyboard mode is not shown as two buttons with Continuous selected");
    button(window,"Step")->click();
    check(keyMode->currentIndex()==1&&button(window,"Step")->isChecked()&&!button(window,"Continuous")->isChecked(),
          "Step button did not select step mode");
    button(window,"Step")->click();
    check(keyMode->currentIndex()==1&&button(window,"Step")->isChecked(),"Clicking the active mode button cleared it");
    const double singleStart=status.at("machine")[0];
    QTest::keyPress(&window,Qt::Key_Right);
    wait_until([&]{return status.at("machine")[0].get<double>()>singleStart+.09 && status.value("phase",std::string{})=="Ready";});
    QKeyEvent stepRepeat(QEvent::KeyPress,Qt::Key_Right,Qt::NoModifier,{},true);
    QApplication::sendEvent(&window,&stepRepeat);
    settle(150);
    check(std::abs(status.at("machine")[0].get<double>()-singleStart-.1)<.007,"Step mode repeated or used wrong distance");
    QTest::keyRelease(&window,Qt::Key_Right);
    wait_until([&]{return keyMode->isEnabled();});
    keyMode->setCurrentIndex(0);
    context = "keyboard hold despite mouse step and immediate repress";
    button(window, "Mouse step")->click();
    window.setFocus();
    auto repressed_start = status.at("machine")[0].get<double>();
    QTest::keyPress(&window, Qt::Key_Right);
    wait_until([&] { return status.at("machine")[0].get<double>() > repressed_start + .35; }, 3000);
    QTest::keyRelease(&window, Qt::Key_Right);
    QTest::keyPress(&window, Qt::Key_Left);
    wait_until([&] { return status.at("machine")[0].get<double>() < repressed_start - .2; }, 3000);
    QTest::keyRelease(&window, Qt::Key_Left);
    wait_until([&] { return status.value("phase", std::string{}) == "Ready"; }, 2000);
    stopped = status.at("counts");
    settle(250);
    check(status.at("counts") == stopped, "Repressed key continued after its own release");
    button(window, "Mouse step")->click();
    context = "text focus";
    QDoubleSpinBox *feed = nullptr;
    for (auto *entry : window.findChildren<QDoubleSpinBox *>())
      if (entry->accessibleName().startsWith("Jog feed"))
        feed = entry;
    check(feed, "Jog feed control missing");
    feed->setFocus();
    auto before = status.at("counts");
    QTest::keyClick(feed, Qt::Key_Right);
    settle(350);
    check(status.at("counts") == before, "Text editing caused movement");
    context = "focus loss";
    feed->clearFocus();
    window.setFocus();
    QTest::keyPress(&window, Qt::Key_Right);
    wait_until([&] { return status.at("counts") != before; });
    QEvent deactivate(QEvent::ApplicationDeactivate);
    QElapsedTimer focus_release;
    focus_release.start();
    QApplication::sendEvent(&app, &deactivate);
    wait_until([&] { return status.value("phase", std::string{}) == "Ready"; }, 2000);
    report["jog_focus_release_ms"] = focus_release.elapsed();
    stopped = status.at("counts");
    settle(350);
    check(status.at("counts") == stopped, "Losing application focus did not release jog");
    // Key-up is lost to the other app; return must not need a toggle cycle.
    context="focus return without keyboard toggle";
    feed->setFocus();
    QEvent reactivate(QEvent::ApplicationActivate);
    QApplication::sendEvent(&app,&reactivate);
    wait_until([&]{return window.hasFocus();});
    check(button(window,"Keyboard jog")->isChecked(),"Focus return disabled keyboard");
    QTest::keyPress(&window,Qt::Key_Right);
    wait_until([&]{return status.at("counts")!=stopped;});
    QTest::keyRelease(&window,Qt::Key_Right);
    wait_until([&]{return status.value("phase",std::string{})=="Ready";});
    context = "mouse hold through refresh";
    window.activateWindow();
    window.setFocus();
    settle(40);
    auto *mouse_jog = button(window, "X+");
    auto mouse_start = status.at("machine")[0].get<double>();
    QTest::mousePress(mouse_jog, Qt::LeftButton);
    settle(450);
    QTest::mouseRelease(mouse_jog, Qt::LeftButton);
    wait_until([&] { return status.value("phase", std::string{}) == "Ready"; });
    check(status.at("machine")[0].get<double>() > mouse_start + .3,
          "Mouse hold was lost during telemetry refresh");
    stopped = status.at("counts");
    settle(200);
    check(status.at("counts") == stopped, "Mouse release did not stop jogging");
    context = "file load";
    auto file = scratch / "ui-round-trip.nc";
    const auto roundTripWork=status.at("work").get<domain::Vec3>();
    // Absolute fixture coordinates make the overlay test detect accidental
    // rebasing, while the subsequent cycle still returns to the exact start.
    const auto roundTripSource=QString("G21G90G94\nG1X%1Y%2Z%3F1200\nG1X%4Y%5Z%6\nM2\n")
      .arg(roundTripWork[0]+20.,0,'f',6).arg(roundTripWork[1]+20.,0,'f',6)
      .arg(roundTripWork[2]-20.,0,'f',6).arg(roundTripWork[0],0,'f',6)
      .arg(roundTripWork[1],0,'f',6).arg(roundTripWork[2],0,'f',6);
    persistence::durable_bytes(file,roundTripSource.toStdString());
    window.load_file(QString::fromStdWString(file.wstring()));
    context = "automatic preview after opening";
    wait_until([&] { return button(window, "Cycle Start")->isEnabled(); }, 30000);
    check(window.findChild<ui::Toolpath *>("mainToolpath")->program_geometry()!=nullptr,
          "Opening source did not automatically generate geometry");
    check(status.value("armed", false), "Preview disabled controller");
    {
      context="standalone reference capture preserves machine placement";
      auto *mainPath=window.findChild<ui::Toolpath *>("mainToolpath");
      const auto originalProgramPoints=mainPath->program_geometry()->points;
      const auto originalOffset=domain::MachineConfig::from_json(status.at("config")).get_work_offset();
      const auto originalWorkX=status.at("work")[0].get<double>();
      const auto stationaryCounts=status.at("counts");
      button(window,"Compare overlay…")->click();
      auto *overlay=window.findChild<QDialog *>("comparisonOverlayDialog");
      check(overlay&&overlay->isVisible(),"Standalone comparison dialog did not open");
      auto *capture=overlay->findChild<QPushButton *>("captureReference");
      check(capture&&capture->isEnabled(),"Valid generated path could not be captured");
      capture->click();settle(80);
      const auto saved=persistence::read_json(scratch/"comparison-reference.json");
      check(saved.value("space",std::string{})=="machine_mm"&&saved.contains("machine_geometry")&&
            saved.contains("placement"),"Capture did not persist a machine-space reference and placement");
      check(!saved.at("machine_geometry").at("points").empty()&&
            saved.at("placement").at("active_fixture")==status.at("fixture"),
            "Captured reference lost its geometry or fixture identity");
      check(mainPath->reference_layer().geometry&&
            !mainPath->reference_layer().geometry->points.empty(),"Captured reference was not shown on the main drawing");
      const auto referencePoints=mainPath->reference_layer().geometry->points;
      auto *physicalLimit=overlay->findChild<QLabel *>("referencePhysicalLimit");
      check(physicalLimit&&physicalLimit->text().contains("cannot measure physical misalignment"),
            "Comparison omitted its physical-measurement limitation");
      check(overlay->grab().save(QString::fromStdWString((scratch/"standalone-overlay.png").wstring())),
            "Could not save comparison dialog evidence");
      overlay->close();settle(80);
      auto setWorkX=[&](double value) {
        const auto revision=status.value("revision",0ull);
        const auto command=client->command({{"action","work_set"},{"axis",0},{"value",value}});
        domain::Json receipt;
        wait_until([&]{for(const auto &event:events)
          if(event.value("command",0ull)==command&&event.at("body").value("status",std::string{})!="Accepted") {
            receipt=event.at("body");return true;
          }return false;});
        check(receipt.value("status",std::string{})=="Applied","Overlay fixture work-offset edit was rejected");
        wait_until([&]{return status.value("revision",0ull)>revision&&
          std::abs(status.at("work")[0].get<double>()-value)<1e-6;});
        check(status.at("counts")==stationaryCounts,"Work-coordinate edit moved the simulated machine");
        button(window,"Generate toolpath")->click();
        wait_until([&]{return button(window,"Cycle Start")->isEnabled();},30000);
      };
      setWorkX(originalWorkX-8.);
      check(mainPath->program_geometry()->points!=originalProgramPoints,
            "Absolute current job did not move when its Work offset changed");
      const auto afterOffset=persistence::read_json(scratch/"comparison-reference.json");
      check(afterOffset.at("machine_geometry")==saved.at("machine_geometry")&&
            afterOffset.at("placement")==saved.at("placement"),
            "Regeneration rewrote the reference's original machine geometry or placement");
      check(mainPath->reference_layer().geometry->points==referencePoints&&
            mainPath->reference_record().at("placement")==saved.at("placement"),
            "Current Work offset rebased the displayed comparison reference");
      setWorkX(originalWorkX);
      check(domain::MachineConfig::from_json(status.at("config")).get_work_offset()==originalOffset&&
            mainPath->program_geometry()->points==originalProgramPoints,
            "Overlay check failed to restore the original Work offset and executable path");
      check(status.at("counts")==stationaryCounts&&status.value("armed",false)&&
            status.value("air_run",false),"Comparison changed motion, enable or Air run state");

      context="cached Diagnostics Overview evidence";
      const auto beforeDiagnostics=events.size();
      std::exception_ptr diagnosticsFailure;
      auto *diagnosticsAction=window.findChild<QAction *>("diagnostics");
      check(diagnosticsAction&&diagnosticsAction->isEnabled(),"Cached diagnostics action is unavailable");
      QTimer::singleShot(80,&window,[&] {
        auto *dialog=window.findChild<QDialog *>("diagnosticsDialog");
        try {
          check(dialog&&dialog->isVisible(),"Cached diagnostics dialog did not open");
          auto *tabs=dialog->findChild<QTabWidget *>();
          check(tabs&&tabs->tabText(0)=="Overview","Diagnostics Overview page is missing");
          tabs->setCurrentIndex(0);
          check(dialog->findChild<QLabel *>("diagnostics_runtime")&&
                dialog->findChild<QLabel *>("diagnostics_feed"),"Diagnostics omitted cached timing/feed fields");
          check(dialog->grab().save(QString::fromStdWString((scratch/"diagnostics-overview.png").wstring())),
                "Could not save cached diagnostics evidence");
        } catch(...) { diagnosticsFailure=std::current_exception(); }
        if(dialog)dialog->reject();
      });
      diagnosticsAction->trigger();
      if(diagnosticsFailure)std::rethrow_exception(diagnosticsFailure);
      for(std::size_t i=beforeDiagnostics;i<events.size();++i)
        check(events[i].at("body").value("action",std::string{})!="diagnostics_read",
              "Opening cached Diagnostics requested a new input scan");
      check(status.at("counts")==stationaryCounts,"Cached diagnostics caused motion");
      for(QSize size:{QSize(1280,720),QSize(1536,864)}) {
        window.resize(size);settle(180);
        for(auto *control:window.findChildren<QPushButton *>())if(control->isVisible())
          check(window.rect().contains(QRect(control->mapTo(&window,QPoint()),control->size())),
                "Loaded dock layout contains an inaccessible control");
        window.smoke_screenshot(QString::fromStdWString((scratch/
          ("console-loaded-"+std::to_string(size.width())+"x"+std::to_string(size.height())+".png")).wstring()));
      }
      window.resize(1280,720);settle(100);
      window.activateWindow();window.setFocus();
      report["standalone_overlay_checked"]=true;
      report["comparison_moved_hardware"]=false;
    }
    auto *editor = window.findChild<QListView *>("gcodeView");
    check(editor && editor->model()->rowCount() == 5, "Virtual G-code model row mapping failed");
    editor->setCurrentIndex(editor->model()->index(2, 0));
    auto *fromLine = window.findChild<QSpinBox *>("fromLine");
    check(fromLine && fromLine->value() == 3, "Selecting source did not choose restart line");
    editor->setFocus();
    QTest::keyClick(editor, Qt::Key_Up);
    settle(200);
    check(status.at("counts") == stopped, "Navigating G-code lines caused jogging");
    editor->setCurrentIndex(editor->model()->index(0, 0));
    window.setFocus();
    context = "cycle start";
    const auto beforeCancel=status.at("counts");
    QTimer::singleShot(20, [] {
      if(auto *box=qobject_cast<QMessageBox *>(QApplication::activeModalWidget()))
        box->button(QMessageBox::Cancel)->click();
    });
    button(window,"Cycle Start")->click();
    settle(80);
    check(status.at("counts")==beforeCancel && status.value("phase",std::string{})=="Ready","Cancel started a cycle");
    start_cycle(window);
    wait_until([&] { return status.value("phase", std::string{}) == "Running"; });
    context="paused air-run cycle continues on Cycle Start without a window";
    button(window,"Cycle Pause")->click();
    wait_until([&]{return status.value("phase",std::string{})=="Paused";});
    wait_until([&]{return button(window,"Cycle Start")->property("attention").toString()=="on";},3000);
    {
      bool resumeWindow=false;
      QTimer::singleShot(120,&window,[&]{
        if(auto *d=qobject_cast<QDialog *>(QApplication::activeModalWidget());d&&d->objectName()=="resumeSpindleDialog"){resumeWindow=true;d->reject();}});
      start_cycle(window);settle(200);
      check(!resumeWindow,"Resuming an air run opened a window");
    }
    wait_until([&]{return status.value("phase",std::string{})=="Running";});
    check(window.findChild<QLabel *>("runTiming")->text().contains("Elapsed"),"Run timing is missing");
    wait_until([&] { return status.value("line", 0u) > 1; });
    check(editor->currentIndex().row() + 1 == int(status.value("line", 0u)),
          "Running source line is not followed");
    check(fromLine->value() == 1, "Automatic following changed the restart selection");
    QApplication::sendEvent(&app, &deactivate);
    settle(150);
    check(status.value("phase", std::string{}) == "Running",
          "Application switch stopped a G-code program");
    wait_until(
        [&] {
          return status.value("message", std::string{}).find("Complete") != std::string::npos;
        },
        20000);
    check(status.at("counts") == stopped, "G-code round trip changed its final point");
    auto *progress = window.findChild<QProgressBar *>("cycleProgress");
    // Terminal telemetry and the matching completion receipt travel separately.
    // Only the receipt may certify 100%; wait for it as in completion_ui above.
    wait_until([&]{return progress && progress->value()==1000;},2000);
    check(progress && progress->value() == 1000, "Completed cycle did not finish progress bar");
    context = "invalid preview preserves connection";
    auto invalid_file = scratch / "invalid-preview.nc";
    persistence::durable_bytes(invalid_file, "G21\nG999 X100\nM2\n");
    window.load_file(QString::fromStdWString(invalid_file.wstring()));
    wait_until([&] { return button(window, "Generate toolpath")->isEnabled(); });
    button(window, "Generate toolpath")->click();
    wait_until([&] { return button(window, "Generate toolpath")->isEnabled(); });
    settle(200);
    check(status.value("connected", false) && status.value("armed", false),
          "Invalid preview changed the controller connection or enable state");
    check(!button(window, "Cycle Start")->isEnabled(), "Invalid G-code became runnable");
    check(status.at("counts") == stopped, "Preview parsing changed machine counts");
    auto *notice = window.findChild<QLabel *>("cycleNotice");
    check(notice && notice->text().contains("line", Qt::CaseInsensitive),
          "Preview error was overwritten by routine status refresh");
    window.load_file(QString::fromStdWString(file.wstring()));
    wait_until([&] { return button(window, "Generate toolpath")->isEnabled(); });
    button(window, "Generate toolpath")->click();
    wait_until([&] { return button(window, "Cycle Start")->isEnabled(); });
    auto *path = window.findChild<ui::Toolpath *>();
    check(path, "Toolpath widget missing");
    auto geometry = std::make_shared<ui::Geometry>();
    geometry->path.moveTo(0, 0);
    for (int i = 1; i <= 100000; ++i) {
      geometry->path.lineTo(i % 500, std::sin(i * .002) * 100);
      geometry->points.push_back({double(i % 500), std::sin(i * .002) * 100, double(i % 25)});
    }
    geometry->minimum = {0, -100, 0};
    geometry->maximum = {500, 100, 25};
    geometry->bounds = geometry->path.boundingRect();
    path->set(geometry);
    context = "cached scene ready for repaint measurement";
    // Measure the cached drawing, not a race with its initial worker render.
    // A fixed 200 ms sleep was not proof that that asynchronous work finished.
    wait_until([&] {
      const auto workers = path->findChildren<QFutureWatcherBase *>();
      return std::all_of(workers.begin(), workers.end(), [](auto *worker) { return worker->isFinished(); });
    });
    settle(100);
    std::vector<double> renders;
    QImage image(window.size(), QImage::Format_ARGB32_Premultiplied);
    for (int i = 0; i < 120; ++i) {
      QElapsedTimer timer;
      timer.start();
      window.render(&image);
      renders.push_back(timer.nsecsElapsed() / 1e6);
      QCoreApplication::processEvents();
    }
    report["render_ms"] = {{"samples", renders.size()},
                           {"p50", percentile(renders, .50)},
                           {"p95", percentile(renders, .95)},
                           {"p99", percentile(renders, .99)},
                           {"max", *std::max_element(renders.begin(), renders.end())}};
    report["preview_segments"] = 100000;
#ifdef CONTOUR_SANITIZED
    report["render_budget_checked"] = false;
    report["render_budget_note"] = "AddressSanitizer build: functional and memory checks only; the "
                                   "unchanged frame-time limits are enforced by Release tests.";
#else
    report["render_budget_checked"] = true;
    const bool render_budget_met=percentile(renders,.95)<=16.7&&percentile(renders,.99)<=33.;
    // Package portability checks still measure and report paint times, but
    // functional coverage must finish even on a busy development machine.
    // Normal CTest runs retain the strict, unchanged performance gate.
    const bool enforce_render_budget=!(argc>5&&std::string(argv[5])=="portable");
    report["render_budget_met"]=render_budget_met;
    report["render_budget_enforced"]=enforce_render_budget;
    if(!enforce_render_budget)
      report["render_budget_note"]="Package functional workflow; performance is reported separately, not used to skip remaining controls";
    if (!render_budget_met) {
      window.smoke_screenshot(QString::fromStdWString((scratch / "render-budget-failure.png").wstring()));
      report["render_breakdown_ms"] = domain::Json::object();
      for (auto *panel : window.findChildren<QDockWidget *>()) {
        if (!panel->isVisible() || panel->isFloating()) continue;
        QImage target(panel->size(), QImage::Format_ARGB32_Premultiplied);
        std::vector<double> samples;
        for (int sample = 0; sample < 16; ++sample) {
          QElapsedTimer clock; clock.start();
          panel->render(&target);
          samples.push_back(clock.nsecsElapsed() / 1e6);
          QCoreApplication::processEvents();
        }
        report["render_breakdown_ms"][panel->objectName().toStdString()] =
            {{"p50", percentile(samples, .5)}, {"p95", percentile(samples, .95)}};
      }
    }
    if(enforce_render_budget)
      check(render_budget_met,"UI rendering exceeded its declared frame-work budget");
#endif
    report["logical_size"] = {window.width(), window.height()};
    report["device_pixel_ratio"] = window.devicePixelRatioF();
    window.smoke_screenshot(QString::fromStdWString((scratch / "console-loaded.png").wstring()));
    button(window, "Close")->click();
    check(!button(window, "Cycle Start")->isEnabled(), "Closing G-code did not invalidate Run");
    context = "Reset stops on press and release cannot re-enable";
    QTest::mousePress(button(window, "Reset"), Qt::LeftButton);
    wait_until([&] { return !status.value("armed", true); }, 2000);
    QTest::mouseRelease(button(window, "Reset"), Qt::LeftButton);
    settle(150);
    check(!status.value("armed", true), "Reset release re-enabled after Stop was processed");
    context = "custom panel layout and persistent Stop";
    auto *toolpathDock=window.findChild<QDockWidget *>("toolpathDock");
    auto *feedDock=window.findChild<QDockWidget *>("feedDock");
    check(toolpathDock&&feedDock,"Native operator docks are missing");
    toolpathDock->hide();feedDock->hide();settle(80);
    check(button(window,"Stop · Esc")->isVisible(),"Hiding drawing removed the persistent Stop");
    button(window,"Reset")->click();
    wait_until([&]{return status.value("armed",false);});
    QTest::mousePress(button(window,"Stop · Esc"),Qt::LeftButton);
    wait_until([&]{return !status.value("armed",true);});
    QTest::mouseRelease(button(window,"Stop · Esc"),Qt::LeftButton);
    window.findChild<QAction *>("savePanelLayout")->trigger();
    check(persistence::read_json(scratch/"panel-layout.json").value("version",0)==2,"Custom dock layout was not saved");
    window.resize(1536,864);settle(80);
    check(!toolpathDock->isVisible()&&!feedDock->isVisible(),"Resize overwrote custom panel visibility");
    window.findChild<QAction *>("restorePanelDefaults")->trigger();settle(100);
    check(toolpathDock->isVisible()&&feedDock->isVisible(),"Restore defaults did not restore hidden controls");
    button(window,"History")->click();settle(50);
    check(window.findChild<QDockWidget *>("messagesDock")->isVisible(),"Top message history did not expand");
    window.findChild<QDockWidget *>("messagesDock")->hide();
    window.resize(1280,720);settle(100);
    window.close();
    wait_until([&] { return !window.isVisible(); }, 5000);
    check(!client->isRunning(), "Service connection outlived orderly console shutdown");
    context = "remember selected controller without connecting";
    auto preferencesOptions = options;
    preferencesOptions.data = scratch / "preferences";
    preferencesOptions.simulation_only = false;
    preferencesOptions.auto_connect = false; // never look for a real controller in tests
    {
      ui::Console selection(preferencesOptions, QString::fromLocal8Bit(argv[1]),
                            QString::fromLocal8Bit(argv[4]));
      auto *mode = selection.findChild<QComboBox *>("controllerMode");
      check(mode && mode->currentIndex() == 0, "Unconfigured profile must start in simulation");
      mode->setCurrentIndex(1);
      selection.close();
      wait_until([&] { return !selection.findChild<ipc::Client *>()->isRunning(); });
    }
    {
      ui::Console selection(preferencesOptions, QString::fromLocal8Bit(argv[1]),
                            QString::fromLocal8Bit(argv[4]));
      auto *selectionClient = selection.findChild<ipc::Client *>();
      wait_until([&] { return selectionClient->state().contains("phase"); });
      check(selectionClient->isRunning(), "Rapid reopen did not reacquire the machine profile");
      auto *mode = selection.findChild<QComboBox *>("controllerMode");
      check(mode && mode->currentIndex() == 1, "PoKeys selection was not remembered");
      mode->setCurrentIndex(0);
      check(persistence::read_json(preferencesOptions.data / "connection-preferences.json")
                    .at("provider") == "simulation",
            "Simulation selection was not saved");
      selection.close();
      wait_until([&] { return !selection.findChild<ipc::Client *>()->isRunning(); });
    }
    // 1.12.0 auto-connect: the app connects to the last controller once on start. Outputs stay
    // disabled; not found is one line in the message bar, no window, no retry.
    auto auto_connect_case = [&](const char *name, const domain::Json &preferences) {
      auto o = options;
      o.data = scratch / name;
      std::filesystem::create_directories(o.data);
      persistence::Store(o.data).save_config(config);
      persistence::durable_json(o.data / "connection-preferences.json", preferences);
      auto console = std::make_unique<ui::Console>(o, QString::fromLocal8Bit(argv[1]),
                                                   QString::fromLocal8Bit(argv[4]));
      auto *c = console->findChild<ipc::Client *>();
      auto connects = std::make_shared<int>(0);
      auto last = std::make_shared<domain::Json>(domain::Json::object());
      QObject::connect(c, &ipc::Client::received, console.get(), [connects, last](const QByteArray &data) {
        const auto j = domain::Json::parse(data.toStdString());
        if (j.value("kind", std::string{}) == "result" &&
            j.at("body").value("action", std::string{}) == "connect" &&
            j.at("body").value("status", std::string{}) != "Accepted")
          ++*connects;
        if (j.value("kind", std::string{}) == "telemetry")
          *last = j.at("body");
      });
      return std::make_tuple(std::move(console), c, connects, last);
    };
    context = "auto-connect to the last controller";
    {
      auto [console, c, connects, last] = auto_connect_case("auto-simulation", {{"provider", "simulation"}});
      wait_until([&] { return last->value("connected", false); }, 10000);
      settle(200);
      check(!last->value("armed", true) && *connects == 1 &&
                QApplication::activeModalWidget() == nullptr,
            "Auto-connect armed motion, connected more than once or opened a window");
      console->close();
      wait_until([&] { return !c->isRunning(); });
    }
    context = "auto-connect not found";
    {
      auto [console, c, connects, last] =
          auto_connect_case("auto-missing", {{"provider", "pokeys"}, {"serial", 10001}});
      wait_until([&] { return *connects == 1; }, 10000);
      auto *banner = console->findChild<QLabel *>("banner");
      settle(3000);
      check(*connects == 1 && !last->value("connected", false) && banner &&
                banner->text().startsWith("Auto-connect:") &&
                QApplication::activeModalWidget() == nullptr,
            ("Auto-connect not found was retried, opened a window or had no plain line: connects " +
             std::to_string(*connects) + " banner '" + (banner ? banner->text().toStdString() : "none") + "'").c_str());
      console->close();
      wait_until([&] { return !c->isRunning(); });
    }
    report["checks"] = checks;
    report["passed"] = true;
    report["functional_checks_completed"] = true;
    report["artifacts"] = scratch.string();
  } catch (const std::exception &e) {
    report["passed"] = false;
    report["checks"] = checks;
    report["error"] = e.what();
    report["last_status"] = last_status;
    report["connection_error"] = connection_error;
    report["events"] = events;
    report["test_context"] = context;
  }
  std::cout << report.dump(2) << '\n';
  return report.value("passed", false) ? 0 : 1;
}
