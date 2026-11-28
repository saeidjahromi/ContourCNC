#include <contour/ui/reference_overlay.hpp>
#include <contour/planner/pin_holes.hpp>
#include <contour/persistence.hpp>
#include <QBoxLayout>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSignalBlocker>
#include <QtConcurrent>

namespace contour::ui {
using namespace domain;
namespace {
struct PinResult { Json record=Json::object(); QString error; };
bool busy(const Json &s) {
  const auto p=s.value("phase",std::string{});
  return p=="Running"||p=="Planning"||p=="Pausing"||p=="Paused"||p=="Finishing";
}
QString qpath(const std::filesystem::path &p) { return QString::fromStdString(path_to_utf8(p)); }
QString xyz(const Vec3 &p) {
  return QString("X %1 · Y %2 · Z %3 mm").arg(p[0],0,'f',3).arg(p[1],0,'f',3).arg(p[2],0,'f',3);
}
Json context(const Json &status,const MachineConfig &config) {
  return planner::pin_machine_context(config,status.value("physical",false),
    status.value("reference",Vec3{}),status.value("controller_identity",Json::object()));
}
QString run_text(const Json &record) {
  if(!record.contains("last_run")) return "No run recorded. Load for milling, then use Cycle Start.";
  const auto &r=record.at("last_run"); const auto &e=r.at("evidence");
  const auto mode=!e.value("physical",false)?"Simulation":e.value("air_run",true)?"Air run":"Machine run";
  const auto state=r.value("status",std::string{});
  return QString("Last %1: %2\n%3").arg(mode,
    state=="Running"?"in progress / completion not confirmed":QString::fromStdString(state),
    QString::fromStdString(r.value("finished_utc",r.value("started_utc",std::string{}))));
}
}
void Console::read_pin_preferences() {
  try {
    const auto file=options_.data/"pin-holes-view.json";
    if(!std::filesystem::exists(file)) return;
    const auto j=persistence::read_json(file,4096);
    pin_visible_=j.value("visible",true);
    select_pin_pattern(j.value("selected",std::string{}));
  } catch(const std::exception &e) { log(QString("Pin holes: %1").arg(e.what()),true); }
}
void Console::save_pin_preferences() {
  // This tiny preference file contains no run evidence or geometry.
  try { persistence::durable_json(options_.data/"pin-holes-view.json",
      {{"schema",1},{"selected",selected_pin_id_},{"visible",pin_visible_}}); }
  catch(const std::exception &e) { log(QString("Pin-hole view could not be saved: %1").arg(e.what()),true); }
}
void Console::select_pin_pattern(const std::string &id) {
  selected_pin_id_=id; const auto generation=++pin_generation_;
  pin_loading_=!id.empty();
  ready_buttons();
  if(id.empty()) { apply_pin_pattern(Json::object()); return; }
  const auto profile=options_.data;
  auto *watcher=new QFutureWatcher<PinResult>(this);
  connect(watcher,&QFutureWatcher<PinResult>::finished,this,[=] {
    auto r=watcher->result();watcher->deleteLater();
    if(generation!=pin_generation_)return;
    pin_loading_=false;
    ready_buttons();
    if(!r.error.isEmpty()) {
      pin_record_=Json::object();path_->pin_layer({});
      pin_notice_->setText("Pin holes could not be loaded: "+r.error);pin_notice_->show();
      log(pin_notice_->text(),true);return;
    }
    apply_pin_pattern(std::move(r.record));
  });
  watcher->setFuture(QtConcurrent::run([profile,id] {
    PinResult r;try{r.record=pins::load(profile,id);}catch(const std::exception &e){r.error=QString::fromUtf8(e.what());}return r;
  }));
}
void Console::apply_pin_pattern(Json record) {
  pin_record_=std::move(record);
  if(pin_record_.empty()) { path_->pin_layer({});pin_notice_->hide();return; }
  try {
    const auto &placement=pins::display_placement(pin_record_);
    const auto name=QString::fromStdString(pin_record_.at("name").get<std::string>());
    path_->pin_layer({reference_overlay::geometry(placement,false),QColor("#68D8C6"),.95,pin_visible_,
      "Pin holes · "+name+(pin_record_.contains("completed_placement")?" · completed run":" · planned")});
    update_pin_notice();
    ready_buttons();
  }catch(const std::exception &e){path_->pin_layer({});log(QString::fromUtf8(e.what()),true);}
}
void Console::update_pin_notice() {
  if(pin_record_.empty() || !status_.contains("config")) return;
  const auto text=pins::warning(pin_record_,config_,status_);
  const auto notice=text.empty()?QString{}:QString("Pin holes: %1Saved path stays fixed.").arg(QString::fromStdString(text));
  if(pin_notice_->text()!=notice)pin_notice_->setText(notice);
  pin_notice_->setVisible(!notice.isEmpty());
}
bool Console::bind_pin_run(Json &command) {
  if(loaded_pin_id_.empty())return true;
  if(pin_loading_ || pin_record_.empty() || selected_pin_id_!=loaded_pin_id_ ||
      pin_record_.value("source_hash",std::string{})!=plan_->source_hash) {
    log("Open Pin holes and load this saved pattern for milling again before starting",true);return false;
  }
  const auto revision=preview_revision_, generation=preview_generation_;
  const auto warning=pins::warning(pin_record_,config_,status_);
  if(!warning.empty()) {
    QMessageBox review(QMessageBox::Warning,"Pin-hole placement changed",
      QString::fromStdString(warning)+"\n\nThe saved reference stays at its original machine position. "
      "This run uses the CURRENT generated toolpath. Check its placement before proceeding.",
      QMessageBox::Cancel,this);
    review.setObjectName("pinPlacementReview");
    auto *proceed=review.addButton("Run at current placement",QMessageBox::AcceptRole);
    review.exec();if(review.clickedButton()!=proceed)return false;
    if(!plan_||preview_generation_!=generation||preview_revision_!=revision||busy(status_)) {
      log("Toolpath or machine state changed during pin-hole review; review again",true);return false;
    }
  }
  command["pin_pattern_id"]=loaded_pin_id_;
  command["pin_pattern_revision"]=pin_record_.at("revision");
  return true;
}
void Console::pin_holes_dialog() {
  if(auto *existing=findChild<QDialog *>("pinHolesDialog")){existing->show();existing->raise();existing->activateWindow();return;}
  release_jog();
  auto *d=new QDialog(this);d->setObjectName("pinHolesDialog");d->setAttribute(Qt::WA_DeleteOnClose);
  d->setWindowTitle("Pin holes · saved machine placement");d->resize(650,520);
  auto *layout=new QVBoxLayout(d);layout->setSpacing(10);
  auto *intro=new QLabel("Keep locating-pin G-code and its placement for flipping the stock. "
    "Show the saved path over any job; load it for milling when you need the holes again.");
  intro->setWordWrap(true);layout->addWidget(intro);
  auto *selection=new QComboBox;selection->setObjectName("pinPatternSelection");
  selection->setMinimumContentsLength(24);selection->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  layout->addWidget(selection);
  auto *name=new QLineEdit;name->setPlaceholderText("Optional pattern name, e.g. Neck locating pins");
  name->setMaxLength(80);name->setObjectName("pinPatternName");layout->addWidget(name);
  auto *addRow=new QHBoxLayout;auto *load=new QPushButton("Add pin-hole G-code…"),*capture=new QPushButton("Use current toolpath");
  load->setObjectName("addPinGcode");capture->setObjectName("capturePinPattern");
  addRow->addWidget(load);addRow->addWidget(capture);layout->addLayout(addRow);
  auto *progress=new QProgressBar;progress->setRange(0,0);progress->setFixedHeight(5);progress->hide();layout->addWidget(progress);
  auto *summary=new QLabel;summary->setObjectName("pinPatternSummary");summary->setWordWrap(true);summary->setTextInteractionFlags(Qt::TextSelectableByMouse);layout->addWidget(summary);
  auto *warning=new QLabel;warning->setObjectName("pinPatternWarning");warning->setWordWrap(true);layout->addWidget(warning);
  auto *show=new QCheckBox("Show pin holes over the main toolpath");show->setObjectName("showPinHoles");show->setChecked(pin_visible_);layout->addWidget(show);
  auto *notice=new QLabel("Adding a file saves a planned placement using the current work offsets. "
    "Only a completed machine run, with Air run off, records a completed placement.");
  notice->setWordWrap(true);notice->setObjectName("pinPatternNotice");layout->addWidget(notice);
  auto *limit=new QLabel("The overlay shows the programmed path, including travel moves. It does not measure the stock or check cutter-to-pin collisions.");
  limit->setWordWrap(true);layout->addWidget(limit);layout->addStretch();
  auto *bottom=new QHBoxLayout;auto *mill=new QPushButton("Load for milling"),*clear=new QPushButton("Hide / deselect"),*close=new QPushButton("Close");
  mill->setObjectName("loadPinForMilling");clear->setObjectName("deselectPinPattern");
  for(auto *b:{mill,clear,close}){b->setAutoDefault(false);bottom->addWidget(b);}layout->addLayout(bottom);
  auto working=std::make_shared<bool>(false);
  auto closed=std::make_shared<bool>(false);
  auto render=[=] {
    const bool have=!pin_record_.empty(), idle=!busy(status_)&&!jog_command_&&!keyboard_step_command_;
    load->setEnabled(!*working&&idle&&status_.contains("config")&&!loading_&&!generating_);
    capture->setEnabled(!*working&&idle&&plan_&&!generating_&&!loading_&&preview_revision_==status_.value("revision",0ull));
    selection->setEnabled(!*working&&!pin_loading_);
    mill->setEnabled(!*working&&have&&!pin_loading_&&idle&&!loading_&&!generating_);
    show->setEnabled(have);clear->setEnabled(!*working&&have);
    if(!have){summary->setText(pin_loading_?"Loading saved pin holes…":"No saved pin pattern selected");warning->clear();return;}
    const auto &place=pins::display_placement(pin_record_);const auto &p=place.at("placement");
    const auto fixture=p.at("active_fixture").get<std::string>();
    const auto text=QString("%1 · %2\n%3 offset: %4\nMachine bounds: %5  →  %6\n%7")
      .arg(QString::fromStdString(pin_record_.at("name").get<std::string>()),QString::fromStdString(pins::placement_label(pin_record_)),
        QString::fromStdString(fixture),xyz(p.at("work_offsets").at(fixture).get<Vec3>()),
        xyz(place.at("machine_geometry").at("minimum").get<Vec3>()),xyz(place.at("machine_geometry").at("maximum").get<Vec3>()),run_text(pin_record_));
    if(summary->text()!=text)summary->setText(text);
    const auto warn=QString::fromStdString(pins::warning(pin_record_,config_,status_));
    if(warning->text()!=warn)warning->setText(warn);
  };
  const auto profile=options_.data;
  auto refreshList=[=] {
    auto *watcher=new QFutureWatcher<PinResult>(d);
    connect(watcher,&QFutureWatcher<PinResult>::finished,d,[=] {
      auto r=watcher->result();watcher->deleteLater();
      if(!r.error.isEmpty()){notice->setText(r.error);return;}
      QSignalBlocker block(selection);selection->clear();selection->addItem("Select a saved pin pattern",QString());
      for(const auto &entry:r.record) {
        const auto id=entry.at("id").get<std::string>();
        selection->addItem(QString::fromStdString(entry.at("name").get<std::string>())+
          (entry.contains("error")?" · unreadable":""),QString::fromStdString(id));
      }
      selection->setCurrentIndex(std::max(0,selection->findData(QString::fromStdString(selected_pin_id_))));render();
    });
    watcher->setFuture(QtConcurrent::run([profile]{PinResult r;try{r.record=pins::list(profile);}catch(const std::exception&e){r.error=e.what();}return r;}));
  };
  auto savePattern=[=](const QString &filename,std::shared_ptr<const planner::PlanArtifact> current) {
    if(*working||busy(status_)||jog_command_||keyboard_step_command_)return;
    const auto cfg=config_; const auto ctx=context(status_,cfg);
    const auto start=status_.value("machine",Vec3{});
    const auto title=name->text().trimmed().isEmpty()?QFileInfo(filename).completeBaseName():name->text().trimmed();
    auto cancel=cancel_pin_preview_=std::make_shared<std::atomic<bool>>(false);
    *working=true;progress->show();notice->setText("Saving pin-hole source and generating its machine placement…");render();
    planner::PlanOptions opts;opts.engine_path=options_.engine;opts.cache_directory=profile/"pin-preview";
    opts.enforce_limits=false;opts.allow_limit_preview=true;opts.cancelled=[cancel]{return cancel->load();};
    auto *watcher=new QFutureWatcher<PinResult>(this);
    // Persist on the worker. The saved placement always belongs to the captured
    // configuration, never whichever work zero happens to be active on return.
    connect(watcher,&QFutureWatcher<PinResult>::finished,this,[=] {
      auto r=watcher->result();watcher->deleteLater();
      if(*closed)return;*working=false;progress->hide();
      if(!r.error.isEmpty()){notice->setText(r.error);render();return;}
      ++pin_generation_;pin_loading_=false;
      selected_pin_id_=r.record.at("id").get<std::string>();
      if(current && plan_==current && !loading_) loaded_pin_id_=selected_pin_id_;
      apply_pin_pattern(std::move(r.record));save_pin_preferences();refreshList();
      notice->setText("Saved. The main G-code is unchanged. Load for milling when ready, or leave this path visible over another job.");
      name->clear();render();
    });
    watcher->setFuture(QtConcurrent::run([=] {
      PinResult r;try {
        std::string source;
        if(current)source=current->source;
        else {QFile f(filename);if(!f.open(QIODevice::ReadOnly)||f.size()>32*1024*1024)throw std::runtime_error("Cannot read pin-hole G-code (maximum 32 MiB)");source=f.readAll().toStdString();}
        auto plan=current?current:planner::plan(source,cfg,start,cfg.get_work_offset(),opts);
        if(cancel->load())throw std::runtime_error("Pin-hole import cancelled");
        const auto placement=planner::pin_placement(*plan,filename.toStdString(),ctx);
        r.record=pins::create(profile,title.toStdString(),source,placement);
      }catch(const std::exception &e){r.error=QString::fromUtf8(e.what());}return r;
    }));
  };
  connect(selection,&QComboBox::currentIndexChanged,d,[=]{
    if(*working)return;select_pin_pattern(selection->currentData().toString().toStdString());save_pin_preferences();render();
  });
  connect(show,&QCheckBox::toggled,d,[=](bool enabled){
    pin_visible_=enabled;auto layer=path_->pin_layer();layer.visible=enabled;path_->pin_layer(std::move(layer));save_pin_preferences();
  });
  connect(load,&QPushButton::clicked,d,[=]{
    const auto f=QFileDialog::getOpenFileName(d,"Add locating-pin G-code",last_folder_,"G-code (*.nc *.tap *.ngc *.gcode);;All files (*)");
    if(!f.isEmpty())savePattern(f,{});
  });
  connect(capture,&QPushButton::clicked,d,[=]{
    if(plan_&&preview_revision_==status_.value("revision",0ull))savePattern(filename_,plan_);
  });
  connect(mill,&QPushButton::clicked,d,[=]{
    if(pin_record_.empty()||pin_loading_||busy(status_))return;
    const auto id=selected_pin_id_;d->close();
    load_file(qpath(pins::source_path(profile,id)),{},0,{},std::nullopt,id);
  });
  connect(clear,&QPushButton::clicked,d,[=]{select_pin_pattern({});save_pin_preferences();refreshList();});
  connect(close,&QPushButton::clicked,d,&QDialog::close);
  connect(d,&QDialog::finished,this,[=]{*closed=true;if(*working&&cancel_pin_preview_)*cancel_pin_preview_=true;});
  auto *timer=new QTimer(d);timer->setInterval(300);
  connect(timer,&QTimer::timeout,d,[=]{
    if(*working&&busy(status_)&&cancel_pin_preview_)*cancel_pin_preview_=true;
    render();
  });timer->start();
  refreshList();render();d->show();
}
} // namespace contour::ui
