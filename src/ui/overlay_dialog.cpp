#include <contour/ui/reference_overlay.hpp>
#include <QBoxLayout>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QDir>
#include <QRadioButton>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSlider>

#include <QtConcurrent>

namespace contour::ui {
using namespace domain;
namespace {
struct ReferenceResult { Json record; std::string error; };
struct ReferenceWindowState {
  Json record = Json::object();
  std::shared_ptr<std::atomic<bool>> cancel;
  std::uint64_t generation{};
  bool busy{}, filling{}, closing{};
};
QString local_path(const std::filesystem::path &p) { return QString::fromStdString(path_to_utf8(p)); }
Json record_from_plan(const planner::PlanArtifact &plan, const QString &filename,
                      const std::string &method) {
  return {{"schema",1},{"kind","contour-reference-overlay"},{"space","machine_mm"},
    {"captured_utc",utc_now()},{"method",method},
    {"source",{{"path",filename.toStdString()},{"sha256",plan.source_hash}}},
    {"placement",{{"active_fixture",plan.active_fixture},{"work_offsets",plan.work_offsets},
      {"original_start",plan.source_start.value_or(plan.start)},
      {"config_signature",plan.config_signature}}},
    {"machine_geometry",reference_overlay::machine_geometry(plan)},
    {"display",{{"visible",true},{"opacity",.65},
      {"flip",{{"enabled",false},{"axis","Y"},{"pivot_machine",Vec3{}}}}}}};
}
bool write_record(const QString &filename,const Json &record,QString &error) {
  QSaveFile file(filename); const auto bytes=QByteArray::fromStdString(record.dump(2));
  if(!file.open(QIODevice::WriteOnly)||file.write(bytes)!=bytes.size()||!file.commit()) {
    error=file.errorString();return false;
  }
  return true;
}
struct ReferenceImport {
  std::string source, error, previous_label;
  Json previous_record = Json::object(), previous_run = Json::object();
  bool has_previous() const { return !previous_record.empty() || !previous_run.empty(); }
};
Json read_placement(const std::filesystem::path &path) {
  QFile file(local_path(path));
  if (!file.open(QIODevice::ReadOnly) || file.size() > 24 * 1024 * 1024) return Json::object();
  try {
    auto record=Json::parse(file.readAll().toStdString());
    return record.is_object()?record:Json::object();
  } catch (...) { return Json::object(); }
}
ReferenceImport read_reference(const QString &filename, const std::filesystem::path &root) {
  ReferenceImport result;
  try {
    QFile file(filename);
    if (!file.open(QIODevice::ReadOnly) || file.size() > 32 * 1024 * 1024)
      throw std::runtime_error("Cannot read reference G-code or it exceeds 32 MiB.");
    result.source = file.readAll().toStdString();
    const auto hash = sha256(result.source);
    // A matching filename is not sufficient: the immutable source must match.
    // A run record is placement evidence even if it was stopped or was an air run.
    auto run = read_placement(root / "last-program.json");
    if (run.value("kind", std::string{}) == "program" && run.value("source_hash", std::string{}) == hash && run.contains("config") &&
        run.contains("original_start")) {
      try {
        MachineConfig::from_json(run.at("config")).validate();
        reference_overlay::finite_point(run.at("original_start"));
        result.previous_label = "Previous run · " + run.value("outcome", std::string("recorded")) +
          (run.value("air_run", false) ? " · Air run" : "") + "\n" + run.value("recorded", std::string{});
        result.previous_run = std::move(run);
        return result;
      } catch (...) {} // A malformed old record cannot become assumed placement.
    }
    for (const auto &path : {root / "reference-placements" / (hash + ".json"), root / "comparison-reference.json"}) {
      auto record = read_placement(path);
      try {
        if (record.at("source").value("sha256", std::string{}) != hash) continue;
        reference_overlay::geometry(record);
        result.previous_label = "Saved reference · " + record.value("captured_utc", std::string{}) +
          "\nPreview placement; does not confirm that it was cut.";
        result.previous_record = std::move(record);
        break;
      } catch (...) {}
    }
  } catch (const std::exception &e) { result.error = e.what(); }
  return result;
}
// Current zero is an explicit operator choice, not an inferred historical zero.
int choose_placement(QWidget *parent, const ReferenceImport &source, const MachineConfig &config) {
  QDialog d(parent); d.setWindowTitle("Place reference toolpath");
  d.setObjectName("referencePlacementChoice"); d.setMinimumWidth(440);
  auto *layout = new QVBoxLayout(&d);
  auto *current = new QRadioButton("Use current work zero");
  current->setObjectName("referenceUseCurrentZero"); current->setChecked(true);
  layout->addWidget(current);
  const auto offset = config.get_work_offset();
  auto *today = new QLabel(QString("Current %1 zero · machine X %2 · Y %3 · Z %4 mm")
    .arg(QString::fromStdString(config.active_fixture)).arg(offset[0],0,'f',3)
    .arg(offset[1],0,'f',3).arg(offset[2],0,'f',3));
  today->setWordWrap(true); layout->addWidget(today); layout->addSpacing(8);
  auto *previous = new QRadioButton("Use saved previous zero");
  previous->setObjectName("referenceUsePreviousZero"); previous->setEnabled(source.has_previous());
  layout->addWidget(previous);
  auto *saved = new QLabel(source.has_previous() ? QString::fromStdString(source.previous_label) :
    "No saved placement for this file yet. Use current zero, or load a saved placement file.");
  saved->setObjectName("referencePreviousEvidence"); saved->setWordWrap(true); layout->addWidget(saved);
  auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  buttons->button(QDialogButtonBox::Ok)->setText("Show overlay"); layout->addWidget(buttons);
  QObject::connect(buttons,&QDialogButtonBox::accepted,&d,&QDialog::accept);
  QObject::connect(buttons,&QDialogButtonBox::rejected,&d,&QDialog::reject);
  return d.exec() == QDialog::Accepted ? (previous->isChecked() ? 1 : 0) : -1;
}
} // namespace

void Console::comparison_overlay() {
  if(auto *existing=findChild<QDialog *>("comparisonOverlayDialog")){existing->show();existing->raise();existing->activateWindow();return;}
  release_jog();
  auto *d=new QDialog(this);d->setAttribute(Qt::WA_DeleteOnClose);d->setObjectName("comparisonOverlayDialog");
  d->setWindowTitle("Compare toolpaths · machine-space reference");d->resize(660,570);
  auto state=std::make_shared<ReferenceWindowState>();state->record=path_->reference_record();
  auto *layout=new QVBoxLayout(d);
  auto *note=new QLabel("Keep one reference fixed in machine space while you load or re-zero the current job. "
    "Load a second file, then choose current work zero or its saved previous zero. No Project is required.");
  note->setWordWrap(true);layout->addWidget(note);
  auto *actions=new QHBoxLayout;
  auto *capture=new QPushButton("Capture current toolpath"),*load=new QPushButton("Load reference G-code…");
  capture->setObjectName("captureReference");load->setObjectName("loadReferenceGcode");
  actions->addWidget(capture);actions->addWidget(load);layout->addLayout(actions);
  auto *title=new QLabel("No reference captured");title->setObjectName("referencePlacementSummary");title->setWordWrap(true);layout->addWidget(title);
  auto *form=new QFormLayout;
  auto *visible=new QCheckBox("Show reference on main toolpath");visible->setChecked(true);form->addRow(visible);
  auto *opacity=new QSlider(Qt::Horizontal);opacity->setRange(5,100);opacity->setValue(65);opacity->setAccessibleName("Reference opacity");
  auto *opacityRow=new QHBoxLayout;auto *opacityText=new QLabel("65%");opacityRow->addWidget(opacity);opacityRow->addWidget(opacityText);
  form->addRow("Reference opacity",opacityRow);
  auto *flip=new QCheckBox("Show intended 180° physical flip");flip->setObjectName("referenceFlipEnabled");form->addRow(flip);
  auto *axis=new QComboBox;axis->addItem("Around machine X","X");axis->addItem("Around machine Y","Y");axis->setCurrentIndex(1);form->addRow("Flip axis",axis);
  std::array<QDoubleSpinBox *,3> pivot{};auto *pivotRow=new QHBoxLayout;
  for(int a=0;a<3;++a){pivotRow->addWidget(new QLabel(QString(QChar("XYZ"[a]))));pivot[a]=new QDoubleSpinBox;
    pivot[a]->setRange(-1e8,1e8);pivot[a]->setDecimals(3);pivot[a]->setSuffix(" mm");pivot[a]->setKeyboardTracking(false);
    pivot[a]->setButtonSymbols(QAbstractSpinBox::NoButtons);pivotRow->addWidget(pivot[a]);}
  form->addRow("Machine pivot",pivotRow);layout->addLayout(form);
  auto *flipHint=new QLabel("The pivot is in MACHINE coordinates. Z is the flip-plane center, usually halfway through the stock. "
    "The flip changes this comparison only; executable G-code is unchanged.");flipHint->setWordWrap(true);layout->addWidget(flipHint);
  auto *applyFlip=new QPushButton("Apply display placement");applyFlip->setObjectName("applyReferencePlacement");layout->addWidget(applyFlip);
  auto *physical=new QLabel("Geometry comparison cannot measure physical misalignment. Measured locating points or probing are required to establish the real part position.");
  physical->setObjectName("referencePhysicalLimit");physical->setWordWrap(true);layout->addWidget(physical);
  auto *notice=new QLabel;notice->setWordWrap(true);layout->addWidget(notice);
  auto *progress=new QProgressBar;progress->setRange(0,0);progress->setFixedHeight(6);progress->hide();layout->addWidget(progress);
  auto *files=new QHBoxLayout;auto *save=new QPushButton("Save placement…"),*open=new QPushButton("Load placement…"),*remove=new QPushButton("Remove reference");
  files->addWidget(save);files->addWidget(open);files->addStretch();files->addWidget(remove);layout->addLayout(files);
  auto *close=new QDialogButtonBox(QDialogButtonBox::Close);layout->addWidget(close);connect(close,&QDialogButtonBox::rejected,d,&QDialog::close);
  const auto savedPath=local_path(options_.data/"comparison-reference.json");
  auto operationActive=[this] {
    const auto phase=status_.value("phase",std::string{});
    return phase=="Running"||phase=="Planning"||phase=="Paused"||phase=="Pausing"||phase=="Finishing"||
      jog_command_||keyboard_step_command_;
  };
  auto refreshControls=[=] {
    const bool available=!state->busy&&!state->closing;
    const bool hasReference=!state->record.empty();
    const bool captureReady=plan_&&!loading_&&!generating_&&preview_revision_==status_.value("revision",0ull);
    capture->setEnabled(available&&captureReady);
    capture->setToolTip(captureReady ? "Capture the generated machine-space path before changing work zero" :
      "Open a G-code file and wait for its toolpath to finish generating");
    load->setEnabled(available&&!operationActive()&&!loading_&&!generating_);
    load->setToolTip(operationActive() ? "Finish or stop the active operation before generating a reference" :
      "Load another file at current work zero or its saved previous zero");
    open->setEnabled(available);
    for(auto *b:{save,remove,applyFlip})b->setEnabled(available&&hasReference);
    visible->setEnabled(available&&hasReference);opacity->setEnabled(available&&hasReference);
    flip->setEnabled(available&&hasReference);axis->setEnabled(available&&hasReference&&flip->isChecked());
    for(auto *n:pivot)n->setEnabled(available&&hasReference&&flip->isChecked());
  };
  auto busy=[=](bool value){state->busy=value;progress->setVisible(value);refreshControls();};
  auto publish=[=](bool persist) {
    try {
      if(state->record.empty()){path_->reference_record(Json::object());path_->reference_layer({});title->setText("No reference captured");refreshControls();return true;}
      auto geometry=reference_overlay::geometry(state->record);
      const auto &display=state->record.at("display");
      const auto source=QString::fromStdString(state->record.at("source").value("path",std::string("Reference")));
      const auto label=QString("Reference · %1%2").arg(QFileInfo(source).fileName(),display.at("flip").value("enabled",false)?" · intended flip":" · fixed placement");
      path_->reference_record(state->record);
      path_->reference_layer({geometry,QColor("#9CB3E0"),display.value("opacity",.65),display.value("visible",true),label});
      refreshControls();
      const auto &placement=state->record.at("placement");const auto f=placement.at("active_fixture").get<std::string>();
      const auto offset=placement.at("work_offsets").at(f).get<Vec3>();
      title->setText(QString("%1\nWork zero %2 in machine coordinates: X %3 · Y %4 · Z %5 mm\nCaptured %6 · fixed independently of current work zero")
        .arg(QFileInfo(source).fileName(),QString::fromStdString(f)).arg(offset[0],0,'f',3).arg(offset[1],0,'f',3).arg(offset[2],0,'f',3)
        .arg(QString::fromStdString(state->record.value("captured_utc",std::string{}))));
      if(persist){QString error;if(!write_record(savedPath,state->record,error)){
        notice->setText("Reference displayed; automatic placement save failed: "+error);return false;}}
      return true;
    }catch(const std::exception&e){notice->setText(QString::fromUtf8(e.what()));return false;}
  };
  auto fill=[=] {
    state->filling=true;
    const auto display=state->record.value("display",Json::object());const auto f=display.value("flip",Json::object());
    visible->setChecked(display.value("visible",true));opacity->setValue(qRound(display.value("opacity",.65)*100.));
    opacityText->setText(QString::number(opacity->value())+"%");flip->setChecked(f.value("enabled",false));
    axis->setCurrentIndex(f.value("axis",std::string("Y"))=="X"?0:1);
    const auto point=f.value("pivot_machine",Vec3{});for(int a=0;a<3;++a)pivot[a]->setValue(point[a]);
    state->filling=false;
  };
  connect(visible,&QCheckBox::toggled,d,[=](bool show){if(state->filling||state->record.empty())return;
    state->record["display"]["visible"]=show;publish(true);});
  connect(opacity,&QSlider::valueChanged,d,[=](int amount){opacityText->setText(QString::number(amount)+"%");
    if(state->filling||state->record.empty())return;state->record["display"]["opacity"]=amount/100.;publish(false);});
  connect(opacity,&QSlider::sliderReleased,d,[=]{if(!state->record.empty())publish(true);});
  connect(flip,&QCheckBox::toggled,d,[=]{refreshControls();});
  connect(applyFlip,&QPushButton::clicked,d,[=]{if(state->record.empty()){notice->setText("Capture or load a reference first.");return;}
    state->record["display"]["flip"]={{"enabled",flip->isChecked()},{"axis",axis->currentData().toString().toStdString()},
      {"pivot_machine",Vec3{pivot[0]->value(),pivot[1]->value(),pivot[2]->value()}}};
    if(publish(true))notice->setText("Display placement applied. No machine command was sent.");});
  auto remember=[=](const Json &record,bool replace) {
    try {
      const auto hash=record.at("source").at("sha256").get<std::string>();
      if(hash.size()!=64||hash.find_first_not_of("0123456789abcdef")!=std::string::npos)return;
      const auto file=local_path(options_.data/"reference-placements"/(hash+".json"));
      if(!replace&&QFile::exists(file))return;
      QDir().mkpath(QFileInfo(file).absolutePath());QString error;
      if(!write_record(file,record,error))notice->setText("Reference displayed; previous placement save failed: "+error);
    }catch(const std::exception&e){notice->setText(QString::fromUtf8(e.what()));}
  };
  connect(capture,&QPushButton::clicked,d,[=]{
    if(state->busy||!plan_||loading_||generating_||preview_revision_!=status_.value("revision",0ull)){
      notice->setText("Generate the current toolpath with the intended work zero first, then capture it before changing that zero.");return;}
    try{auto record=record_from_plan(*plan_,filename_,"captured generated toolpath");reference_overlay::geometry(record);
      state->record=std::move(record);remember(state->record,true);fill();if(publish(true))notice->setText("Reference captured and saved in machine space. You can now change work zero or load the next job.");
    }catch(const std::exception&e){notice->setText(QString::fromUtf8(e.what()));}
  });
  connect(load,&QPushButton::clicked,d,[=]{
    if(state->busy||operationActive()||loading_||generating_){
      notice->setText("Finish or stop the active operation before generating a reference.");return;}
    const auto filename=QFileDialog::getOpenFileName(d,"Load reference G-code",last_folder_,"G-code (*.nc *.tap *.gcode *.ngc);;All files (*)");if(filename.isEmpty())return;
    const auto signature=planner::config_signature(config_);const auto revision=status_.value("revision",0ull);
    auto config=config_;const auto start=status_.value("machine",Vec3{});
    auto cancel=state->cancel=std::make_shared<std::atomic<bool>>(false);const auto generation=++state->generation;
    auto *reader=new QFutureWatcher<ReferenceImport>(d);busy(true);notice->setText("Reading reference…");
    const auto root=options_.data;
    connect(reader,&QFutureWatcher<ReferenceImport>::finished,d,[=]{
      auto source=reader->result();reader->deleteLater();
      if(state->closing||generation!=state->generation)return;
      if(cancel->load()){busy(false);return;}
      if(!source.error.empty()){busy(false);notice->setText(QString::fromStdString(source.error));return;}
      const auto choice=choose_placement(d,source,config);
      if(choice<0){busy(false);return;}
      if(state->closing||cancel->load()||operationActive()||loading_||generating_||
         revision!=status_.value("revision",0ull)||signature!=planner::config_signature(config_)){
        busy(false);notice->setText("Current job or zero changed. Load the reference again.");return;}
      if(choice==1&&!source.previous_record.empty()){
        state->record=std::move(source.previous_record);busy(false);fill();
        if(publish(true))notice->setText("Reference loaded at its saved previous zero. Current work zero is unchanged.");return;
      }
      auto placedConfig=config;auto placedStart=start;std::string method="current work zero chosen by operator";
      if(choice==1){
        placedConfig=MachineConfig::from_json(source.previous_run.at("config"));
        placedStart=source.previous_run.at("original_start").get<Vec3>();
        method=source.previous_label;
      }
      planner::PlanOptions opts;opts.engine_path=options_.engine;opts.cache_directory=root/"reference-preview";
      opts.enforce_limits=false;opts.allow_limit_preview=true;opts.cancelled=[cancel]{return cancel->load();};
      auto *watcher=new QFutureWatcher<ReferenceResult>(d);
      notice->setText(choice==0?"Generating at current work zero…":"Generating at saved previous zero…");
      connect(watcher,&QFutureWatcher<ReferenceResult>::finished,d,[=]{auto result=watcher->result();watcher->deleteLater();
        if(state->closing||generation!=state->generation)return;busy(false);
        if(cancel->load())return;
        if(!result.error.empty()){notice->setText(QString::fromStdString(result.error));return;}
        if(operationActive()||revision!=status_.value("revision",0ull)||signature!=planner::config_signature(config_)){
          notice->setText("Current job or zero changed during generation. Load the reference again.");return;}
        state->record=std::move(result.record);remember(state->record,false);fill();
        if(publish(true))notice->setText(choice==0 ?
          "Reference placed at current zero and fixed here. Changing work zero later will not move it." :
          "Reference placed at saved previous zero. Current work zero is unchanged.");
      });
      watcher->setFuture(QtConcurrent::run([source=std::move(source.source),filename,placedConfig,placedStart,opts,method]{
        ReferenceResult result;try{
          const auto plan=planner::plan(source,placedConfig,placedStart,placedConfig.get_work_offset(),opts);
          result.record=record_from_plan(*plan,filename,method);
          result.record["placement"]["tool_length_mode"]=placedConfig.tool_length_mode;
          result.record["placement"]["effective_tool_lengths"]=placedConfig.effective_tool_lengths();
          reference_overlay::geometry(result.record);
        }catch(const std::exception&e){result.error=e.what();}return result;
      }));
    });
    reader->setFuture(QtConcurrent::run([filename,root]{return read_reference(filename,root);}));
  });
  connect(save,&QPushButton::clicked,d,[=]{if(state->record.empty()){notice->setText("Capture or load a reference first.");return;}
    auto filename=QFileDialog::getSaveFileName(d,"Save machine-space placement",savedPath,"Placement JSON (*.json)");if(filename.isEmpty())return;
    QString error;if(!write_record(filename,state->record,error))notice->setText("Save failed: "+error);else notice->setText("Saved placement and immutable reference geometry to "+filename);});
  connect(open,&QPushButton::clicked,d,[=]{
    auto filename=QFileDialog::getOpenFileName(d,"Load machine-space placement",savedPath,"Placement JSON (*.json)");if(filename.isEmpty())return;
    try{QFile file(filename);if(!file.open(QIODevice::ReadOnly)||file.size()>24*1024*1024)throw std::runtime_error("Cannot open placement or file exceeds 24 MiB.");
      auto record=Json::parse(file.readAll().toStdString());reference_overlay::geometry(record);
      state->record=std::move(record);fill();if(publish(true))notice->setText("Loaded saved machine placement. Current fixture offsets were not used.");
    }catch(const std::exception&e){notice->setText(QString::fromUtf8(e.what()));}
  });
  connect(remove,&QPushButton::clicked,d,[=]{state->record=Json::object();publish(false);
    notice->setText("Reference removed from this view. Saved placement files remain available to load again.");});
  connect(d,&QDialog::finished,[state]{state->closing=true;if(state->cancel)*state->cancel=true;});
  connect(d,&QObject::destroyed,[state]{if(state->cancel)*state->cancel=true;});
  auto *availability=new QTimer(d);availability->setInterval(250);
  connect(availability,&QTimer::timeout,d,[=]{
    // Only published state is inspected. Never poll the controller from this view.
    if(state->busy&&state->cancel&&!state->cancel->load()&&operationActive()){
      *state->cancel=true;notice->setText("Reference generation canceled because a machine operation started. The previous reference is unchanged.");}
    refreshControls();
  });
  fill();publish(false);refreshControls();availability->start();d->show();
}
} // namespace contour::ui
