#include <contour/ui.hpp>
#include <QBoxLayout>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSlider>
#include <QSpinBox>
#include <QTableWidget>
#include <QTabWidget>
#include <QUuid>
#include <QtConcurrent>
#include <algorithm>
#include <cmath>

namespace contour::ui {
using namespace domain;
namespace {
QDoubleSpinBox *coordinate(double value, double low=-100000., double high=100000.) {
  auto *n=new QDoubleSpinBox; n->setDecimals(3); n->setRange(low,high); n->setValue(value);
  n->setButtonSymbols(QAbstractSpinBox::NoButtons); n->setKeyboardTracking(false); return n;
}
std::string fresh_id() { return QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString(); }
std::shared_ptr<Geometry> preview_geometry(const std::vector<Vec3> &points) {
  auto result=std::make_shared<Geometry>();
  if(points.empty()) return result;
  result->minimum=result->maximum=points.front();
  // Preserve the exact complete bounds; decimation affects display only.
  const std::size_t stride=std::max<std::size_t>(1,(points.size()+39999)/40000);
  for(std::size_t i=0;i<points.size();++i) {
    for(int a=0;a<3;++a) { result->minimum[a]=std::min(result->minimum[a],points[i][a]);
      result->maximum[a]=std::max(result->maximum[a],points[i][a]); }
    if(i%stride==0 || i+1==points.size()) result->points.push_back(points[i]);
  }
  return result;
}
class ProjectWindow final : public QDialog {
public:
  using QDialog::QDialog;
  std::function<bool()> canClose;
  void reject() override { if(!canClose || canClose()) QDialog::reject(); }
};
struct OverlayResult { std::vector<PreviewLayer> layers; std::string error; };
}
void Console::project_dialog() {
  const auto phase=status_.value("phase",std::string{});
  if(phase=="Running"||phase=="Planning"||phase=="Paused"||phase=="Pausing"||phase=="Finishing"||jog_command_||keyboard_step_command_) {
    log("Finish or stop the active operation before opening a project",true); return;
  }
  release_jog();
  ProjectWindow d(this); d.setObjectName("projectDialog"); d.setWindowTitle("Guitar project"); d.resize(1050,680);
  auto draft=project_.value_or(projects::make_project());
  auto filename=project_file_;

  auto original=draft;
  auto *v=new QVBoxLayout(&d);
  auto *toolbar=new QHBoxLayout;
  auto *create=new QPushButton("New"), *open=new QPushButton("Open"), *save=new QPushButton("Save"), *saveAs=new QPushButton("Save as");
  for(auto *b:{create,open,save,saveAs}) toolbar->addWidget(b);
  auto *title=new QLineEdit(QString::fromStdString(draft.title)); title->setObjectName("projectTitle"); toolbar->addWidget(title,1);
  v->addLayout(toolbar);
  auto *location=new QLabel; location->setTextInteractionFlags(Qt::TextSelectableByMouse); v->addWidget(location);
  auto *tabs=new QTabWidget; v->addWidget(tabs,1);
  auto *queuePage=new QWidget; auto *queueLayout=new QVBoxLayout(queuePage);
  auto *queueNote=new QLabel("Operations stop between files. Load one operation, verify its setup, generate its toolpath, then explicitly press Cycle Start. No automatic advance.");
  queueNote->setWordWrap(true); queueLayout->addWidget(queueNote);
  auto *table=new QTableWidget(0,7); table->setObjectName("projectOperations");
  table->setHorizontalHeaderLabels({"Operation","Side / setup","Fixture","Tool","State","Source","Notes"});
  table->setSelectionBehavior(QAbstractItemView::SelectRows); table->setSelectionMode(QAbstractItemView::SingleSelection);
  table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  table->horizontalHeader()->setSectionResizeMode(0,QHeaderView::Stretch);
  table->horizontalHeader()->setSectionResizeMode(5,QHeaderView::Stretch);
  queueLayout->addWidget(table,1);
  auto *queueActions=new QHBoxLayout;
  auto *add=new QPushButton("Add G-code"), *edit=new QPushButton("Edit operation"), *remove=new QPushButton("Remove"),
       *up=new QPushButton("Move up"), *down=new QPushButton("Move down"), *load=new QPushButton("Review and load selected");
  auto *replaceSource=new QPushButton("Update source");
  replaceSource->setToolTip("Accept changed CAM output or choose a replacement path; retains operation history and requires review.");
  replaceSource->setObjectName("projectUpdateSource");
  load->setObjectName("projectLoadOperation");
  for(auto *b:{add,edit,replaceSource,remove,up,down,load}) queueActions->addWidget(b);
  queueLayout->addLayout(queueActions);
  auto *details=new QPlainTextEdit; details->setReadOnly(true); details->setMaximumHeight(110);
  queueLayout->addWidget(details); tabs->addTab(queuePage,"Operations");

  auto *setupPage=new QWidget; auto *setupLayout=new QVBoxLayout(setupPage);
  auto *stockForm=new QFormLayout;
  auto *width=coordinate(draft.stock.width,.001), *length=coordinate(draft.stock.length,.001), *thickness=coordinate(draft.stock.thickness,.001);
  auto *axis=new QComboBox; axis->addItems({"X axis (reverse Y and Z)","Y axis (reverse X and Z)"});
  auto *pivotX=coordinate(draft.flip.pivot[0]), *pivotY=coordinate(draft.flip.pivot[1]);
  stockForm->addRow("Stock width X · mm",width); stockForm->addRow("Stock length Y · mm",length); stockForm->addRow("Stock thickness · mm",thickness);
  stockForm->addRow("Physical 180° flip axis",axis); stockForm->addRow("Flip pivot X · mm",pivotX); stockForm->addRow("Flip pivot Y · mm",pivotY);
  setupLayout->addLayout(stockForm);
  auto *origins=new QTableWidget(0,5); origins->setHorizontalHeaderLabels({"Setup","Side","Origin X","Origin Y","Origin Z"});
  origins->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch); setupLayout->addWidget(origins);
  auto *setupNote=new QLabel("Origin is in the placed stock frame: top Z = 0, bottom Z = −thickness. The preview reflects Z about the stock mid-plane when flipped. These transforms never rewrite execution G-code.");
  setupNote->setWordWrap(true); setupLayout->addWidget(setupNote); tabs->addTab(setupPage,"Stock / sides");
  auto *referencePage=new QWidget; auto *referenceLayout=new QFormLayout(referencePage);
  auto *pins=new QPlainTextEdit; pins->setPlaceholderText("One locating pin per line: X Y Z (millimetres)");
  auto *centerline=new QPlainTextEdit; centerline->setMaximumHeight(90);
  referenceLayout->addRow("Locating pins · X Y Z",pins); referenceLayout->addRow("Centerline · two X Y Z points",centerline);
  auto *clamps=new QPlainTextEdit; clamps->setPlaceholderText("One clamp per line: title, min X, min Y, min Z, max X, max Y, max Z");
  referenceLayout->addRow("Clamp / fixture bounds",clamps); tabs->addTab(referencePage,"Pins / references");

  auto *previewPage=new QWidget; auto *previewLayout=new QVBoxLayout(previewPage);
  auto *previewNote=new QLabel("Front = teal · back = amber. Comparison starts each file at its selected fixture origin, in the first front setup's frame. Relative moves and G92 use that assumed start. Nonzero tool-length compensation is not supported in comparison overlays. Source hashes are checked before planning.");
  previewNote->setWordWrap(true); previewLayout->addWidget(previewNote);
  auto *previewControls=new QHBoxLayout;
  auto *front=new QComboBox, *back=new QComboBox;
  auto *frontVisible=new QCheckBox("Front"), *backVisible=new QCheckBox("Back"); frontVisible->setChecked(true); backVisible->setChecked(true);
  auto *opacity=new QSlider(Qt::Horizontal); opacity->setRange(10,100); opacity->setValue(55); opacity->setMaximumWidth(110);
  auto *generate=new QPushButton("Generate comparison"); generate->setObjectName("generateProjectOverlay");
  previewControls->addWidget(frontVisible); previewControls->addWidget(front,1); previewControls->addWidget(backVisible); previewControls->addWidget(back,1);
  previewControls->addWidget(new QLabel("Back opacity")); previewControls->addWidget(opacity); previewControls->addWidget(generate); previewLayout->addLayout(previewControls);
  auto *preview=new Toolpath; preview->setObjectName("projectOverlay"); previewLayout->addWidget(preview,1);
  tabs->addTab(previewPage,"Front / back preview");
  auto *notice=new QLabel; notice->setObjectName("projectNotice"); notice->setWordWrap(true); v->addWidget(notice);
  auto *close=new QDialogButtonBox(QDialogButtonBox::Close); v->addWidget(close); connect(close,&QDialogButtonBox::rejected,&d,&QDialog::reject);
  bool busy=false, dirty=false;
  auto setBusy=[&](bool value) {
    busy=value; tabs->setEnabled(!value); title->setEnabled(!value);
    for(auto *button:{create,open,save,saveAs})button->setEnabled(!value);
  };
  std::vector<PreviewLayer> previewLayers;
  auto invalidateComparison=[&] {
    if(previewLayers.empty())return;
    previewLayers.clear();preview->overlays({});
    notice->setText("Project or comparison selection changed; generate the comparison again.");
  };
  auto selected=[&] { return table->currentRow(); };
  auto parsePoints=[](const QString &text) {
    std::vector<Vec3> result;
    for(const auto &line:text.split('\n')) {
      if(line.trimmed().isEmpty()) continue;
      auto parts=line.trimmed().split(QRegularExpression("[ ,;\\t]+"),Qt::SkipEmptyParts);
      if(parts.size()!=3) throw std::runtime_error("Each reference point needs exactly X Y Z.");
      Vec3 p{}; for(int i=0;i<3;++i) { bool ok=false; p[i]=parts[i].toDouble(&ok);
        if(!ok || !std::isfinite(p[i])) throw std::runtime_error("Reference coordinates must be finite numbers."); }
      result.push_back(p);
    }
    return result;
  };
  auto collect=[&] {
    draft.title=title->text().trimmed().toStdString();
    draft.stock={width->value(),length->value(),thickness->value()};
    draft.flip={axis->currentIndex()==0 ? projects::FlipAxis::X:projects::FlipAxis::Y,{pivotX->value(),pivotY->value()}};
    for(int row=0;row<origins->rowCount();++row) {
      draft.setups[row].title=origins->item(row,0)->text().toStdString();
      for(int a=0;a<3;++a) { bool ok=false; auto value=origins->item(row,a+2)->text().toDouble(&ok);
        if(!ok||!std::isfinite(value)) throw std::runtime_error("Setup origins must be finite numbers."); draft.setups[row].reference_origin[a]=value; }
    }
    draft.locating_pins=parsePoints(pins->toPlainText()); auto points=parsePoints(centerline->toPlainText());
    if(points.size()!=2) throw std::runtime_error("Centerline needs exactly two reference points.");
    draft.centerline={points[0],points[1]}; draft.clamps=Json::array();
    for(const auto &line:clamps->toPlainText().split('\n')) if(!line.trimmed().isEmpty()) {
      auto parts=line.split(','); if(parts.size()!=7) throw std::runtime_error("Clamp rows need a title and six comma-separated coordinates.");
      Vec3 lo{},hi{}; for(int a=0;a<6;++a) { bool ok=false; const double n=parts[a+1].trimmed().toDouble(&ok);
        if(!ok||!std::isfinite(n)) throw std::runtime_error("Clamp bounds must be finite numbers."); (a<3?lo[a]:hi[a-3])=n; }
      draft.clamps.push_back({{"title",parts[0].trimmed().toStdString()},{"minimum",lo},{"maximum",hi}});
    }
    draft.validate();
  };
  auto populate=[&] {
    title->setText(QString::fromStdString(draft.title)); width->setValue(draft.stock.width); length->setValue(draft.stock.length); thickness->setValue(draft.stock.thickness);
    axis->setCurrentIndex(draft.flip.axis==projects::FlipAxis::X?0:1); pivotX->setValue(draft.flip.pivot[0]); pivotY->setValue(draft.flip.pivot[1]);
    origins->setRowCount(int(draft.setups.size()));
    for(int row=0;row<origins->rowCount();++row) {
      const auto &setup=draft.setups[row]; origins->setItem(row,0,new QTableWidgetItem(QString::fromStdString(setup.title)));
      auto *side=new QTableWidgetItem(setup.side==projects::Side::Front?"Front":"Back"); side->setFlags(side->flags()&~Qt::ItemIsEditable); origins->setItem(row,1,side);
      for(int a=0;a<3;++a) origins->setItem(row,a+2,new QTableWidgetItem(QString::number(setup.reference_origin[a],'f',3)));
    }
    auto textPoints=[](const auto &points) { QString text; for(const auto &p:points) text+=QString("%1 %2 %3\n").arg(p[0],0,'g',12).arg(p[1],0,'g',12).arg(p[2],0,'g',12); return text; };
    pins->setPlainText(textPoints(draft.locating_pins)); centerline->setPlainText(textPoints(draft.centerline));
    QString clampText; for(const auto &clamp:draft.clamps) { clampText+=QString::fromStdString(clamp.value("title",std::string{}));
      for(const char *key:{"minimum","maximum"}) for(double value:clamp.at(key).get<Vec3>()) clampText+=", "+QString::number(value,'g',12); clampText+='\n'; }
    clamps->setPlainText(clampText);
  };
  auto refresh=[&] {
    const int row=selected(); table->setRowCount(int(draft.operations.size())); front->clear(); back->clear();
    front->addItem("None",-1); back->addItem("None",-1);
    for(int i=0;i<table->rowCount();++i) {
      const auto &op=draft.operations[i]; auto setup=std::find_if(draft.setups.begin(),draft.setups.end(),[&](const auto &s){return s.id==op.setup_id;});
      const bool isFront=setup!=draft.setups.end()&&setup->side==projects::Side::Front;
      QStringList values{QString::fromStdString(op.title), setup==draft.setups.end()?"Missing":QString::fromStdString(setup->title),
        QString::fromStdString(op.fixture),QString::number(op.tool),QString::fromStdString(projects::status_name(op.status)),
        QString::fromStdString(op.source.path),QString::fromStdString(op.notes)};
      for(int c=0;c<values.size();++c) table->setItem(i,c,new QTableWidgetItem(values[c]));
      (isFront?front:back)->addItem(QString::fromStdString(op.title),i);
    }
    if(front->count()>1) front->setCurrentIndex(1); if(back->count()>1) back->setCurrentIndex(1);
    if(row>=0&&row<table->rowCount()) table->selectRow(row);
    location->setText(filename.empty()?"Unsaved project":QString::fromStdString(path_to_utf8(filename)));
  };
  auto saveProject=[&](bool choose)->bool {
    if(busy) return false;
    try {
      collect(); auto next=filename;
      if(choose||next.empty()) { auto chosen=QFileDialog::getSaveFileName(&d,"Save guitar project",filename.empty()?QString{}:QString::fromStdString(path_to_utf8(filename)),"Contour project (*.contourproject)");
        if(chosen.isEmpty()) return false; next=path_from_utf8(chosen.toStdString()); }
      // Rebase a temporary candidate: failed/cancelled Save As leaves the draft intact.
      auto candidate=draft;
      const bool relocated=next!=filename&&!filename.empty();
      if(relocated) for(auto &op:candidate.operations)
        op.source.path=path_to_utf8(projects::resolve_source(op.source,filename));
      auto reconciled=projects::reconcile_edit(original,std::move(candidate));
      projects::save_project(next,reconciled,next==filename?std::optional<std::uint64_t>(original.revision):std::nullopt);
      draft=original=reconciled; filename=next; project_=draft; project_file_=filename;
      dirty=false; refresh(); notice->setText(relocated
        ? "Saved at the new location. Source-path changes conservatively require operation review; prior recovery evidence is retained."
        : "Saved. Completion and recovery evidence remain attached to their operation."); return true;
    } catch(const std::exception &e) { notice->setText(e.what()); return false; }
  };
  auto discard=[&] { return !dirty || QMessageBox::question(&d,"Unsaved project","Discard unsaved project changes?")==QMessageBox::Yes; };
  connect(save,&QPushButton::clicked,&d,[&]{saveProject(false);}); connect(saveAs,&QPushButton::clicked,&d,[&]{saveProject(true);});
  connect(create,&QPushButton::clicked,&d,[&]{if(busy||!discard())return; draft=original=projects::make_project();filename.clear();populate();refresh();dirty=false;previewLayers.clear();preview->overlays({});});
  auto openProject=[&](const std::filesystem::path &path) {
    if(busy)return;
    setBusy(true);notice->setText("Reading project and verifying source identities...");
    struct Loaded {std::optional<projects::Project> value;std::string error;};
    auto *watcher=new QFutureWatcher<Loaded>(&d);
    connect(watcher,&QFutureWatcher<Loaded>::finished,&d,[&,watcher,path]{
      auto result=watcher->result();watcher->deleteLater();setBusy(false);
      if(!result.value){notice->setText(QString::fromStdString(result.error));return;}
      filename=path;draft=original=std::move(*result.value);populate();refresh();dirty=false;
      project_=draft;project_file_=filename;previewLayers.clear();preview->overlays({});notice->setText("Source identity check complete. Review operation state before loading.");
    });
    watcher->setFuture(QtConcurrent::run([path]{Loaded r;try{r.value=projects::load_project(path);}catch(const std::exception&e){r.error=e.what();}return r;}));
  };
  connect(open,&QPushButton::clicked,&d,[&]{
    if(busy||!discard()) return;
    auto path=QFileDialog::getOpenFileName(&d,"Open guitar project",{},"Contour project (*.contourproject);;All files (*)");
    if(!path.isEmpty())openProject(path_from_utf8(path.toStdString()));
  });
  connect(table,&QTableWidget::itemSelectionChanged,&d,[&]{const int i=selected();if(i<0||i>=int(draft.operations.size()))return;
    const auto &op=draft.operations[i]; details->setPlainText(QString::fromStdString("SHA-256: "+op.source.sha256+"\n"+op.review_reason+"\nRecovery evidence: "+op.recovery.dump()));});
  connect(add,&QPushButton::clicked,&d,[&]{
    if(busy || (filename.empty()&&!saveProject(false))) return;
    auto paths=QFileDialog::getOpenFileNames(&d,"Add project operations",last_folder_,"G-code (*.nc *.tap *.ngc *.gcode);;All files (*)");if(paths.empty())return;
    setBusy(true);notice->setText("Hashing selected source files…");
    struct Added {std::vector<projects::Operation> ops;std::string error;};
    auto *watcher=new QFutureWatcher<Added>(&d);
    connect(watcher,&QFutureWatcher<Added>::finished,&d,[&,watcher]{auto result=watcher->result();watcher->deleteLater();setBusy(false);
      if(!result.error.empty()){notice->setText(QString::fromStdString(result.error));return;}
      for(auto &op:result.ops){op.setup_id=draft.setups.front().id;draft.operations.push_back(std::move(op));}dirty=true;invalidateComparison();refresh();notice->setText("Files added. Edit each operation's side, fixture and tool before loading.");});
    watcher->setFuture(QtConcurrent::run([paths,filename]{Added r;try{for(const auto &path:paths){projects::Operation op;op.id=fresh_id();op.title=QFileInfo(path).completeBaseName().toStdString();op.source=projects::identify_source(path_from_utf8(path.toStdString()),filename);r.ops.push_back(std::move(op));}}catch(const std::exception&e){r.error=e.what();}return r;}));
  });
  connect(edit,&QPushButton::clicked,&d,[&]{
    const int i=selected();if(busy||i<0)return;auto op=draft.operations[i];QDialog editor(&d);editor.setWindowTitle("Operation setup");auto *layout=new QVBoxLayout(&editor);auto *f=new QFormLayout;
    auto *name=new QLineEdit(QString::fromStdString(op.title));auto *setup=new QComboBox;for(const auto&s:draft.setups)setup->addItem(QString::fromStdString(s.title),QString::fromStdString(s.id));setup->setCurrentIndex(setup->findData(QString::fromStdString(op.setup_id)));
    auto *fixture=new QComboBox;for(const auto*s:Fixtures)fixture->addItem(s);fixture->setCurrentText(QString::fromStdString(op.fixture));auto *tool=new QSpinBox;tool->setRange(0,999);tool->setValue(op.tool);
    auto *description=new QLineEdit(QString::fromStdString(op.tool_description));auto *notes=new QPlainTextEdit(QString::fromStdString(op.notes));
    f->addRow("Title",name);f->addRow("Side / setup",setup);f->addRow("Work fixture",fixture);f->addRow("Tool number",tool);f->addRow("Cutter",description);f->addRow("Notes",notes);layout->addLayout(f);
    auto *buttons=new QDialogButtonBox(QDialogButtonBox::Save|QDialogButtonBox::Cancel);layout->addWidget(buttons);connect(buttons,&QDialogButtonBox::accepted,&editor,&QDialog::accept);connect(buttons,&QDialogButtonBox::rejected,&editor,&QDialog::reject);
    if(editor.exec()==QDialog::Accepted){op.title=name->text().toStdString();op.setup_id=setup->currentData().toString().toStdString();op.fixture=fixture->currentText().toStdString();op.tool=tool->value();op.tool_description=description->text().toStdString();op.notes=notes->toPlainText().toStdString();draft.operations[i]=std::move(op);dirty=true;invalidateComparison();refresh();}
  });
  connect(remove,&QPushButton::clicked,&d,[&]{const int i=selected();if(!busy&&i>=0&&QMessageBox::question(&d,"Remove operation","Remove this operation and its project evidence? The source file is preserved.")==QMessageBox::Yes){draft.operations.erase(draft.operations.begin()+i);dirty=true;invalidateComparison();refresh();}});
  connect(replaceSource,&QPushButton::clicked,&d,[&] {
    const int index=selected(); if(busy||index<0)return;
    if(filename.empty()&&!saveProject(false))return;
    const auto before=draft.operations[index];
    const auto path=QFileDialog::getOpenFileName(&d,"Replace or accept updated CAM source",
      QString::fromStdString(path_to_utf8(projects::resolve_source(before.source,filename))),
      "G-code (*.nc *.tap *.ngc *.gcode);;All files (*)");
    if(path.isEmpty())return;
    struct Updated {std::optional<projects::SourceIdentity> source;std::string error;};
    setBusy(true);notice->setText("Checking replacement source identity…");
    auto *watcher=new QFutureWatcher<Updated>(&d);
    connect(watcher,&QFutureWatcher<Updated>::finished,&d,[&,watcher,before] {
      auto result=watcher->result();watcher->deleteLater();setBusy(false);
      if(!result.source){notice->setText(QString::fromStdString(result.error));return;}
      auto operation=std::find_if(draft.operations.begin(),draft.operations.end(),[&](const auto &op){return op.id==before.id;});
      if(operation==draft.operations.end()){notice->setText("Operation changed while reading the replacement; review it again.");return;}
      const auto &source=*result.source;
      if(source.path==before.source.path&&source.sha256==before.source.sha256&&source.bytes==before.source.bytes){notice->setText("Source identity is unchanged.");return;}
      const auto review=QString("Operation: %1\nOld source: %2\nOld SHA-256: %3\n\nNew source: %4\nNew SHA-256: %5\n\n"
        "Accept this source and save the project edits? Existing recovery evidence is retained. Affected completion/restart assumptions and later operations require review.")
        .arg(QString::fromStdString(before.title),QString::fromStdString(before.source.path),QString::fromStdString(before.source.sha256),
             QString::fromStdString(source.path),QString::fromStdString(source.sha256));
      if(QMessageBox::question(&d,"Review updated source",review)!=QMessageBox::Yes)return;
      operation->source=source;dirty=true;invalidateComparison();
      if(saveProject(false))notice->setText("Source updated. Prior operation evidence is retained; review setup before running.");
    });
    watcher->setFuture(QtConcurrent::run([path,filename]{Updated r;try{r.source=projects::identify_source(path_from_utf8(path.toStdString()),filename);}catch(const std::exception&e){r.error=e.what();}return r;}));
  });
  auto move=[&](int delta){int i=selected(),j=i+delta;if(busy||i<0||j<0||j>=int(draft.operations.size()))return;std::swap(draft.operations[i],draft.operations[j]);dirty=true;invalidateComparison();refresh();table->selectRow(j);};
  connect(up,&QPushButton::clicked,&d,[&]{move(-1);});connect(down,&QPushButton::clicked,&d,[&]{move(1);});
  connect(load,&QPushButton::clicked,&d,[&] {
    const int index=selected();
    if(busy || index<0) return;
    const Json reviewedContext={{"config_signature",planner::config_signature(config_)},
      {"fixture",config_.active_fixture},{"tool",draft.operations[index].tool},
      {"air_run",status_.value("air_run",true)},{"physical",status_.value("physical",false)},
      {"reference",status_.value("reference",Json())}};
    const auto previousContext=draft.operations[index].context;
    auto previousSetup=previousContext,currentSetup=reviewedContext;
    for(const auto *key:{"physical","air_run"}){previousSetup.erase(key);currentSetup.erase(key);}
    const bool modeChanged=previousContext.contains("physical")&&previousContext.contains("air_run")&&
      previousContext.at("physical").is_boolean()&&previousContext.at("air_run").is_boolean()&&
      previousSetup==currentSetup&&previousContext!=reviewedContext;
    if(draft.operations[index].status==projects::OperationStatus::Complete&&!modeChanged) {
      notice->setText("This operation is complete. Add a new operation to repeat it; its historical setup and evidence are preserved.");
      return;
    }
    const auto phase=status_.value("phase",std::string{});
    if(phase=="Running"||phase=="Planning"||phase=="Paused"||phase=="Pausing"||phase=="Finishing"||jog_command_||keyboard_step_command_) {
      notice->setText("Finish or stop the active operation before loading a project file."); return;
    }
    if(!status_.contains("reference")) {
      notice->setText("Wait for a current service snapshot before reviewing setup."); return;
    }
    if(!saveProject(false)) return;
    auto operation=draft.operations[index];
    if(operation.fixture!=config_.active_fixture) {
      notice->setText("Select "+QString::fromStdString(operation.fixture)+" on the console and verify its work zero before loading this operation.");
      return;
    }
    auto modeLabel=[](const Json &context){return QString(context.value("physical",false)?"Physical controller":"Simulation")+
      (context.value("air_run",true)?" / Air run ON (spindle inhibited)":" / Air run OFF");};
    const QString modeReview=modeChanged ? "\n\nExecution mode changes from "+modeLabel(previousContext)+" to "+modeLabel(reviewedContext)+
      ". Prior completion will require review in the new mode, and earlier operations must complete in that same mode." : QString{};
    if(QMessageBox::question(&d,"Review operation",
        "Verify stock side, locating pins, clamps, fixture and installed cutter for:\n"+
        QString::fromStdString(operation.title)+
        modeReview+
        "\n\nBind this operation to the current machine settings, work fixture, tool, Air run state and machine reference, then load it for preview? This does not start motion.")!=QMessageBox::Yes) return;
    const Json currentContext={{"config_signature",planner::config_signature(config_)},
      {"fixture",config_.active_fixture},{"tool",operation.tool},
      {"air_run",status_.value("air_run",true)},{"physical",status_.value("physical",false)},
      {"reference",status_.at("reference")}};
    if(currentContext!=reviewedContext){notice->setText("The setup changed during review. Review and load the operation again.");return;}
    draft.operations[index].context=reviewedContext;
    if(!saveProject(false)) return;
    operation=draft.operations[index];
    const auto reviewedRevision=draft.revision;
    const auto reviewedFingerprint=projects::operation_fingerprint(draft,index);
    setBusy(true);
    auto *watcher=new QFutureWatcher<std::string>(&d);
    notice->setText("Checking original source identity...");
    connect(watcher,&QFutureWatcher<std::string>::finished,&d,
      [&,watcher,operation,reviewedRevision,reviewedFingerprint] {
        const auto error=watcher->result(); watcher->deleteLater(); setBusy(false);
        if(!error.empty()) {notice->setText(QString::fromStdString(error));return;}
        project_=draft; project_file_=filename;
        load_file(QString::fromStdString(path_to_utf8(projects::resolve_source(operation.source,filename))),
                  operation.id,reviewedRevision,reviewedFingerprint);
        d.accept();
      });
    watcher->setFuture(QtConcurrent::run([operation,filename] {
      return projects::source_blocker(operation.source,filename);
    }));
  });
  auto applyLayers=[&]{auto layers=previewLayers;for(auto &layer:layers){if(layer.title=="Front"){layer.visible=frontVisible->isChecked();}else if(layer.title=="Back"){layer.visible=backVisible->isChecked();layer.opacity=opacity->value()/100.;}}preview->overlays(std::move(layers));};
  connect(front,&QComboBox::currentIndexChanged,&d,invalidateComparison);
  connect(back,&QComboBox::currentIndexChanged,&d,invalidateComparison);
  connect(frontVisible,&QCheckBox::toggled,&d,applyLayers);connect(backVisible,&QCheckBox::toggled,&d,applyLayers);connect(opacity,&QSlider::valueChanged,&d,applyLayers);
  connect(generate,&QPushButton::clicked,&d,[&]{
    if(busy)return;try{collect();}catch(const std::exception&e){notice->setText(e.what());return;}
    if(filename.empty()){notice->setText("Save the project before generating a comparison.");return;}
    if(cancel_overlay_)*cancel_overlay_=true;auto cancel=cancel_overlay_=std::make_shared<std::atomic<bool>>(false);
    auto model=draft;auto machine=config_;const int fi=front->currentData().toInt(),bi=back->currentData().toInt();
    planner::PlanOptions options;options.engine_path=options_.engine;options.cache_directory=options_.data/"project-preview";options.enforce_limits=false;options.allow_limit_preview=true;options.cancelled=[cancel]{return cancel->load();};
    setBusy(true);generate->setEnabled(false);notice->setText("Planning independent comparison previews…");auto *watcher=new QFutureWatcher<OverlayResult>(&d);
    connect(watcher,&QFutureWatcher<OverlayResult>::finished,&d,[&,watcher]{auto result=watcher->result();watcher->deleteLater();setBusy(false);generate->setEnabled(true);if(!result.error.empty()){notice->setText(QString::fromStdString(result.error));return;}previewLayers=std::move(result.layers);applyLayers();preview->view(0,90);notice->setText("Comparison generated. Decimated display geometry only; these overlays cannot be executed.");});
    watcher->setFuture(QtConcurrent::run([model,machine,options,filename,fi,bi]()mutable{OverlayResult r;try{
      const auto destination=std::find_if(model.setups.begin(),model.setups.end(),[](const auto&s){return s.side==projects::Side::Front;});if(destination==model.setups.end())throw std::runtime_error("A front setup is required for comparison.");
      for(int index:{fi,bi})if(index>=0){const auto &op=model.operations.at(index);auto reason=projects::source_blocker(op.source,filename);if(!reason.empty())throw std::runtime_error(reason);
        const auto setup=std::find_if(model.setups.begin(),model.setups.end(),[&](const auto&s){return s.id==op.setup_id;});if(setup==model.setups.end())throw std::runtime_error("Missing operation setup");
        auto cfg=machine;cfg.active_fixture=op.fixture;const auto offset=cfg.get_work_offset();QFile sourceFile(QString::fromStdString(path_to_utf8(projects::resolve_source(op.source,filename))));
        if(!sourceFile.open(QIODevice::ReadOnly)||sourceFile.size()>32*1024*1024)throw std::runtime_error("Cannot open comparison source or it exceeds 32 MiB");
        auto source=sourceFile.readAll().toStdString();if(sha256(source)!=op.source.sha256)throw std::runtime_error("Comparison source changed while reading");
        auto plan=planner::plan(source,cfg,offset,offset,options);
        for(const auto &state:plan->parser_states) if(state.contains("tool_length"))
          for(const auto &length:state.at("tool_length")) if(length.get<double>()!=0.)
            throw std::runtime_error("Comparison cannot show the cutter tip with nonzero tool-length compensation. Use the main execution preview for this program.");
        std::vector<Vec3> points;points.reserve(plan->points.size());
        for(const auto &p:plan->points) {
          auto local=p;for(int a=0;a<3;++a)local[a]-=offset[a];
          points.push_back(projects::overlay_point(local,*setup,*destination,model.stock,model.flip));
        }
        const bool front=setup->side==projects::Side::Front;r.layers.push_back({preview_geometry(points),QColor(front?"#5ED2CC":"#F2B46F"),front?1.:.55,true,front?"Front":"Back"});}
      auto relative=[&](Vec3 p){for(int a=0;a<3;++a)p[a]-=destination->reference_origin[a];return p;};
      auto reference=[&](std::vector<Vec3> points,const QString &title){for(auto &p:points)p=relative(p);r.layers.push_back({preview_geometry(points),QColor("#CFD8DE"),.65,true,title});};
      auto box=[&](const Vec3 &lo,const Vec3 &hi,const QString &title) {
        reference({lo,{hi[0],lo[1],lo[2]},{hi[0],hi[1],lo[2]},{lo[0],hi[1],lo[2]},lo,
                   {lo[0],lo[1],hi[2]},{hi[0],lo[1],hi[2]},hi,{lo[0],hi[1],hi[2]},
                   {lo[0],lo[1],hi[2]}},title);
        for(const auto &corner:std::array<std::array<double,2>,3>{{{hi[0],lo[1]},{hi[0],hi[1]},{lo[0],hi[1]}}})
          reference({{corner[0],corner[1],lo[2]},{corner[0],corner[1],hi[2]}},"");
      };
      const double x=model.stock.width,y=model.stock.length,z=-model.stock.thickness;
      box({0,0,z},{x,y,0},"Stock / reference");
      if(model.flip.axis==projects::FlipAxis::X)
        reference({{0,model.flip.pivot[1],z/2},{x,model.flip.pivot[1],z/2}},"Flip axis");
      else reference({{model.flip.pivot[0],0,z/2},{model.flip.pivot[0],y,z/2}},"Flip axis");
      reference({model.centerline[0],model.centerline[1]},"");
      for(const auto&p:model.locating_pins){reference({{p[0]-2,p[1],p[2]},{p[0]+2,p[1],p[2]}},"");reference({{p[0],p[1]-2,p[2]},{p[0],p[1]+2,p[2]}},"");}
      bool firstClamp=true;
      for(const auto &clamp:model.clamps) {
        box(clamp.at("minimum").get<Vec3>(),clamp.at("maximum").get<Vec3>(),
            firstClamp?"Clamps / fixtures":"");
        firstClamp=false;
      }
    }catch(const std::exception&e){r.error=e.what();}return r;}));
  });
  populate();refresh();
  connect(title,&QLineEdit::textEdited,&d,[&]{dirty=true;invalidateComparison();});
  for(auto *n:{width,length,thickness,pivotX,pivotY})connect(n,&QDoubleSpinBox::valueChanged,&d,[&]{dirty=true;invalidateComparison();});
  connect(axis,&QComboBox::activated,&d,[&]{dirty=true;invalidateComparison();});connect(origins,&QTableWidget::itemChanged,&d,[&]{dirty=true;invalidateComparison();});
  for(auto *text:{pins,centerline,clamps})connect(text,&QPlainTextEdit::textChanged,&d,[&]{dirty=true;invalidateComparison();});
  d.canClose=discard;
  if(!filename.empty())openProject(filename);
  d.exec();if(cancel_overlay_)*cancel_overlay_=true;
}
} // namespace contour::ui
