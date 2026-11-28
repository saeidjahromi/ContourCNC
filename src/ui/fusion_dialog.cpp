#include <contour/ui.hpp>
#include <contour/fusion.hpp>
#include <contour/ui/console_keys.hpp>
#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSaveFile>
#include <QVBoxLayout>

namespace contour::ui {
bool Console::fusion_load_ready() const {
  const auto phase=status_.value("phase",std::string{});
  const bool idle=phase=="Ready" || phase=="Disconnected" || phase=="Connected" ||
                  phase=="Prepared" || phase=="Stopped" || phase=="Fault";
  // File admission only. This does not send a command or read the controller.
  // A disabled machine plus acknowledged UI transitions excludes a queued Start/Reset race.
  const auto latest=client_.state();
  const auto toolchange=status_.value("toolchange",domain::Json::object());
  return idle && !status_.value("armed",false) && !latest.value("armed",false) &&
    !spindle_pending_ && status_.value("spindle_rpm",0.)==0. && fusion_pending_commands_.empty() &&
    status_.value("snapshot_revision",0ull)>=fusion_after_revision_ &&
    latest.value("operation",0ull)==status_.value("operation",0ull) &&
    !closing_ && !loading_ && !generating_ && !jog_command_ && !keyboard_step_command_ &&
    !telemetry_stale_ &&
    !(toolchange.is_object() && toolchange.value("active",false));
}
QJsonObject Console::receive_fusion(const QString &id) {
  if(!status_.contains("phase"))
    return {{"ok",false},{"retry",true},{"message","ContourCNC is starting; transfer is saved."}};
  const auto data=QString::fromStdWString(options_.data.wstring());
  const auto job=fusion::read_job(data,id);
  const auto receipt=QDir(data).filePath("fusion-inbox/"+id+"/received.json");
  if(QFile::exists(receipt))return {{"ok",true},{"message","Already received. File > From Fusion retains this exact transfer."}};
  QSaveFile f(receipt);const QByteArray body="{\"received\":true}\n";
  if(!f.open(QIODevice::WriteOnly)||f.write(body)!=body.size()||!f.commit())throw std::runtime_error("Cannot save Fusion transfer receipt");
  const bool load=fusion_load_ready() && !QApplication::activeModalWidget();
  log("From Fusion: "+job.document+" · "+job.program+(load?" · opening":" · waiting in File > From Fusion"));
  if(load)load_file(job.file,{},0,{}, {},{},job.hash);
  return {{"ok",true},{"message",load?
      "Received by ContourCNC. Opening and checking G-code; review the toolpath on the PC before Cycle Start.":
      "Saved in ContourCNC: File > From Fusion. The current job stays loaded; open this transfer when ready."}};
}
void Console::fusion_dialog() {
  release_jog();QDialog d(this);d.setWindowTitle("From Fusion");d.setObjectName("fusionDialog");d.resize(650,470);
  auto *layout=new QVBoxLayout(&d);
  auto *intro=new QLabel("Saved Fusion transfers stay here after closing either app. Disable motion with Reset before loading a transfer. Loading uses your current work offsets; it never starts a cycle.",&d);
  intro->setWordWrap(true);layout->addWidget(intro);
  auto *list=new QListWidget(&d);list->setObjectName("fusionJobs");layout->addWidget(list,1);
  auto *details=new QLabel(&d);details->setObjectName("fusionDetails");details->setWordWrap(true);details->setTextFormat(Qt::PlainText);layout->addWidget(details);
  auto *buttons=new QDialogButtonBox(QDialogButtonBox::Close,&d);
  auto *load=buttons->addButton("Load G-code",QDialogButtonBox::ActionRole);load->setObjectName("loadFusionJob");
  auto *refresh=buttons->addButton("Refresh",QDialogButtonBox::ActionRole);
  layout->addWidget(buttons);connect(buttons,&QDialogButtonBox::rejected,&d,&QDialog::reject);
  const auto data=QString::fromStdWString(options_.data.wstring());
  auto fill=[&]{list->clear();for(const auto &id:fusion::jobs(data))try {
      auto job=fusion::read_job(data,id);auto *item=new QListWidgetItem(job.document+" · "+job.program+"\n"+job.created,list);item->setData(Qt::UserRole,id);
    }catch(...){} if(list->count())list->setCurrentRow(0);else details->setText("No Fusion transfers yet.");};
  connect(refresh,&QPushButton::clicked,&d,fill);
  connect(list,&QListWidget::currentRowChanged,&d,[&]{
    if(!list->currentItem())return;
    try {auto job=fusion::read_job(data,list->currentItem()->data(Qt::UserRole).toString());
      QString text="Post: "+job.post+"\nFile: "+QFileInfo(job.file).fileName();
      int shown=0;const auto setups=job.metadata.value("setups").toArray();
      for(const auto &v:setups){if(shown++==3){text+="\nAdditional setup details are saved with the file.";break;}
        auto s=v.toObject();text+="\n"+s.value("name").toString().left(80)+": "+s.value("stock_summary").toString().left(160);}
      text+="\nStock and tool metadata are retained for a future solid preview. The current view shows the toolpath.";details->setText(text);
    }catch(const std::exception&e){details->setText(QString::fromUtf8(e.what()));}
  });
  connect(load,&QPushButton::clicked,&d,[&]{
    if(!fusion_load_ready() || !list->currentItem())return;
    try{auto job=fusion::read_job(data,list->currentItem()->data(Qt::UserRole).toString());load_file(job.file,{},0,{}, {},{},job.hash);d.accept();}
    catch(const std::exception&e){details->setText(QString::fromUtf8(e.what()));}
  });
  QTimer state;state.setInterval(200);connect(&state,&QTimer::timeout,&d,[&]{load->setEnabled(fusion_load_ready()&&list->currentItem());
    load->setToolTip(fusion_load_ready()?"Load and generate toolpath":"Stop the current operation and disable motion with Reset before loading");});
  state.start();fill();load->setEnabled(fusion_load_ready()&&list->currentItem());keys::make_launch_buttons(&d);d.exec();
}
}
