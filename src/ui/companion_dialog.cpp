#include <contour/ui.hpp>
#include <contour/companion/host.hpp>
#include <contour/ui/console_keys.hpp>
#include <contour/platform/names.hpp>
#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QDialog>
#include <QFileInfo>
#include <QFile>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QNetworkInterface>
#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QUrl>
#include <cmath>

namespace contour::ui {
domain::Json Console::companion_display(){
  using domain::Json;
  Json lines=Json::array();auto current=status_.value("line",1u);
  const bool complete=display_complete_ && displayed_operation_==status_.value("operation",0ull);
  if(complete)current=status_.value("progress",Json::object()).value("confirmed_complete_line",current);
  const auto begin=std::max(0,int(current)-6);
  const auto end=std::min(code_->lines.size(),qsizetype(begin+15));
  for(auto i=begin;i<end;++i)lines.push_back({{"number",i+1},{"text",code_->lines[i].left(200).toStdString()}});
  auto geometry=path_->program_geometry();
  if(geometry!=companion_geometry_){
    companion_geometry_=geometry;companion_points_=Json::array();++companion_geometry_version_;
    if(geometry && !geometry->points.empty()){
      auto stride=std::max(size_t(1),(geometry->points.size()+999)/1000);
      for(size_t i=0;i<geometry->points.size();i+=stride){
        auto p=geometry->points[i];for(auto &v:p)v=std::round(v*1000)/1000;
        companion_points_.push_back(p);
      }
    }
  }
  return {{"filename",QFileInfo(filename_).fileName().toStdString()},
          {"stale",telemetry_stale_ || !telemetry_age_.isValid() || telemetry_age_.elapsed()>1000},
          {"lines",lines},{"line",current},{"total_lines",code_->lines.size()},
          {"complete",complete || status_.value("run_timing",Json::object()).value("complete",false)},
          {"geometry_version",std::to_string(companion_geometry_version_)},{"geometry",companion_points_}};
}
void Console::companion_dialog(){
  release_jog();
  if(!companion_){
    companion_=std::make_unique<companion::Host>(client_,[this]()->const domain::Json&{return status_;},
        [this]{return companion_display();},this);
    connect(companion_.get(),&companion::Host::changed,this,[this]{
      companion_button_->setProperty("state",companion_->enabled()?"on":"off");
      companion_button_->setChecked(companion_->enabled());
      companion_button_->setToolTip(companion_->enabled()?"iPad companion enabled":"iPad companion off");
      companion_button_->update();
    });
  }
  companion_button_->setChecked(companion_->enabled());
  QDialog d(this);d.setWindowTitle("iPad companion");d.setObjectName("companionDialog");d.setMinimumWidth(580);
  auto *box=new QVBoxLayout(&d);box->setSpacing(12);
  auto *intro=new QLabel("Monitor the current job, step jog and run the saved probe sequence.\n"
      "iPad Reset only stops and disables. Enable motion and start G-code on this PC.");
  intro->setWordWrap(true);box->addWidget(intro);
  auto *address=new QComboBox;address->setObjectName("companionAddress");
  for(const auto &iface:QNetworkInterface::allInterfaces()){
    if(!(iface.flags()&QNetworkInterface::IsUp) || iface.flags()&QNetworkInterface::IsLoopBack)continue;
    for(const auto &entry:iface.addressEntries())if(entry.ip().protocol()==QAbstractSocket::IPv4Protocol){
      address->addItem(iface.humanReadableName()+" · "+entry.ip().toString(),entry.ip().toString());
    }
  }
  address->addItem("This PC only · offline check","127.0.0.1");
  box->addWidget(new QLabel("PC network address · use the network shared with your iPad"));box->addWidget(address);
  auto *toggle=new QPushButton;toggle->setObjectName("enableCompanion");toggle->setCheckable(true);toggle->setMinimumHeight(44);box->addWidget(toggle);
  auto *status=new QLabel;status->setObjectName("companionStatus");status->setWordWrap(true);
  status->setTextFormat(Qt::PlainText);status->setTextInteractionFlags(Qt::TextSelectableByMouse);
  status->setMinimumHeight(status->fontMetrics().lineSpacing()*3+4);box->addWidget(status);
  auto *url=new QLineEdit;url->setObjectName("companionLink");url->setReadOnly(true);box->addWidget(url);
  auto *certificate=new QPushButton("Export public pairing certificate…");
  auto *trusted=new QPushButton("Certificate installed and trusted on my iPad");trusted->setObjectName("stateToggle");trusted->setCheckable(true);box->addWidget(trusted);
  auto *copy=new QPushButton("Copy iPad link");auto *pairingActions=new QHBoxLayout;
  pairingActions->addWidget(certificate);pairingActions->addWidget(copy);box->addLayout(pairingActions);
  auto *help=new QLabel("First pairing: export the public certificate and transfer it through your own "
      "iCloud Drive or a cable. Install it on the iPad, then enable trust in Settings → General → About → "
      "Certificate Trust Settings.\n"
      "Compare all SHA-256 bytes shown above. If they match, acknowledge trust and open the private link. "
      "Never bypass a certificate warning or mismatch.\n\n"
      "One iPad at a time. Keep Safari visible during probing; lost contact requests a probe stop. "
      "PC-started G-code continues independently. Keep the physical E-stop within reach.");
  help->setWordWrap(true);box->addWidget(help);
  auto *close=new QPushButton("Close");box->addWidget(close);connect(close,&QPushButton::clicked,&d,&QDialog::accept);
  auto update=[&]{toggle->setChecked(companion_->enabled());toggle->setText(companion_->enabled()?"Disable companion":"Enable companion");
    address->setEnabled(!companion_->enabled());status->setText(companion_->detail());
    auto ready=!companion_->link().isEmpty();certificate->setEnabled(ready);trusted->setEnabled(ready);
    url->setText(ready&&trusted->isChecked()?companion_->link():"Complete certificate pairing before opening the private link");copy->setEnabled(ready&&trusted->isChecked());
    box->activate();const auto height=box->totalHeightForWidth(d.width());
    if(height>0)d.resize(d.width(),height);};
  connect(companion_.get(),&companion::Host::changed,&d,update);
  connect(toggle,&QPushButton::clicked,&d,[&]{
    trusted->setChecked(false); // a restarted listener/address needs its own pairing review
    try{
      if(companion_->enabled())companion_->stop();
      else companion_->start(QCoreApplication::applicationDirPath()+"/"+platform::executable_file_name("ContourCompanion"),resources_,
               QString::fromStdWString(options_.data.wstring()),address->currentData().toString());
    }catch(const std::exception &e){update();status->setText(e.what());return;}
    update();
  });
  connect(trusted,&QPushButton::toggled,&d,[&]{update();});
  connect(certificate,&QPushButton::clicked,&d,[&]{
    const auto ip=QUrl(companion_->link()).host();
    const auto source=QString::fromStdWString(options_.data.wstring())+"/companion/https-"+ip+".cer";
    auto destination=QFileDialog::getSaveFileName(&d,"Save public pairing certificate","ContourCNC-Companion.cer","Certificate (*.cer)");
    if(destination.isEmpty())return;
    if(QFileInfo::exists(destination)){status->setText("Choose a new filename; the existing certificate was not replaced.");return;}
    if(!QFile::copy(source,destination))status->setText("Could not export the certificate. Check the destination folder.");
  });
  connect(copy,&QPushButton::clicked,&d,[&]{QApplication::clipboard()->setText(companion_->link());});
  update();keys::make_launch_buttons(&d);d.exec();
}
}
