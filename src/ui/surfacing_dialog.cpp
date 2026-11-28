#include <contour/ui.hpp>
#include <contour/surfacing.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QBoxLayout>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStyle>
#include <QTabWidget>
#include <QWheelEvent>
#include <QtConcurrent>
#include <cmath>

namespace contour::ui {
using namespace domain;
namespace {
class SurfaceNumber final : public QDoubleSpinBox {
public:
  SurfaceNumber(const char *name,double low,double high,int decimals,double value) {
    setObjectName(name);setRange(low,high);setDecimals(decimals);setValue(value);
    setFixedWidth(112);setAlignment(Qt::AlignLeft);setKeyboardTracking(false);
    setButtonSymbols(QAbstractSpinBox::NoButtons);setSingleStep(decimals? .1 : 100.);
  }
protected:
  void wheelEvent(QWheelEvent *event) override { event->ignore(); }
};
class SurfaceView final : public QWidget {
public:
  std::vector<surfacing::Point> corners;
  std::optional<surfacing::Geometry> shape;
  double diameter{};
  SurfaceView() { setObjectName("surfacePreview");setMinimumSize(300,260); }
protected:
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
    const bool light=qApp->property("contourLightTheme").toBool();
    p.fillRect(rect(),light?QColor("#F9FBFC"):QColor("#17242A"));
    const QColor ink=light?QColor("#294D60"):QColor("#B9D5DC");p.setPen(ink);
    if(corners.empty()) {
      p.drawText(rect().adjusted(24,24,-24,-24),Qt::AlignCenter|Qt::TextWordWrap,
        "Record the stock corners.\nThe area and cutter coverage appear here.");return;
    }
    double x0=1e20,y0=1e20,x1=-1e20,y1=-1e20;
    auto include=[&](surfacing::Point v,double r=0.) {x0=std::min(x0,v[0]-r);y0=std::min(y0,v[1]-r);x1=std::max(x1,v[0]+r);y1=std::max(y1,v[1]+r);};
    for(auto v:corners)include(v);
    if(shape)for(auto v:shape->passes)include(v,diameter/2.);
    const double scale=std::min((width()-72.)/std::max(1.,x1-x0),(height()-90.)/std::max(1.,y1-y0));
    const auto origin=QPointF(width()/2.,height()/2.);
    auto map=[&](surfacing::Point v){return origin+QPointF((v[0]-(x0+x1)/2.)*scale,-(v[1]-(y0+y1)/2.)*scale);};
    if(shape) {
      QPainterPath cut;bool first=true;for(auto v:shape->passes){if(first)cut.moveTo(map(v));else cut.lineTo(map(v));first=false;}
      p.setPen(QPen(light?QColor(162,108,20,45):QColor(238,190,92,40),diameter*scale,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));p.drawPath(cut);
      p.setPen(QPen(light?QColor("#957014"):QColor("#D8AF64"),1.));p.drawPath(cut);
      QPolygonF outline;for(auto v:shape->stock)outline<<map(v);
      p.setPen(QPen(light?QColor("#137381"):QColor("#77D3DD"),2.));p.setBrush(Qt::NoBrush);p.drawPolygon(outline);
    }
    for(std::size_t i=0;i<corners.size();++i) {
      const auto at=map(corners[i]);p.setPen(QPen(ink,1.5));p.drawLine(at+QPointF(-4,0),at+QPointF(4,0));p.drawLine(at+QPointF(0,-4),at+QPointF(0,4));
      p.drawText(at+QPointF(7,-7),QString::number(i+1));
    }
    p.setPen(ink);p.drawText(QRect(12,8,width()-24,30),Qt::AlignLeft|Qt::AlignVCenter,"Top view · machine XY");
    p.drawText(QRect(12,height()-40,width()-24,32),Qt::AlignLeft|Qt::AlignVCenter,"Blue: stock    Amber: cutter coverage");
  }
};
struct Draft {
  surfacing::Settings settings;
  std::array<std::optional<surfacing::Point>,4> points;
  bool top_known{},working{},dirty{},initializing{true};
  Json captured_binding=Json::object(), latest=Json::object();
  std::string parent, observed;
  QString shape_error,error;
};
bool busy(const Json &s) {
  const auto p=s.value("phase",std::string{});
  return p=="Running"||p=="Planning"||p=="Pausing"||p=="Paused"||p=="Finishing";
}
QLabel *text(const QString &value) {auto *l=new QLabel(value);l->setWordWrap(true);return l;}
}
void Console::surfacing_dialog() {
  if(auto *old=findChild<QDialog *>("surfacingDialog")){old->show();old->raise();old->activateWindow();return;}
  if(busy(status_)){log("Finish or stop the cycle before setting up surfacing",true);return;}
  release_jog();
  auto draft=std::make_shared<Draft>();const auto profile=options_.data;
  const auto draftFile=profile/"surfacing"/"draft.json";
  QString loadError;
  try {
    draft->latest=surfacing::latest(profile);
    if(std::filesystem::exists(draftFile)) {
      const auto j=persistence::read_json(draftFile,65536);
      draft->settings=surfacing::Settings::from_json(j.at("settings"));
      if(!j.value("diameter_entered",true))draft->settings.diameter=0.;
      draft->top_known=j.value("top_known",false);draft->captured_binding=j.value("binding",Json::object());
      draft->parent=j.value("parent",std::string{});
      for(unsigned i=0;i<4;++i)if(!j.at("points").at(i).is_null()) {
        const auto point=j.at("points").at(i).get<surfacing::Point>();
        for(double v:point)if(!std::isfinite(v)||std::abs(v)>1e6)throw std::runtime_error("Invalid saved stock corner");
        draft->points[i]=point;
      }
    } else draft->settings.diameter=0.; // Cutter size must be entered, not guessed.
  } catch(const std::exception &e){loadError=QString("Saved setup could not be loaded: %1").arg(e.what());}
  draft->error=loadError;
  auto *d=new QDialog(this);d->setObjectName("surfacingDialog");d->setAttribute(Qt::WA_DeleteOnClose);
  d->setWindowTitle("Surface stock");d->resize(900,640);d->setMinimumSize(820,570);
  auto *layout=new QVBoxLayout(d);layout->setContentsMargins(16,14,16,12);layout->setSpacing(12);
  auto *intro=text("Capture the stock, set its top, then generate a facing toolpath. Cycle Start stays in the main window.");layout->addWidget(intro);
  auto *body=new QHBoxLayout;body->setSpacing(18);layout->addLayout(body,1);
  auto *tabs=new QTabWidget;tabs->setObjectName("surfaceTabs");tabs->setMinimumWidth(384);body->addWidget(tabs);
  auto *area=new QWidget;auto *areaBox=new QVBoxLayout(area);areaBox->setSpacing(6);
  tabs->addTab(area,"1  Area");
  auto *mode=new QComboBox;mode->setObjectName("surfaceCaptureMode");
  mode->addItems({"Rectangle · two opposite corners","Angled stock · four corners"});
  mode->setCurrentIndex(draft->settings.four_corners?1:0);areaBox->addWidget(mode);
  auto *captureHelp=text("Position the stopped cutter centre above each corner. Record XY only; Z height is set separately.");areaBox->addWidget(captureHelp);
  std::array<QLabel *,4> positions{};std::array<QPushButton *,4> capture{};std::array<QWidget *,4> rows{};
  for(unsigned i=0;i<4;++i) {
    rows[i]=new QWidget;auto *r=new QHBoxLayout(rows[i]);r->setContentsMargins(0,0,0,0);
    positions[i]=text("Not recorded");positions[i]->setMinimumWidth(185);r->addWidget(positions[i],1);
    capture[i]=new QPushButton(QString("Record %1").arg(i+1));capture[i]->setObjectName(QString("surfaceCorner%1").arg(i+1));
    capture[i]->setAutoDefault(false);r->addWidget(capture[i]);areaBox->addWidget(rows[i]);
  }
  auto *jog=new QPushButton("Jog in main window");jog->setObjectName("surfaceJog");jog->setAutoDefault(false);areaBox->addWidget(jog);
  // Jog here without leaving this window: the same switch as the main Keyboard jog key. While it
  // is on and this window is in front, arrows jog X/Y and Page Up/Down jog Z (not while typing
  // in a number field). The window keeps the keyboard so the next key press jogs at once.
  auto *keyJog=new QPushButton("Keyboard jog here · arrows X/Y, PgUp/PgDn Z");keyJog->setObjectName("surfaceKeyboardJog");
  keyJog->setCheckable(true);keyJog->setAutoDefault(false);keyJog->setFocusPolicy(Qt::NoFocus);areaBox->addWidget(keyJog);
  connect(keyJog,&QPushButton::clicked,d,[=] {
    if(keyboard_->isEnabled()&&keyboard_->isChecked()!=keyJog->isChecked())keyboard_->click();
    keyJog->setChecked(keyboard_->isChecked());
    if(auto *f=qApp->focusWidget();f&&f->window()==d)f->clearFocus();
    d->activateWindow();d->setFocus(Qt::OtherFocusReason);
  });
  for(auto *b:capture)b->setFocusPolicy(Qt::NoFocus);
  auto *current=text("");current->setObjectName("surfaceCurrentPosition");areaBox->addWidget(current);
  auto *heightPage=new QWidget;auto *heightBox=new QVBoxLayout(heightPage);heightBox->setSpacing(12);
  tabs->addTab(heightPage,"2  Top");
  heightBox->addWidget(text("Use the installed surfacing cutter. Touch off on the highest part of the stock, then record work Z0 below."));
  auto *top=text("");top->setObjectName("surfaceTopReadout");heightBox->addWidget(top);
  auto *topButtons=new QHBoxLayout;
  auto *touch=new QPushButton("Probe / touch off…"),*useTop=new QPushButton("Use work Z0 as top");
  touch->setObjectName("surfaceTouchOff");useTop->setObjectName("surfaceUseTop");
  for(auto *b:{touch,useTop}){b->setAutoDefault(false);topButtons->addWidget(b);}heightBox->addLayout(topButtons);
  heightBox->addWidget(text("Probe / touch off opens the existing Z probe controls. You can also set work Z0 manually in the main window. Remove the plate before running."));
  heightBox->addWidget(text("Surfacing makes a flat plane. Corners record XY only; their individual Z heights are not used."));heightBox->addStretch();
  areaBox->addStretch();
  auto *newStock=new QPushButton("New stock · clear captured positions");newStock->setObjectName("surfaceNewStock");newStock->setAutoDefault(false);areaBox->addWidget(newStock);
  auto *cuts=new QWidget;auto *cutBox=new QVBoxLayout(cuts);cutBox->setSpacing(8);tabs->addTab(cuts,"3  Cutting");
  auto *form=new QFormLayout;form->setFieldGrowthPolicy(QFormLayout::FieldsStayAtSizeHint);form->setVerticalSpacing(8);cutBox->addLayout(form);
  struct Field { const char *key; double surfacing::Settings::*member; SurfaceNumber *widget; };
  auto fields=std::make_shared<std::vector<Field>>();
  auto field=[&](const char *key,const QString &label,double surfacing::Settings::*member,double lo,double hi,int dp) {
    auto *w=new SurfaceNumber(key,lo,hi,dp,draft->settings.*member);form->addRow(label,w);fields->push_back({key,member,w});return w;
  };
  field("surfaceDiameter","Cutter diameter · mm",&surfacing::Settings::diameter,0.,200.,3);
  field("surfaceRemoval","Remove this run · mm",&surfacing::Settings::removal,.001,1000.,3);
  field("surfaceStepdown","Max depth per layer · mm",&surfacing::Settings::stepdown,.001,100.,3);
  field("surfaceStepover","Stepover · % of diameter",&surfacing::Settings::stepover_percent,1.,80.,0);
  field("surfaceFeed","Cutting feed · mm/min",&surfacing::Settings::feed,1.,100000.,0);
  field("surfacePlunge","Entry feed · mm/min",&surfacing::Settings::plunge,1.,10000.,0);
  field("surfaceRpm","Spindle · rpm",&surfacing::Settings::rpm,1.,100000.,0);
  field("surfaceClearance","Above original top · mm",&surfacing::Settings::clearance,.1,1000.,2);
  field("surfaceEdgeClearance","Extra edge clearance · mm",&surfacing::Settings::edge_clearance,.1,100.,2);
  auto *direction=new QComboBox;direction->setObjectName("surfaceDirection");direction->addItems({"Along X / first edge","Across Y / second edge"});direction->setCurrentIndex(draft->settings.along_y?1:0);form->addRow("Cut direction",direction);
  cutBox->addStretch();
  auto *next=new QPushButton("Remove another 1 mm");next->setObjectName("surfaceAnotherLayer");next->setAutoDefault(false);
  next->setToolTip("Restore the last completed surface and prepare another layer. This does not start motion.");
  auto *last=text("");last->setObjectName("surfaceLastRun");
  auto *previewColumn=new QVBoxLayout;body->addLayout(previewColumn,1);
  auto *view=new SurfaceView;previewColumn->addWidget(view,1);
  auto *dimensions=text("");dimensions->setObjectName("surfaceDimensions");previewColumn->addWidget(dimensions);
  auto *depth=text("");depth->setObjectName("surfaceDepthSummary");previewColumn->addWidget(depth);
  previewColumn->addWidget(last);
  previewColumn->addWidget(text("Cutters extend beyond the stock. Keep clamps outside the amber coverage and the clearance-height travel route."));
  auto *notice=text(loadError);notice->setObjectName("surfaceNotice");notice->setMinimumHeight(36);layout->addWidget(notice);
  auto *footer=new QHBoxLayout;layout->addLayout(footer);
  auto *stop=new QPushButton("Stop · Esc");stop->setObjectName("stop");stop->setAutoDefault(false);footer->addWidget(stop);
  footer->addWidget(next);
  footer->addStretch();auto *close=new QPushButton("Close"),*generate=new QPushButton("Generate G-code");
  close->setAutoDefault(false);generate->setAutoDefault(false);generate->setObjectName("surfaceGenerate");generate->setProperty("primary",true);
  footer->addWidget(close);footer->addWidget(generate);

  auto machineBinding=[this]{return surfacing::machine_binding(config_,status_.value("physical",false),status_.value("reference",Vec3{}));};
  auto stationary=[this]{return status_.value("connected",false)&&!busy(status_)&&!jog_command_&&!keyboard_step_command_&&
    status_.value("stop_confirmed",false)&&telemetry_age_.isValid()&&telemetry_age_.elapsed()<750;};
  auto usable=[this,stationary]{
    if(!stationary())return false;
    const auto axes=status_.value("homed",std::array<bool,3>{});
    return std::all_of(axes.begin(),axes.end(),[](bool x){return x;}) &&
      status_.value("reference_trust",0)!=0; // A retained Home under review warns, never blocks.
  };
  auto save=[draft,draftFile] {
    if(!draft->dirty)return;
    // Small, idle-only setup record; run evidence is exclusively service-owned.
    Json points=Json::array();for(auto &p:draft->points)points.push_back(p?Json(*p):Json(nullptr));
    auto s=draft->settings;if(s.diameter==0.)s.diameter=20.;
    persistence::durable_json(draftFile,{{"schema",1},{"settings",s.json()},{"points",points},
      {"diameter_entered",draft->settings.diameter>0.},{"top_known",draft->top_known},
      {"binding",draft->captured_binding},{"parent",draft->parent}});draft->dirty=false;
  };
  auto shape=[=] {
    draft->settings.corners.clear();view->corners.clear();bool complete=true;
    for(unsigned i=0;i<(draft->settings.four_corners?4u:2u);++i) {
      if(draft->points[i]){draft->settings.corners.push_back(*draft->points[i]);view->corners.push_back(*draft->points[i]);}else complete=false;
    }
    view->shape.reset();view->diameter=draft->settings.diameter;
    try {
      if(!complete)throw std::runtime_error("Record the remaining stock corners");
      view->shape=surfacing::geometry(draft->settings);draft->shape_error.clear();
      const auto &g=*view->shape;
      dimensions->setText(QString("Stock %1 × %2 mm · %3 passes per layer").arg(g.width,0,'f',2).arg(g.length,0,'f',2).arg(g.passes.size()/2));
    } catch(const std::exception &e){draft->shape_error=QString::fromUtf8(e.what());dimensions->setText(draft->shape_error);}
    depth->setText(draft->top_known?QString("%1 mm this run · %2 depth layer(s)\nFinal machine Z %3 mm · total removal %4 mm")
      .arg(draft->settings.removal,0,'f',3).arg(std::ceil(draft->settings.removal/draft->settings.stepdown))
      .arg(draft->settings.top-draft->settings.base_depth-draft->settings.removal,0,'f',3)
      .arg(draft->settings.base_depth+draft->settings.removal,0,'f',3):"Set the original stock top before generating.");
    view->update();
  };
  auto refresh=[=] {
    const bool idle=stationary(),home=usable();
    const bool bindingOk=draft->captured_binding.empty()||draft->captured_binding==machineBinding();
    const bool off=status_.value("spindle_rpm",0.)==0.;
    captureHelp->setText(draft->settings.four_corners?
      "Position the stopped cutter centre above four corners in order around the edge. Record XY only.":
      "Position the stopped cutter centre above two opposite corners. Record XY only; set Z on the Top tab.");
    for(unsigned i=0;i<4;++i) {
      rows[i]->setVisible(i<2||draft->settings.four_corners);
      capture[i]->setEnabled(home&&off&&bindingOk&&!draft->working&&draft->parent.empty());
      positions[i]->setText(draft->points[i]?QString("X %1   Y %2").arg((*draft->points[i])[0],0,'f',3).arg((*draft->points[i])[1],0,'f',3):QString("Corner %1 · not recorded").arg(i+1));
    }
    const auto xyz=status_.value("machine",Vec3{});
    current->setText(QString("Machine X %1   Y %2   Z %3 mm").arg(xyz[0],0,'f',3).arg(xyz[1],0,'f',3).arg(xyz[2],0,'f',3));
    top->setText(draft->top_known?QString("Original top · machine Z %1 mm").arg(draft->settings.top,0,'f',3):"Original top · not recorded");
    useTop->setEnabled(home&&off&&bindingOk&&!draft->working&&draft->parent.empty());
    touch->setEnabled(idle&&!draft->working);newStock->setEnabled(idle&&!draft->working);
    mode->setEnabled(idle&&!draft->working&&draft->parent.empty());
    cuts->setEnabled(idle&&!draft->working);jog->setEnabled(!draft->working);
    keyJog->setEnabled(keyboard_->isEnabled());keyJog->setChecked(keyboard_->isChecked());stop->setEnabled(status_.value("connected",false));
    QString why;
    if(draft->working)why="Generating the saved surfacing file…";
    else if(!idle)why="Connect and stop movement to capture or generate. Jogging stays in the main window.";
    else if(!home)why="Set machine Home so the recorded stock stays in the correct place.";
    else if(!bindingOk)why="Machine Home or controller changed. Choose New stock and record its positions again.";
    else if(!off)why="Stop the spindle before setting up surfacing.";
    else if(!draft->shape_error.isEmpty())why=draft->shape_error;
    else if(!draft->top_known)why="Touch off, then click Use work Z0 as top.";
    else why="Ready to generate. Review the main preview, then use Cycle Start.";
    notice->setText(draft->error.isEmpty()?why:draft->error);
    const QString state=draft->error.isEmpty()?"ready":"blocked";
    if(notice->property("state").toString()!=state){notice->setProperty("state",state);notice->style()->unpolish(notice);notice->style()->polish(notice);}
    generate->setEnabled(idle&&home&&bindingOk&&off&&!draft->working&&draft->shape_error.isEmpty()&&draft->top_known&&!loading_&&!generating_);
    const bool physical=status_.value("physical",false);
    const auto done=surfacing::completed_depth(draft->latest,physical);
    next->setEnabled(idle&&done.has_value()&&!draft->working);
    if(draft->latest.empty())last->setText("Next layer becomes available after a completed run. Physical air runs do not count as cutting.");
    else if(done)last->setText(QString("Previous %1 completed · %2 mm total removal").arg(physical?"cut":"simulation").arg(*done,0,'f',3));
    else last->setText("Last job: "+QString::fromStdString(draft->latest.value("last_run",Json::object()).value("status",std::string("Ready")))+". No completed cut to advance from.");
  };
  auto edited=[=] {
    draft->error.clear();
    for(const auto &f:*fields)draft->settings.*(f.member)=f.widget->value();
    draft->settings.along_y=direction->currentIndex()==1;
    draft->dirty=true;shape();refresh();
  };
  for(const auto &f:*fields)connect(f.widget,qOverload<double>(&QDoubleSpinBox::valueChanged),d,[=]{if(!draft->initializing)edited();});
  connect(direction,qOverload<int>(&QComboBox::currentIndexChanged),d,[=]{if(!draft->initializing)edited();});
  connect(mode,qOverload<int>(&QComboBox::currentIndexChanged),d,[=](int index) {
    if(draft->initializing)return;draft->settings.four_corners=index==1;draft->points={};draft->parent.clear();draft->settings.base_depth=0.;draft->dirty=true;
    shape();refresh();
  });
  for(unsigned i=0;i<4;++i)connect(capture[i],&QPushButton::clicked,d,[=] {
    if(!usable()||status_.value("spindle_rpm",0.)!=0.)return;
    if(!draft->captured_binding.empty()&&draft->captured_binding!=machineBinding())return;
    draft->error.clear();draft->captured_binding=machineBinding();const auto pos=status_.at("machine").get<Vec3>();
    draft->points[i]=surfacing::Point{pos[0],pos[1]};draft->dirty=true;shape();refresh();
    try{save();}catch(const std::exception &e){draft->error=e.what();refresh();}
  });
  connect(useTop,&QPushButton::clicked,d,[=] {
    if(!usable()||status_.value("spindle_rpm",0.)!=0.)return;
    if(!draft->captured_binding.empty()&&draft->captured_binding!=machineBinding())return;
    draft->error.clear();draft->settings.top=config_.get_work_offset()[2];draft->top_known=true;
    draft->captured_binding=machineBinding();draft->dirty=true;shape();refresh();
    try{save();}catch(const std::exception &e){draft->error=e.what();refresh();}
  });
  connect(touch,&QPushButton::clicked,d,[=]{d->hide();probe_settings();});
  connect(jog,&QPushButton::clicked,d,[=]{try{save();}catch(const std::exception &e){log(e.what(),true);}d->hide();activateWindow();focus_jog();});
  connect(newStock,&QPushButton::clicked,d,[=] {
    draft->points={};draft->settings.base_depth=0.;draft->parent.clear();draft->top_known=false;draft->captured_binding=Json::object();
    draft->dirty=true;draft->error.clear();shape();refresh();try{save();}catch(const std::exception&e){draft->error=e.what();refresh();}
  });
  connect(next,&QPushButton::clicked,d,[=] {
    try {
      draft->error.clear();draft->latest=surfacing::latest(profile);const auto done=surfacing::completed_depth(draft->latest,status_.value("physical",false));
      if(!done)throw std::runtime_error("No completed cutting run is available");
      const auto currentBinding=machineBinding();const auto previous=draft->latest.at("binding");
      for(const auto &item:currentBinding.items())if(previous.at(item.key())!=item.value())throw std::runtime_error("Home or controller changed; capture a new stock setup");
      draft->settings=surfacing::Settings::from_json(draft->latest.at("settings"));
      draft->settings.base_depth=*done;draft->settings.removal=1.;draft->parent=draft->latest.at("source_hash");
      draft->captured_binding=currentBinding;draft->top_known=true;draft->points={};
      for(std::size_t i=0;i<draft->settings.corners.size();++i)draft->points[i]=draft->settings.corners[i];
      draft->initializing=true;mode->setCurrentIndex(draft->settings.four_corners?1:0);
      for(const auto &f:*fields)f.widget->setValue(draft->settings.*(f.member));direction->setCurrentIndex(draft->settings.along_y?1:0);draft->initializing=false;
      draft->dirty=true;shape();refresh();save();
    }catch(const std::exception&e){draft->error=e.what();refresh();}
  });
  connect(generate,&QPushButton::clicked,d,[=] {
    edited();if(!generate->isEnabled())return;
    try{save();}catch(const std::exception&e){draft->error=e.what();refresh();return;}
    draft->working=true;refresh();
    const auto cfg=config_;const auto settings=draft->settings;const auto ref=status_.value("reference",Vec3{});
    const bool physical=status_.value("physical",false);const auto parent=draft->parent;
    struct Result{Json record=Json::object();QString error;};
    auto *watcher=new QFutureWatcher<Result>(d);
    connect(watcher,&QFutureWatcher<Result>::finished,d,[=] {
      const auto r=watcher->result();watcher->deleteLater();draft->working=false;refresh();
      if(!r.error.isEmpty()){draft->error=r.error;refresh();return;}
      draft->latest=r.record;
      const auto error=surfacing::binding_error(r.record.at("binding"),surfacing::run_binding(config_,status_.value("physical",false),status_.value("reference",Vec3{})));
      if(!error.empty()||!stationary()){draft->error=error.empty()?"Movement started while generating; stop before loading this job.":QString::fromStdString(error);refresh();return;}
      d->hide();load_file(QString::fromStdWString(surfacing::source_path(profile,r.record.at("source_hash")).wstring()));
      log("Surfacing file loaded. Review cutter clearance in the preview, then Cycle Start.");
    });
    watcher->setFuture(QtConcurrent::run([profile,settings,cfg,physical,ref,parent] {
      Result r;try{r.record=surfacing::create(profile,settings,cfg,physical,ref,parent);}catch(const std::exception&e){r.error=QString::fromUtf8(e.what());}return r;
    }));
  });
  connect(stop,&QPushButton::pressed,d,[this]{stop_now();});
  connect(close,&QPushButton::clicked,d,&QDialog::close);
  connect(d,&QDialog::finished,this,[=] {if(!busy(status_))try{save();}catch(const std::exception&e){log(e.what(),true);}});
  auto *timer=new QTimer(d);timer->setInterval(200);connect(timer,&QTimer::timeout,d,[=] {
    if(!d->isVisible())return;
    const auto state=status_.value("boot",std::string{})+std::to_string(status_.value("operation",0ull))+status_.value("phase",std::string{});
    if(stationary()&&!draft->working&&state!=draft->observed) {
      draft->observed=state;try{draft->latest=surfacing::latest(profile);}catch(const std::exception&e){draft->error=e.what();}
    }
    refresh();
  });timer->start();
  draft->initializing=false;shape();refresh();d->show();
}
} // namespace contour::ui
