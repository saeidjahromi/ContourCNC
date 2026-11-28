#include <contour/ui/pokeys_settings.hpp>
#include <contour/ui/setup_dialog.hpp>
#include <contour/controllers/pokeys_configuration.hpp>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFile>
#include <QSaveFile>
#include <QFormLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QScrollArea>
#include <QTabWidget>
#include <QTableWidget>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QXmlStreamReader>
#include <functional>
#include <climits>
#include <cmath>
#include <set>

namespace contour::ui {
using domain::Json;
std::optional<domain::MachineConfig> import_mach3_profile(QWidget *parent,const domain::MachineConfig &current) {
  const auto path=QFileDialog::getOpenFileName(parent,"Import Mach3 motor tuning",{},"Mach3 profile (*.xml)");
  if(path.isEmpty())return std::nullopt;
  try {
    QFile file(path);
    if(!file.open(QIODevice::ReadOnly)||file.size()>32*1024*1024)
      throw std::runtime_error("Cannot open Mach3 profile (maximum 32 MiB)");
    QXmlStreamReader xml(&file);
    QStringList stack;
    const std::set<QString> accepted{"Units","Steps0","Steps1","Steps2","Vel0","Vel1","Vel2","Acc0","Acc1","Acc2"};
    Json values=Json::object();QString key,number;unsigned elements=0,ignored=0,preferences=0;
    while(!xml.atEnd()) {
      const auto token=xml.readNext();
      if(token==QXmlStreamReader::DTD || token==QXmlStreamReader::EntityReference)
        throw std::runtime_error("DTD and custom entity references are not accepted in a settings profile");
      if(token==QXmlStreamReader::StartElement) {
        if(++elements>100000 || stack.size()>32)throw std::runtime_error("Mach3 XML structure exceeds import limits");
        if(!key.isEmpty())throw std::runtime_error("A motor tuning field must contain a number, not nested XML");
        stack.push_back(xml.name().toString());
        if(stack.size()==1 && stack[0]!="profile")throw std::runtime_error("Expected a Mach3 profile document");
        if(stack.size()==2 && stack[0]=="profile" && stack[1]=="Preferences" && ++preferences>1)
          throw std::runtime_error("Duplicate Mach3 Preferences sections are not accepted");
        if(stack.size()==3 && stack[0]=="profile" && stack[1]=="Preferences") {
          if(accepted.contains(stack[2])) {
            key=stack[2];number.clear();
            if(values.contains(key.toStdString()))throw std::runtime_error("Duplicate motor tuning value: "+key.toStdString());
          } else ++ignored;
        }
      } else if(token==QXmlStreamReader::Characters && !key.isEmpty()) {
        number+=xml.text().toString();
        if(number.size()>128)throw std::runtime_error("Motor tuning value is too long");
      } else if(token==QXmlStreamReader::EndElement) {
        if(!key.isEmpty()) {
          bool ok=false;const auto value=number.trimmed().toDouble(&ok);
          if(!ok || !std::isfinite(value))throw std::runtime_error("Invalid numeric motor tuning value: "+key.toStdString());
          values[key.toStdString()]=value;key.clear();
        }
        if(!stack.empty())stack.removeLast();
      }
    }
    if(xml.hasError())throw std::runtime_error("Invalid Mach3 XML: "+xml.errorString().toStdString());
    const auto imported=controllers::import_mach3_profile_values(values,current);
    auto proposed=domain::MachineConfig::from_json(imported.at("config"));
    if(imported.at("imported").empty())throw std::runtime_error("This profile has no supported XYZ tuning values");
    QDialog review(parent);review.setWindowTitle("Review Mach3 motor tuning import");review.resize(790,420);
    auto *layout=new QVBoxLayout(&review);auto *description=new QLabel(
      QString("Import only metric XYZ steps/mm, maximum speed and acceleration. %1 other preference fields were ignored. "
              "Controller pins, plugin DLLs, macros, Home and work offsets are preserved. No hardware is accessed.").arg(ignored));
    description->setWordWrap(true);layout->addWidget(description);
    auto *table=new QTableWidget(9,4);table->setHorizontalHeaderLabels({"Axis","Setting","Current","Imported"});
    table->verticalHeader()->hide();table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    for(int axis=0;axis<3;++axis)for(int kind=0;kind<3;++kind) {
      const auto old=kind==0?current.steps_per_mm[axis]:kind==1?current.max_feed[axis]:current.acceleration[axis];
      const auto value=kind==0?proposed.steps_per_mm[axis]:kind==1?proposed.max_feed[axis]:proposed.acceleration[axis];
      QStringList row{QString(QChar("XYZ"[axis])),kind==0?"Steps/mm":kind==1?"Maximum mm/min":"Acceleration mm/s²",
                      QString::number(old,'g',12),QString::number(value,'g',12)};
      for(int col=0;col<4;++col){auto *item=new QTableWidgetItem(row[col]);item->setFlags(item->flags()&~Qt::ItemIsEditable);table->setItem(axis*3+kind,col,item);}
    }
    layout->addWidget(table);auto *buttons=new QDialogButtonBox(QDialogButtonBox::Apply|QDialogButtonBox::Cancel);layout->addWidget(buttons);
    QObject::connect(buttons->button(QDialogButtonBox::Apply),&QPushButton::clicked,&review,&QDialog::accept);
    QObject::connect(buttons,&QDialogButtonBox::rejected,&review,&QDialog::reject);
    if(review.exec()!=QDialog::Accepted)return std::nullopt;
    proposed.setup_source="Reviewed Mach3 motor tuning: "+path.toStdString();
    return proposed;
  }catch(const std::exception &e){QMessageBox::warning(parent,"Mach3 import",e.what());return std::nullopt;}
}
}
