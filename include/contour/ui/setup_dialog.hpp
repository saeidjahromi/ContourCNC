#pragma once
#include <contour/domain/types.hpp>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QPainter>
#include <QStackedWidget>
#include <QKeyEvent>
#include <QSpinBox>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <functional>
#include <map>
#include <optional>

namespace contour::ui {
// Native, keyboard-accessible switch. The checked state remains QCheckBox's
// authoritative state; painting never changes settings or schedules animation.
class SetupToggle final : public QCheckBox {
public:
  explicit SetupToggle(QWidget *parent = nullptr) : QCheckBox(parent) {
    setCursor(Qt::PointingHandCursor);
  }
  explicit SetupToggle(const QString &text, QWidget *parent = nullptr) : QCheckBox(text, parent) {
    setCursor(Qt::PointingHandCursor);
  }
  QSize sizeHint() const override {
    return {40 + (text().isEmpty() ? 0 : 10 + fontMetrics().horizontalAdvance(text())), 32};
  }
  QSize minimumSizeHint() const override { return sizeHint(); }

protected:
  bool hitButton(const QPoint &p) const override { return rect().contains(p); }
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const auto group = isEnabled() ? QPalette::Active : QPalette::Disabled;
    QRectF track(1, (height() - 20) / 2., 36, 20);
    const QColor on = isEnabled() ? QColor("#25825A") : palette().color(group, QPalette::Mid);
    p.setPen(QPen(isChecked() ? on : palette().color(group, QPalette::Light), 1.2));
    p.setBrush(isChecked() ? on : palette().color(group, QPalette::Base));
    p.drawRoundedRect(track, 10, 10);
    p.setPen(Qt::NoPen);
    p.setBrush(isEnabled() && isChecked() ? QColor("#F4F8F7")
                                          : palette().color(group, QPalette::ButtonText));
    p.drawEllipse(QPointF(track.left() + (isChecked() ? 26 : 10), track.center().y()), 7, 7);
    if (!text().isEmpty()) {
      p.setPen(palette().color(group, QPalette::WindowText));
      p.drawText(QRect(48, 0, width() - 48, height()), Qt::AlignLeft | Qt::AlignVCenter, text());
    }
    if (hasFocus()) {
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(palette().color(QPalette::Link), 1, Qt::DashLine));
      p.drawRoundedRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 4, 4);
    }
  }
};

class SetupChoice final : public QComboBox {
public:
  explicit SetupChoice(QWidget *parent = nullptr) : QComboBox(parent) {
    setStyleSheet("QComboBox::down-arrow { image: none; width: 0px; height: 0px; }");
  }

protected:
  void wheelEvent(QWheelEvent *event) override { event->ignore(); }
  void paintEvent(QPaintEvent *event) override {
    QComboBox::paintEvent(event);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(
        QPen(palette().color(isEnabled() ? QPalette::Active : QPalette::Disabled, QPalette::Text),
             1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    const auto x = width() - 14., y = height() / 2.;
    QPolygonF chevron;
    chevron << QPointF(x - 3, y - 1.5) << QPointF(x, y + 1.5) << QPointF(x + 3, y - 1.5);
    p.drawPolyline(chevron);
  }
};

// Named record selector and ordinary forms, instead of a spreadsheet of small
// controls. Long collections (pins, encoders, tools) keep one clear editor open.
class SetupRecords final : public QWidget {
  QComboBox *selector_{};
  QStackedWidget *pages_{};
  QStringList fields_;
  int splitAfter_{};
  std::vector<std::array<QFormLayout *, 2>> forms_;
  std::vector<std::vector<QWidget *>> editors_;

public:
  SetupRecords(const QStringList &headers, int rows, QWidget *parent = nullptr, int splitAfter = 0,
               const QStringList &groups = {})
      : QWidget(parent), fields_(headers),
        splitAfter_(splitAfter ? splitAfter : headers.size() / 2) {
    auto *root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(16);
    auto *pick = new QHBoxLayout;
    pick->addWidget(new QLabel(headers.front()));
    selector_ = new SetupChoice;
    selector_->setObjectName("recordSelector");
    selector_->setMinimumWidth(180);
    selector_->setMaximumWidth(280);
    pick->addWidget(selector_);
    pick->addStretch();
    root->addLayout(pick);
    pages_ = new QStackedWidget;
    root->addWidget(pages_, 1);
    const bool split = headers.size() > 7;
    for (int row = 0; row < rows; ++row) {
      selector_->addItem(QString::number(row + 1));
      auto *w = new QWidget;
      auto *cols = new QHBoxLayout(w);
      cols->setContentsMargins(0, 0, 0, 0);
      cols->setSpacing(36);
      std::array<QFormLayout *, 2> f{};
      for (int c = 0; c < (split ? 2 : 1); ++c) {
        f[c] = new QFormLayout;
        f[c]->setVerticalSpacing(10);
        f[c]->setHorizontalSpacing(16);
        f[c]->setFormAlignment(Qt::AlignTop | Qt::AlignLeft);
        f[c]->setFieldGrowthPolicy(QFormLayout::FieldsStayAtSizeHint);
        if (c < groups.size()) {
          auto *title = new QLabel(groups[c]);
          title->setProperty("setupHeading", true);
          f[c]->addRow(title);
        }
        cols->addLayout(f[c]);
      }
      cols->addStretch();
      forms_.push_back(f);
      editors_.push_back(std::vector<QWidget *>(headers.size(), nullptr));
      pages_->addWidget(w);
    }
    connect(selector_, &QComboBox::currentIndexChanged, pages_, &QStackedWidget::setCurrentIndex);
  }
  int rowCount() const { return int(forms_.size()); }
  int columnCount() const { return fields_.size(); }
  QString fieldName(int col) const { return fields_.at(col).simplified(); }
  QWidget *cellWidget(int row, int col) const { return editors_.at(row).at(col); }
  void setCellWidget(int row, int col, QWidget *editor) {
    editors_.at(row).at(col) = editor;
    auto *form = forms_.at(row)[fields_.size() > 7 && col > splitAfter_ ? 1 : 0];
    editor->setAccessibleName(selector_->itemText(row) + " " + fieldName(col));
    form->addRow(fieldName(col), editor);
  }
  void setText(int row, int col, const QString &value) {
    if (col == 0) {
      selector_->setItemText(row, value);
      return;
    }
    auto *w = new QLabel(value);
    w->setWordWrap(true);
    w->setMaximumWidth(440);
    setCellWidget(row, col, w);
  }
};

// Numeric widths describe the value, not the available form-column width.
class SetupNumber final : public QDoubleSpinBox {
public:
  explicit SetupNumber(QWidget *parent = nullptr) : QDoubleSpinBox(parent) {
    setAlignment(Qt::AlignLeft);
    setFixedWidth(96);
    setMinimumHeight(32);
    setKeyboardTracking(false);
    setButtonSymbols(QAbstractSpinBox::NoButtons);
  }

protected:
  void wheelEvent(QWheelEvent *event) override { event->ignore(); }
};
class SetupInteger final : public QSpinBox {
public:
  explicit SetupInteger(QWidget *parent = nullptr) : QSpinBox(parent) {
    setAlignment(Qt::AlignLeft);
    setFixedWidth(96);
    setMinimumHeight(32);
    setKeyboardTracking(false);
    setButtonSymbols(QAbstractSpinBox::NoButtons);
  }

protected:
  void wheelEvent(QWheelEvent *event) override { event->ignore(); }
};
class MachineSetupDialog final : public QDialog {
public:
  explicit MachineSetupDialog(QWidget *parent) : QDialog(parent) {}
  QTabWidget *pages{};
  std::function<void(const domain::Json &)> receive_mapping;
  // The PoKeys editor contributes controls to these top-level pages. It never
  // opens a second settings dialog or acquires a controller connection.
  std::map<QString, QVBoxLayout *> firmware_hosts;
  std::function<void(const domain::Json &)> receive_firmware;
  std::function<std::optional<domain::Json>(const domain::MachineConfig &)> collect_firmware;
  std::function<void()> reload_firmware;
  std::function<void()> stop;
  void reject() override {
    if (!property("savingSettings").toBool())
      QDialog::reject();
  }

protected:
  void keyPressEvent(QKeyEvent *event) override {
    if (event->key() == Qt::Key_Escape && stop) {
      stop();
      event->accept();
      return;
    }
    QDialog::keyPressEvent(event);
  }
};
inline MachineSetupDialog *active_machine_setup(QWidget *owner) {
  for (auto *widget = owner; widget; widget = widget->parentWidget())
    if (auto *setup = dynamic_cast<MachineSetupDialog *>(widget))
      return setup;
  for (auto *dialog : owner->findChildren<QDialog *>(QStringLiteral("machineSettingsDialog")))
    if (auto *setup = dynamic_cast<MachineSetupDialog *>(dialog))
      return setup;
  return nullptr;
}
} // namespace contour::ui
