#pragma once
#include <QPushButton>
#include <QPainter>
#include <QPixmap>
#include <QStyleOptionButton>
#include <QEvent>

namespace contour::ui {
// Cache the native style's pixels, not events or control state. Most console
// buttons do not change while coordinates/telemetry repaint their parent dock.
// Transparent corners remain transparent; all behavior stays in QPushButton.
class CachedButton final : public QPushButton {
  QPixmap pixels_;
  QStyle::State state_{};
  QStyleOptionButton::ButtonFeatures features_{};
  QString text_;
  QSize icon_size_, extent_;
  qint64 icon_key_{}, palette_key_{};
  qreal ratio_{};
public:
  explicit CachedButton(const QString &text,QWidget *parent=nullptr):QPushButton(text,parent) {}
protected:
  void nextCheckState() override {
    if (!property("readbackState").toBool()) QPushButton::nextCheckState();
  }
  bool event(QEvent *e) override {
    if(e->type()==QEvent::StyleChange||e->type()==QEvent::FontChange||
       e->type()==QEvent::PaletteChange||e->type()==QEvent::DynamicPropertyChange)
      pixels_=QPixmap();
    return QPushButton::event(e);
  }
  void paintEvent(QPaintEvent *) override {
    QStyleOptionButton option;initStyleOption(&option);
    const auto ratio=devicePixelRatioF();
    if(pixels_.isNull()||state_!=option.state||features_!=option.features||text_!=option.text||
       icon_size_!=option.iconSize||icon_key_!=option.icon.cacheKey()||
       palette_key_!=option.palette.cacheKey()||extent_!=size()||ratio_!=ratio) {
      extent_=size();ratio_=ratio;state_=option.state;features_=option.features;text_=option.text;
      icon_size_=option.iconSize;icon_key_=option.icon.cacheKey();palette_key_=option.palette.cacheKey();
      pixels_=QPixmap(QSize(qRound(width()*ratio),qRound(height()*ratio)));
      pixels_.setDevicePixelRatio(ratio);pixels_.fill(Qt::transparent);
      QPainter draw(&pixels_);draw.setFont(font());
      style()->drawControl(QStyle::CE_PushButton,&option,&draw,this);
    }
    QPainter painter(this);painter.drawPixmap(0,0,pixels_);
  }
};
} // namespace contour::ui
