#include <contour/ui.hpp>
#include <contour/ui/cached_button.hpp>
#include <QApplication>
#include <QImage>
#include <QTest>
#include <iostream>
using namespace contour;
int main(int argc,char **argv) {
  QApplication app(argc,argv);unsigned checks=0;double largest{};
  auto require=[&](bool ok,const char *message){if(!ok)throw std::runtime_error(message);++checks;};
  try {
    if(argc<2)throw std::runtime_error("Expected resources");
    QWidget parent;parent.resize(440,140);
    QPushButton normal("Cycle Start",&parent);ui::CachedButton cached("Cycle Start",&parent);
    for(auto *b:std::array<QPushButton *,2>{&normal,&cached}) {
      b->setFocusPolicy(Qt::NoFocus);b->setCheckable(true);b->resize(170,40);
    }
    normal.move(20,70);cached.move(230,70);parent.show();
    auto render=[](QWidget &w){QImage image(w.size(),QImage::Format_ARGB32_Premultiplied);image.fill(Qt::transparent);w.render(&image);return image;};
    for(bool light:{false,true}) {
      ui::apply_theme(app,QString::fromLocal8Bit(argv[1]),light);
      for(const auto *name:{"compact","workLCD","machineLCD","cycleStart","stop","resetControl","stateToggle"}) {
        for(auto *b:std::array<QPushButton *,2>{&normal,&cached}) {
          b->setObjectName(name);b->style()->unpolish(b);b->style()->polish(b);
        }
        for(int state=0;state<6;++state) {
          for(auto *b:std::array<QPushButton *,2>{&normal,&cached}) {
            b->setEnabled(state!=1);b->setChecked(state==2);b->setDown(state==3);
            b->setText(state==4?"-123.456":"Cycle Start");
            b->setProperty("state",state==5?"disabled-bright":"enabled");
            b->style()->unpolish(b);b->style()->polish(b);b->setAttribute(Qt::WA_UnderMouse,false);
          }
          app.processEvents();
          auto a=render(normal),b=render(cached);std::uint64_t difference{};
          for(int y=0;y<a.height();++y)for(int x=0;x<a.width();++x){
            auto p=a.pixelColor(x,y),q=b.pixelColor(x,y);
            difference+=std::abs(p.red()-q.red())+std::abs(p.green()-q.green())+std::abs(p.blue()-q.blue());
          }
          const auto mean=double(difference)/(a.width()*a.height()*3);largest=std::max(largest,mean);
          if(mean>1.)throw std::runtime_error(std::string("Cached style differs: ")+name+" state="+std::to_string(state)+" mean="+std::to_string(mean));
          require(render(cached)==b,"Cached repaint changed identical control state");
        }
      }
    }
    int presses=0;QObject::connect(&cached,&QPushButton::pressed,[&]{++presses;});
    cached.setEnabled(true);cached.setDown(false);
    QTest::mousePress(&cached,Qt::LeftButton);
    require(presses==1,"Press waited for repaint or mouse release");
    QTest::mouseRelease(&cached,Qt::LeftButton);
    std::cout<<domain::Json{{"passed",checks},{"max_mean_channel_difference",largest},{"hardware_accessed",false}}.dump(2)<<'\n';return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
