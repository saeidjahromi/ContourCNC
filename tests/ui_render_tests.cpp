#include <contour/ui.hpp>
#include <contour/persistence.hpp>
#include <QApplication>
#include <QElapsedTimer>
#include <QThread>
#include <algorithm>
#include <cmath>
#include <iostream>
using namespace contour;
static double quantile(std::vector<double> values, double p) {
  std::sort(values.begin(), values.end());
  return values.at(std::min(values.size() - 1, std::size_t(p * values.size())));
}
int main(int argc, char **argv) {
  QApplication app(argc, argv);
  domain::Json result = {
      {"hardware_accessed", false},
      {"scope", "Qt cached software rendering; no controller or service loaded"}};
  try {
    int seconds = argc > 2 ? std::stoi(argv[2]) : 5;
    if (seconds < 1 || seconds > 7200)
      throw std::runtime_error("Duration outside 1..7200 seconds");
    ui::apply_theme(app, argv[1]);
    ui::Toolpath plot;
    plot.resize(900, 500);
    plot.show();
    auto geometry = std::make_shared<ui::Geometry>();
    geometry->path.moveTo(0, 0);
    for (int n = 1; n <= 100000; ++n)
      geometry->path.lineTo(n % 500, std::sin(n * .002) * 100);
    geometry->bounds = geometry->path.boundingRect();
    plot.set(geometry);
    auto overlay = std::make_shared<ui::Geometry>();
    overlay->minimum={0,-100,-20}; overlay->maximum={500,100,0};
    for(int n=0;n<40000;++n)
      overlay->points.push_back({double(n%500),std::sin(n*.003)*100,-double(n%20)});
    plot.overlays({{overlay,QColor("#F2B46F"),.55,true,"Back"}});
    plot.machine_travel({0,-100,-20},{500,100,0},true,false);
    const bool follow = argc > 4 && std::string(argv[4]) == "follow";
    if (follow) {
      plot.position({0.,0.,0.});
      plot.set_follow_tool(true);
    }
    QElapsedTimer warmup;
    warmup.start();
    while (warmup.elapsed() < 250) {
      app.processEvents();
      QThread::msleep(1);
    }
    std::vector<double> samples;
    samples.reserve(seconds * 80);
    QElapsedTimer clock;
    clock.start();
    QImage target(plot.size() * plot.devicePixelRatioF(), QImage::Format_ARGB32_Premultiplied);
    target.setDevicePixelRatio(plot.devicePixelRatioF());
    while (clock.elapsed() < seconds * 1000) {
      QElapsedTimer frame;
      frame.start();
      plot.position({double(samples.size() % 500), 0, 0});
      plot.render(&target);
      samples.push_back(frame.nsecsElapsed() / 1e6);
      app.processEvents();
      auto rest = 16 - frame.elapsed();
      if (rest > 0)
        QThread::msleep(rest);
    }
    result.update({{"passed", quantile(samples, .95) <= 16.7 && quantile(samples, .99) <= 33.},
                   {"samples", samples.size()},
                   {"wall_seconds", clock.elapsed() / 1000.},
                   {"p50_ms", quantile(samples, .5)},
                   {"p95_ms", quantile(samples, .95)},
                   {"p99_ms", quantile(samples, .99)},
                   {"max_ms", *std::max_element(samples.begin(), samples.end())},
                   {"preview_segments", 100000},
                   {"overlay_segments", 40000},
                   {"machine_travel_outline", true},
                   {"follow_tool", follow},
                   {"soft_limits_enabled", false},
                   {"device_pixel_ratio", plot.devicePixelRatioF()}});
  } catch (const std::exception &e) {
    result["passed"] = false;
    result["error"] = e.what();
  }
  std::cout << result.dump(2) << '\n';
  if (argc > 3)
    persistence::durable_json(domain::path_from_utf8(argv[3]), result);
  return result.value("passed", false) ? 0 : 1;
}
