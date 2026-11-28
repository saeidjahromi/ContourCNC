#include <contour/ui.hpp>
#include <contour/ui/reference_overlay.hpp>
#include <QDir>
#include <QFontDatabase>
#include <QTest>
#include <QThreadPool>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QProgressBar>
#include <cmath>
#include <limits>

using contour::ui::Geometry;
using contour::ui::Toolpath;

namespace {
const QColor live_color("#F0C579"), stale_color("#9BAFB8");

// Inspect the painted marker, excluding the bottom readout. No controller or
// service is started by this fixture.
QRectF marker_bounds(Toolpath &plot, const QColor &color = live_color) {
  const auto image = plot.grab().toImage().convertToFormat(QImage::Format_RGB32);
  const auto dpr = image.devicePixelRatio();
  QRect bounds;
  for (int y = 0; y < qRound((plot.height() - Toolpath::readout_height) * dpr); ++y) {
    const auto *row = reinterpret_cast<const QRgb *>(image.constScanLine(y));
    for (int x = 0; x < image.width(); ++x)
      if (row[x] == color.rgb())
        bounds = bounds.united(QRect(x, y, 1, 1));
  }
  return QRectF(bounds.x() / dpr, bounds.y() / dpr, bounds.width() / dpr, bounds.height() / dpr);
}

bool thin_plus(Toolpath &plot, const QColor &color = live_color) {
  const auto bounds = marker_bounds(plot, color);
  if (bounds.width() < 13. || bounds.width() > 15. ||
      bounds.height() < 13. || bounds.height() > 15.)
    return false;
  const auto image = plot.grab().toImage().convertToFormat(QImage::Format_RGB32);
  const auto dpr = image.devicePixelRatio();
  unsigned pixels = 0;
  for (int y = qRound(bounds.top() * dpr); y < qRound(bounds.bottom() * dpr); ++y) {
    const auto *row = reinterpret_cast<const QRgb *>(image.constScanLine(y));
    for (int x = qRound(bounds.left() * dpr); x < qRound(bounds.right() * dpr); ++x)
      if (row[x] == color.rgb()) {
        ++pixels;
        // A plus occupies only its central horizontal/vertical stroke. A ring
        // or bullseye would paint pixels away from both axes and fail here.
        if (std::abs((x + .5) / dpr - bounds.center().x()) > 1.1 &&
            std::abs((y + .5) / dpr - bounds.center().y()) > 1.1)
          return false;
      }
  }
  return pixels >= 20. * dpr * dpr && pixels <= 36. * dpr * dpr;
}

bool near(QPointF a, QPointF b) {
  return std::hypot(a.x() - b.x(), a.y() - b.y()) < 3.;
}

QPointF top_position(double x, double y) {
  const double scale = (460. - Toolpath::readout_height - 60.) / 802.;
  return {410. + (x - 283.) * scale, (460. - Toolpath::readout_height) / 2. - (y - 400.) * scale};
}

void scene(Toolpath &plot) {
  plot.resize(820, 460);
  plot.machine_travel({0, 0, -170}, {566, 800, 0}, true, false);
  plot.show();
}

void screenshot(Toolpath &plot, const QString &name) {
  QDir().mkpath("tool-marker-captures");
  plot.grab().save("tool-marker-captures/" + name + ".png");
}
} // namespace

class ToolMarkerTests : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() {
    QFontDatabase::addApplicationFont("C:/Windows/Fonts/segoeui.ttf");
  }
  void travel_only_tracks_xyz() {
    Toolpath plot;
    scene(plot);
    plot.view(0, 90);
    plot.position({200, 300, -30});
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(), top_position(200, 300)), 2000);
    QVERIFY(thin_plus(plot));
    const auto start = marker_bounds(plot).center();
    plot.position({300, 300, -30});
    const auto x = marker_bounds(plot).center();
    QVERIFY(x.x() > start.x() + 35.);
    QVERIFY(std::abs(x.y() - start.y()) < 2.);
    plot.position({300, 400, -30});
    const auto y = marker_bounds(plot).center();
    QVERIFY(y.y() < x.y() - 35.);
    QVERIFY(std::abs(y.x() - x.x()) < 2.);
    plot.view(0, 0);
    const double front_scale = 780. / 568.;
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(),
      {410. + 17. * front_scale, (460. - Toolpath::readout_height) / 2. - 55. * front_scale}), 2000);
    const auto zstart = marker_bounds(plot).center();
    plot.position({300, 400, -70});
    QTRY_VERIFY_WITH_TIMEOUT(marker_bounds(plot).center().y() > zstart.y() + 40., 2000);
    screenshot(plot, "jogging-xz");
  }

  void origin_and_file_close() {
    Toolpath plot;
    scene(plot);
    plot.view(0, 90);
    plot.position({0, 0, 0}); // First sample can equal the default Vec3.
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(), top_position(0, 0)), 2000);
    QVERIFY(thin_plus(plot));
    screenshot(plot, "home-without-gcode");
    plot.position({220, 350, -80});
    const auto before = marker_bounds(plot).center();
    auto job = std::make_shared<Geometry>();
    job->minimum = {200, 300, -90};
    job->maximum = {400, 500, -50};
    job->points = {job->minimum, job->maximum};
    plot.set(job);
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    QVERIFY(near(marker_bounds(plot).center(), before));
    plot.set({});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    QVERIFY(near(marker_bounds(plot).center(), before));
    plot.show_machine_travel(false);
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    QVERIFY(near(marker_bounds(plot).center(), before));
    screenshot(plot, "outline-hidden");
  }

  void stale_and_invalid_samples_keep_last_position() {
    Toolpath plot;
    scene(plot);
    plot.position({283, 400, -85});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    const auto before = marker_bounds(plot).center();
    plot.position({0, 0, 0}, false);
    QVERIFY(marker_bounds(plot).isEmpty());
    QVERIFY(near(marker_bounds(plot, stale_color).center(), before));
    QVERIFY(thin_plus(plot, stale_color));
    screenshot(plot, "disconnected-last-position");
    plot.position({283, 400, -85});
    QVERIFY(marker_bounds(plot, stale_color).isEmpty());
    QVERIFY(near(marker_bounds(plot).center(), before));
    plot.position({std::numeric_limits<double>::quiet_NaN(), 0, 0});
    QVERIFY(marker_bounds(plot).isEmpty());
    QVERIFY(near(marker_bounds(plot, stale_color).center(), before));
    plot.position({300, 400, -85});
    QVERIFY(!near(marker_bounds(plot).center(), before));
    plot.position_stale();
    QVERIFY(marker_bounds(plot).isEmpty());
    QVERIFY(!marker_bounds(plot, stale_color).isEmpty());
  }

  void offscreen_direction_and_center() {
    Toolpath plot;
    scene(plot);
    plot.position({1400, 1200, -85});
    QTRY_VERIFY_WITH_TIMEOUT(!marker_bounds(plot).isEmpty(), 2000);
    const QPointF center(plot.width() / 2., (plot.height() - Toolpath::readout_height) / 2.);
    QVERIFY(!near(marker_bounds(plot).center(), center));
    screenshot(plot, "outside-view");
    plot.center_on_tool();
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(), center), 2000);
    QVERIFY(thin_plus(plot));
    screenshot(plot, "centered-tool");
    // The camera stays fixed as the machine moves; it does not chase the tool.
    plot.position({1420, 1200, -85});
    QVERIFY(marker_bounds(plot).center().x() > center.x() + 4.);
  }

  void position_only_and_no_fake_comparison_marker() {
    Toolpath plot;
    plot.resize(820, 460);
    plot.show();
    plot.position({0, 0, 0}, false);
    QVERIFY(marker_bounds(plot).isEmpty());
    auto overlay = std::make_shared<Geometry>();
    overlay->points = {{0, 0, 0}, {100, 100, 0}};
    overlay->maximum = {100, 100, 0};
    plot.overlays({{overlay, QColor("#5ED2CC"), 1., true, "Back operation"}});
    QTest::qWait(50);
    QVERIFY(marker_bounds(plot).isEmpty());
    plot.overlays({});
    plot.position({800, 500, -50});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    QVERIFY(near(marker_bounds(plot).center(), {plot.width() / 2., (plot.height() - Toolpath::readout_height) / 2.}));
    plot.position({820, 500, -50});
    QVERIFY(marker_bounds(plot).center().x() > plot.width() / 2. + 15.);
  }

  void thin_plus_is_fixed_through_fit_modes_and_zoom() {
    Toolpath plot;
    scene(plot);
    plot.view(0, 90);
    auto job = std::make_shared<Geometry>();
    job->minimum = {250, 350, -100};
    job->maximum = {350, 450, -50};
    job->points = {job->minimum, job->maximum};
    plot.set(job);
    plot.position({300, 400, -85});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot), 2000);
    const auto travel_size = marker_bounds(plot).size();
    plot.fit_job();
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(), {410., (460. - Toolpath::readout_height) / 2.}), 2000);
    QVERIFY(thin_plus(plot));
    QVERIFY(std::abs(marker_bounds(plot).width() - travel_size.width()) <= 1.);
    plot.position({320, 400, -85});
    const auto before_zoom = marker_bounds(plot).center();
    const QPointF cursor(plot.rect().center());
    QWheelEvent zoom(cursor, QPointF(plot.mapToGlobal(cursor.toPoint())), {}, {0, 240},
                     Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QCoreApplication::sendEvent(&plot, &zoom);
    QTRY_VERIFY_WITH_TIMEOUT(marker_bounds(plot).center().x() > before_zoom.x() + 10., 2000);
    QVERIFY(thin_plus(plot));
    QVERIFY(std::abs(marker_bounds(plot).width() - travel_size.width()) <= 1.);
    plot.fit();
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(), top_position(320, 400)), 2000);
    QVERIFY(thin_plus(plot));
  }

  void marker_remains_thin_over_dense_toolpath() {
    Toolpath plot; scene(plot); plot.view(0,90);
    auto job=std::make_shared<Geometry>();job->minimum={180,240,-40};job->maximum={380,560,-40};
    for(int i=0;i<800;++i){const double y=240.+i*.4;
      job->points.push_back({180,y,-40});job->points.push_back({380,y,-40});}
    plot.set(job);plot.position({280,400,-40});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot),2000);
    screenshot(plot,"marker-over-dense-path");
  }

  void follow_preserves_view_and_stops_on_stale_or_manual_pan() {
    Toolpath plot;scene(plot);plot.view(0,90);plot.position({200,300,-30});
    QTRY_VERIFY_WITH_TIMEOUT(thin_plus(plot),2000);
    const QPointF center(410.,(460. - Toolpath::readout_height) / 2.);
    int changes=0;plot.follow_changed=[&](bool){++changes;};
    plot.set_follow_tool(true);QVERIFY(plot.follow_tool());
    QTRY_VERIFY_WITH_TIMEOUT(near(marker_bounds(plot).center(),center),2000);
    // No wait for a raster task: translation follows directly from the cached image.
    plot.position({270,420,-30});QVERIFY(near(marker_bounds(plot).center(),center));
    QVERIFY(thin_plus(plot));
    plot.position_stale();QVERIFY(!plot.follow_tool());
    const auto stale=marker_bounds(plot,stale_color).center();
    plot.position({320,420,-30});QVERIFY(!near(marker_bounds(plot).center(),stale));
    plot.set_follow_tool(true);
    const QPointF origin(400,250),next(430,250);
    QMouseEvent press(QEvent::MouseButtonPress,origin,Qt::RightButton,Qt::RightButton,Qt::NoModifier);
    QCoreApplication::sendEvent(&plot,&press);
    QMouseEvent move(QEvent::MouseMove,next,Qt::NoButton,Qt::RightButton,Qt::NoModifier);
    QCoreApplication::sendEvent(&plot,&move);
    QMouseEvent release(QEvent::MouseButtonRelease,next,Qt::RightButton,Qt::NoButton,Qt::NoModifier);
    QCoreApplication::sendEvent(&plot,&release);
    QVERIFY(!plot.follow_tool());QCOMPARE(changes,4);
    screenshot(plot,"follow-manual-pan");
  }

  void generation_overlay_reports_busy_without_a_scene() {
    Toolpath plot;plot.resize(820,460);plot.show();plot.set_generating(true);
    auto *overlay=plot.findChild<QWidget *>("toolpathGenerationOverlay");
    auto *progress=plot.findChild<QProgressBar *>("toolpathGenerationProgress");
    QVERIFY(overlay);QVERIFY(progress);QVERIFY(overlay->isVisible());
    QCOMPARE(progress->minimum(),0);QCOMPARE(progress->maximum(),0);
    screenshot(plot,"generating-toolpath");
    plot.set_generating(false);QVERIFY(!overlay->isVisible());
  }

  void reference_machine_placement_survives_new_job_and_flip() {
    using contour::domain::Json;using contour::domain::Vec3;
    Json record={{"schema",1},{"kind","contour-reference-overlay"},{"space","machine_mm"},
      {"placement",{{"original_start",Vec3{100,200,0}},{"active_fixture","G54"},
        {"work_offsets",{{"G54",Vec3{100,200,0}}}}}},
      {"machine_geometry",{{"points",std::vector<Vec3>{{110,220,-4},{130,240,-8}}},
        {"minimum",Vec3{110,220,-8}},{"maximum",Vec3{130,240,-4}}}},
      {"display",{{"visible",true},{"opacity",.65},
        {"flip",{{"enabled",false},{"axis","Y"},{"pivot_machine",Vec3{120,230,-10}}}}}}};
    auto original=contour::ui::reference_overlay::geometry(record);
    Toolpath plot;plot.reference_record(record);plot.reference_layer({original,QColor("#9CB3E0"),.65,true,"Reference"});
    auto next=std::make_shared<Geometry>();next->minimum={500,600,-100};next->maximum={550,650,-90};next->points={next->minimum,next->maximum};
    plot.set(next);QVERIFY(plot.reference_layer().geometry->points==original->points);
    plot.set({});QVERIFY(plot.reference_layer().geometry->points==original->points);
    auto restored=Json::parse(record.dump());restored["display"]["flip"]["enabled"]=true;
    auto flipped=contour::ui::reference_overlay::geometry(restored);
    QVERIFY((flipped->points.front()==Vec3{130,220,-16}));
    QVERIFY((flipped->minimum==Vec3{110,220,-16}));
    QVERIFY((flipped->maximum==Vec3{130,240,-12}));
    restored["display"]["flip"]["axis"]="X";
    auto xflip=contour::ui::reference_overlay::geometry(restored);
    QVERIFY((xflip->points.front()==Vec3{110,240,-16}));
    QVERIFY(plot.reference_record()==record);
    restored["space"]="current_work";
    QVERIFY_EXCEPTION_THROWN(contour::ui::reference_overlay::geometry(restored),std::runtime_error);
    restored=record;restored["machine_geometry"]["points"][0][0]=999999.;
    QVERIFY_EXCEPTION_THROWN(contour::ui::reference_overlay::geometry(restored),std::runtime_error);
  }

  void cleanupTestCase() { QThreadPool::globalInstance()->waitForDone(); }
};

QTEST_MAIN(ToolMarkerTests)
#include "tool_marker_tests.moc"
