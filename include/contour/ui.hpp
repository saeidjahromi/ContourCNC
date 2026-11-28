#pragma once
#include <QElapsedTimer>
#include <QAbstractListModel>
#include <QFutureWatcher>
#include <QImage>
#include <QColor>
#include <QMainWindow>
#include <QMessageBox>
#include <QPointer>
#include <QPainterPath>
#include <QPainter>
#include <QTimer>
#include <optional>
#include <set>
#include <contour/ipc/client.hpp>
#include <contour/planner/plan.hpp>
#include <contour/ui/keyboard_map.hpp>
#include <contour/projects.hpp>
#include <set>
class QApplication;
class QComboBox;
class QPushButton;
class QLabel;
class QListView;
class QPlainTextEdit;
class QDoubleSpinBox;
class QSpinBox;
class QSlider;
class QLineEdit;
class QCloseEvent;
class QTabWidget;
class QVBoxLayout;
class QBoxLayout;
class QProgressBar;
class QDialog;
class QAction;
namespace contour::companion {class Host;}
namespace contour::fusion {class Receiver;}
namespace contour::ui {
class CodeModel : public QAbstractListModel {
  int submitted_line_{}, paused_line_{};

public:
  QStringList lines;
  explicit CodeModel(QObject *p = nullptr) : QAbstractListModel(p) {}
  int rowCount(const QModelIndex &parent = {}) const override {
    return parent.isValid() ? 0 : int(lines.size());
  }
  QVariant data(const QModelIndex &, int role) const override;
  void set(QStringList);
  void submitted_line(int);
  void paused_line(int); // The program-stop (M0) line the job is waiting at; 0 for none.
};
struct Geometry {
  std::vector<domain::Vec3> points;
  domain::Vec3 minimum{}, maximum{};
  // Retained for lightweight 2D fixtures; production previews use XYZ points.
  QPainterPath path;
  QRectF bounds;
};
struct PreviewLayer {
  std::shared_ptr<const Geometry> geometry;
  QColor color{QStringLiteral("#E7AE74")};
  double opacity{.55};
  bool visible{true};
  QString title;
};
class Toolpath : public QWidget {
  Q_OBJECT
  std::shared_ptr<const Geometry> geometry_;
  std::shared_ptr<const Geometry> travel_;
  bool travel_visible_{true}, travel_home_confirmed_{}, travel_limits_enabled_{}, fit_job_only_{};
  bool file_open_{};
  std::vector<PreviewLayer> overlays_;
  PreviewLayer reference_layer_;
  PreviewLayer pin_layer_;
  domain::Json reference_record_ = domain::Json::object();
  domain::Vec3 tool_{};
  domain::Vec3 tool_anchor_{};
  bool tool_known_{}, tool_live_{};
  bool follow_tool_{};
  QTimer follow_refresh_;
  QWidget *generation_overlay_{};
  QLabel *generation_label_{};
  QImage raster_;
  QSize raster_size_;
  qreal raster_dpr_{};
  QTransform raster_transform_;
  double raster_yaw_{30.}, raster_pitch_{30.};
  int raster_margin_{};
  bool rendering_{}, render_again_{};
  std::uint64_t geometry_generation_{};
  double yaw_{30.}, pitch_{30.}, zoom_{1.};
  QPointF pan_, drag_point_;
  Qt::MouseButton drag_button_{Qt::NoButton};
  QTransform camera_transform() const;
  void queue_render();
  void follow_position();

public:
  explicit Toolpath(QWidget *parent = nullptr);
  static constexpr int readout_height = 32;
  void set(std::shared_ptr<const Geometry>);
  void overlays(std::vector<PreviewLayer>);
  void reference_layer(PreviewLayer);
  void pin_layer(PreviewLayer);
  const PreviewLayer &pin_layer() const noexcept { return pin_layer_; }
  const PreviewLayer &reference_layer() const noexcept { return reference_layer_; }
  void reference_record(domain::Json value) { reference_record_ = std::move(value); }
  const domain::Json &reference_record() const noexcept { return reference_record_; }
  void set_follow_tool(bool);
  bool follow_tool() const noexcept { return follow_tool_; }
  std::function<void(bool)> follow_changed;
  void set_generating(bool, const QString &detail = QString());
  const std::vector<PreviewLayer> &overlay_layers() const noexcept { return overlays_; }
  const std::shared_ptr<const Geometry> &program_geometry() const noexcept { return geometry_; }
  void machine_travel(const domain::Vec3 &minimum, const domain::Vec3 &maximum,
                      bool home_confirmed, bool limits_enabled);
  void show_machine_travel(bool);
  const std::shared_ptr<const Geometry> &travel_outline() const noexcept { return travel_; }
  QString travel_caption() const;
  void draw_empty_state(QPainter &p) const;
  // 1.14: whether a G-code file is open; the empty-view text shows only when none is.
  void set_file_open(bool open);
  void position(domain::Vec3, bool live = true);
  void position_stale();
  void center_on_tool();
  void fit();
  void fit_job();
  void view(double yaw, double pitch);
  void refresh_theme();

protected:
  void paintEvent(QPaintEvent *) override;
  void resizeEvent(QResizeEvent *) override;
  void mousePressEvent(QMouseEvent *) override;
  void mouseMoveEvent(QMouseEvent *) override;
  void mouseReleaseEvent(QMouseEvent *) override;
  void mouseDoubleClickEvent(QMouseEvent *) override;
  void wheelEvent(QWheelEvent *) override;
};
class Console : public QMainWindow {
  Q_OBJECT
public:
  Console(const service::Options &, const QString &service, const QString &resources);
  ~Console() override;
  void load_file(const QString &, const std::string &project_operation = {},
                 std::uint64_t reviewed_project_revision = 0,
                 const std::string &reviewed_operation_fingerprint = {},
                 std::optional<domain::Vec3> original_start = {},
                 const std::string &pin_pattern = {}, const QString &expected_sha256 = {});
  void smoke_screenshot(const QString &);

protected:
  bool eventFilter(QObject *, QEvent *) override;
  void closeEvent(QCloseEvent *) override;
  void resizeEvent(QResizeEvent *) override;

private:
  service::Options options_;
  QString resources_;
  ipc::Client client_;
  std::unique_ptr<fusion::Receiver> fusion_receiver_;
  std::set<std::uint64_t> fusion_pending_commands_;
  std::uint64_t fusion_after_revision_{};
  bool fusion_load_ready() const;
  QJsonObject receive_fusion(const QString &);
  void fusion_dialog();
  std::unique_ptr<companion::Host> companion_;
  QPushButton *companion_button_{};
  std::shared_ptr<const Geometry> companion_geometry_;
  domain::Json companion_points_=domain::Json::array();
  unsigned companion_geometry_version_{};
  void companion_dialog();
  domain::Json companion_display();
  domain::Json status_ = domain::Json::object();
  domain::MachineConfig config_;
  std::string source_;
  QString filename_, last_folder_;
  QStringList recent_;
  std::optional<domain::Vec3> source_start_;
  QString preview_notice_{"Load G-code, then generate its toolpath"}, last_error_;
  bool auto_preview_pending_{};
  std::optional<unsigned> recovery_line_;
  domain::Json recovery_progress_ = domain::Json::object();
  std::shared_ptr<planner::PlanArtifact> plan_;
  std::uint64_t preview_generation_{}, preview_revision_{};
  std::shared_ptr<std::atomic<bool>> cancel_preview_;
  QComboBox *mode_{}, *devices_{}, *fixture_{};
  QPushButton *connect_{}, *discover_{}, *reset_{}, *keyboard_{}, *air_{}, *soft_{}, *start_{},
      *pause_{}, *stop_{}, *generate_{}, *confirm_home_{};
  QPushButton *follow_{};
  QPushButton *persistent_stop_{};
  // One-step Undo of the latest work-zero change (1.12.0): the fixture and its offset before
  // the change; shown once the change is applied, hidden after use, a newer change, a
  // disconnect or a program start.
  struct WorkUndo {
    std::string fixture;
    domain::Vec3 before{};
    std::set<std::uint64_t> pending; // the zero's own commands still awaiting their result
    std::optional<domain::Vec3> after; // the offset that change produced; Undo needs it intact
  };
  std::optional<WorkUndo> work_undo_;
  // Auto-connect (1.12.0): the saved connection preferences, whether the one attempt was made,
  // and its command id (its refusal is one plain line, not an error).
  domain::Json auto_connect_preferences_ = domain::Json::object();
  bool auto_connect_done_{};
  std::uint64_t auto_connect_command_{};
  std::string auto_connect_refusal_;
  QPushButton *undo_work_{};
  void remember_work_zero();
  void refresh_work_undo();
  void undo_work_zero();
  QDialog *connection_dialog_{};
  QAction *connect_action_{};
  std::array<QPushButton *, 3> work_{}, machine_{};
  QLabel *banner_{}, *blocker_{}, *file_label_{}, *feed_label_{}, *program_feed_{},
      *spindle_label_{}, *phase_label_{}, *reference_label_{};
  QLabel *buffer_label_{}, *connection_label_{}, *keyboard_hint_{}, *progress_label_{};
  QLabel *timing_label_{};
  QLabel *state_chip_{}, *motion_caption_{}, *connection_dot_{};
  QLabel *pin_notice_{};
  domain::Json pin_record_ = domain::Json::object();
  std::string selected_pin_id_, loaded_pin_id_, pin_status_seen_;
  bool pin_visible_{true}, pin_loading_{};
  std::uint64_t pin_generation_{};
  std::shared_ptr<std::atomic<bool>> cancel_pin_preview_;
  QPlainTextEdit *recovery_label_{};
  QProgressBar *progress_{};
  QDoubleSpinBox *jog_feed_{}, *step_size_{}, *spindle_rpm_{};
  QSpinBox *override_{}, *from_line_{};
  QPushButton *step_mode_{};
  QPushButton *spindle_toggle_{}, *spindle_apply_{};
  QComboBox *keyboard_mode_{};
  std::uint64_t spindle_pending_{};
  bool restore_jog_focus_{};
  bool spindle_stop_after_pause_{};
  std::uint64_t spindle_stop_operation_{};
  std::uint64_t spindle_pause_command_{};
  Toolpath *path_{};
  CodeModel *code_{};
  QListView *editor_{};
  QPlainTextEdit *messages_{};
  QLineEdit *mdi_{};
  QLabel *native_label_{};
  QMainWindow *workspace_{};
  QByteArray default_layout_state_;
  QByteArray wide_layout_state_;
  bool compact_layout_{};
  double key_scale_{};
  std::vector<QWidget *> dock_panels_;
  QTabWidget *tabs_{};
  QTimer jog_timer_, flash_timer_, jog_start_timer_;
  QElapsedTimer jog_heartbeat_;
  bool flash_{}, closing_{}, loading_{}, generating_{}, jog_release_sent_{}, jog_restart_pending_{};
  bool close_prompt_open_{}, history_file_failed_{};
  // The program pause (M0) the operator has already been told about.
  // Program stop (M0): the waiting line is marked in the G-code list and Cycle Start flashes.
  int pause_marked_line_{}, pause_done_line_{};
  std::uint64_t pause_done_operation_{}, pause_scan_operation_{};
  int pause_scan_first_{-1}, pause_scan_rows_{}, pause_scan_line_{};
  QElapsedTimer resume_sent_;
  bool resume_pending_{}; // A resume was sent and the service has not answered it yet.
  unsigned run_from_line_{1};
  bool start_waiting_{};
  QPushButton *keyboard_continuous_{}, *keyboard_step_{};
  decltype(KeyboardBindings::keys) shortcut_hint_keys_{};
  bool reset_stopped_on_press_{}, following_selection_{}, display_complete_{};
  unsigned followed_line_{};
  std::uint64_t displayed_operation_{};
  std::set<int> held_;
  KeyboardInput keyboard_input_;
  std::uint64_t keyboard_step_command_{};
  QElapsedTimer telemetry_age_;
  bool telemetry_stale_{};
  QString telemetry_notice_;
  domain::Json rendered_config_;
  domain::Json event_history_ = domain::Json::array();
  std::optional<projects::Project> project_;
  std::filesystem::path project_file_;
  std::filesystem::path loaded_project_file_;
  std::string project_operation_id_;
  std::uint64_t loaded_project_revision_{};
  std::string loaded_operation_fingerprint_;
  std::shared_ptr<std::atomic<bool>> cancel_overlay_;
  std::uint64_t jog_generation_{}, jog_command_{};
  domain::Vec3 mouse_vector_{};
  // Keys pressed while the 8 ms merge timer runs. A key released before it fires still jogs:
  // the service makes a tap's short move.
  domain::Vec3 tap_vector_{};
  bool jogging_now() const;
  void build();
  void set_theme(bool light, bool persist = true);
  void update_state(const domain::Json &);
  void mark_telemetry_stale(const QString &);
  void receive(const QByteArray &);
  void log(const QString &, bool error = false);
  std::uint64_t send(domain::Json, bool priority = false);
  void generate();
  void run();
  bool plan_start_is_current() const;
  void resume_review();
  void save_panel_layout();
  void restore_panel_layout(bool defaults = false);
  void show_messages();
  void invalidate(const QString &);
  void jog_change();
  void release_jog();
  void restart_jog_if_ready();
  domain::Vec3 vector() const;
  bool text_focus() const;
  // Keyboard jog may run: the main window or the Surfacing window is in front (1.12.2).
  bool jog_window_active() const;
  void home(std::array<bool, 3>);
  void edit_work(int);
  void zero_work(int first_axis, int last_axis);
  void go_zero(const std::string &, const std::string &);
  void settings();
  void machine_setup(const QString &section = QString());
  void fixtures();
  void spindle_settings();
  void tools_settings();
  void probe_settings();
  void probe_z(); // asks once, then starts the Z touch-off with the saved settings
  void probe_progress(std::uint64_t command);
  void controller_review();
  void restore_controller_settings();
  void controller_snapshot(const domain::Json &);
  void recover();
  void restart_review();
  void vendor_tools();
  void save_history();
  void read_history();
  void read_connection_preferences();
  void save_connection_preferences();
  void update_reset_light();
  void update_start_attention();
  int program_stop_line(int first_row) const;
  void scale_keys();
  void ready_buttons();
  void focus_jog();
  void follow_line(unsigned);
  void stop_now();
  void keyboard_settings();
  void read_keyboard_preferences();
  void diagnostics_dialog();
  void project_dialog();
  void comparison_overlay();
  void pin_holes_dialog();
  void surfacing_dialog();
  void read_pin_preferences();
  void select_pin_pattern(const std::string &);
  void apply_pin_pattern(domain::Json);
  void save_pin_preferences();
  void update_pin_notice();
  bool bind_pin_run(domain::Json &);
  void toolchange_dialog();
  void retained_position_review();
};
// The Machine panel's Home line. trust: -1 disconnected, 0 missing, 1 confirmed, 2 review.
struct ReferenceNotice {
  QString text, tooltip;
  bool warning{};
};
ReferenceNotice reference_notice(int trust, bool review_ack, bool position_kept,
                                 const QString &reason);
QColor theme_color(const QColor &);
QString theme_stylesheet(const QString &);
void apply_theme(QApplication &, const QString &resources, bool light = false);
} // namespace contour::ui
