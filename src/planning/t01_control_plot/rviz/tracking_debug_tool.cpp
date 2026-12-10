#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <future>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include <QDir>
#include <QDockWidget>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QPolygon>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QStringList>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

#include <planning_interfaces/msg/tracking_sample.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel_dock_widget.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/window_manager_interface.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace t01_control_plot
{
namespace
{
using Sample = planning_interfaces::msg::TrackingSample;
using Marker = visualization_msgs::msg::Marker;
using Markers = visualization_msgs::msg::MarkerArray;
using Reload = std_srvs::srv::Trigger;
constexpr double page_seconds = 60.;
constexpr double gap_seconds = .25;
constexpr std::size_t marker_chunk_size = 128;
const QColor actual_color("#007e8a");
const QString title = QStringLiteral("Control Plot");

std::int64_t stamp(const Sample & sample)
{
  return std::int64_t(sample.header.stamp.sec) * 1000000000 + sample.header.stamp.nanosec;
}

double elapsed(const Sample & first, const Sample & sample)
{
  return (stamp(sample) - stamp(first)) * 1e-9;
}

bool continuous(const Sample & previous, const Sample & current)
{
  return previous.task_active && elapsed(previous, current) <= gap_seconds;
}

struct Run
{
  std::uint64_t id{};
  bool visible = true;
  bool complete = false;
  std::vector<Sample> samples;
  std::size_t map_segments = 0;
  std::size_t reference_samples = 0;

  double duration() const
  {
    return samples.empty() ? 0. : elapsed(samples.front(), samples.back());
  }
  QColor color(bool reference = false) const
  {
    const QStringList palette = {"#007e8a", "#b74a17", "#7043a6", "#278045",
      "#b03364", "#285eb1", "#815216", "#5f687d"};
    const auto actual = id > 0 && id <= static_cast<std::uint64_t>(palette.size()) ?
      QColor(palette.at(static_cast<int>(id - 1))) :
      QColor::fromHsv(static_cast<int>((id * 137) % 360), 178, 170);
    return reference ? QColor::fromHsv((actual.hsvHue() + 180) % 360, 220, 205) : actual;
  }
};

QString gainLabel(const Sample & sample)
{
  return QStringLiteral("Kx %1   Ky %2   Kψ %3")
    .arg(sample.kx, 0, 'g', 5).arg(sample.ky, 0, 'g', 5).arg(sample.k_yaw, 0, 'g', 5);
}

QString runLabel(const Run & run, bool recording)
{
  const auto revision = run.samples.back().route_revision;
  return QStringLiteral("#%1  Ref %2/%3  ·  %4  ·  %5  ·  %6 replans")
    .arg(run.id).arg(run.reference_samples).arg(run.samples.size()).arg(gainLabel(run.samples.front()))
    .arg(recording ? QStringLiteral("Live") : run.complete ? QStringLiteral("Done") : QStringLiteral("Partial"))
    .arg(revision > 0 ? revision - 1 : 0);
}

enum class Series {position, linear, angular, error_x, error_y, error_yaw};

double seriesValue(const Sample & sample, Series series, bool reference)
{
  switch (series) {
    case Series::linear: return reference ? sample.reference_v : sample.actual_v;
    case Series::angular: return reference ? sample.reference_w : sample.actual_w;
    case Series::error_x: return sample.error_x;
    case Series::error_y: return sample.error_y;
    case Series::error_yaw: return sample.error_yaw;
    default: return 0.;
  }
}

class Curves : public QWidget
{
public:
  Curves(QRectF world_bounds, const std::vector<Run> & runs)
  : configured_bounds_(world_bounds), world_bounds_(world_bounds), runs_(runs)
  {
    setMinimumSize(390, 385);
    setMouseTracking(true);
  }

  double duration() const
  {
    double duration = 0.;
    for (const auto & run : runs_) {
      if (run.visible) {
        duration = std::max(duration, run.duration());
      }
    }
    return duration;
  }

  void includeSample(const Sample & sample)
  {
    includePosition(sample.actual_x, sample.actual_y);
    if (sample.reference_valid) {
      includePosition(sample.reference_x, sample.reference_y);
    }
  }

  void resetHistory()
  {
    has_position_ = false;
    world_bounds_ = configured_bounds_;
    cursor_.reset();
    time_start = 0.;
  }

  bool full_run = false;
  bool errors = false;
  double time_start = 0.;

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), palette().base());
    if (errors) {
      drawTime(painter, Series::error_x, 0, QStringLiteral("Longitudinal Error (m)"));
      drawTime(painter, Series::error_y, 1, QStringLiteral("Lateral Error (m)"));
      drawTime(painter, Series::error_yaw, 2, QStringLiteral("Heading Error (rad)"));
    } else {
      drawPosition(painter);
      drawTime(painter, Series::linear, 1, QStringLiteral("Linear Velocity (m/s)"));
      drawTime(painter, Series::angular, 2, QStringLiteral("Angular Velocity (rad/s)"));
    }
  }

  void mouseMoveEvent(QMouseEvent * event) override
  {
    const QPointF point = event->localPos();
    cursor_.reset();
    for (int row = errors ? 0 : 1; row < 3; ++row) {
      const auto box = plotBox(row);
      if (box.contains(point)) {
        cursor_ = timelineStart() + (point.x() - box.left()) * timelineSpan() / box.width();
        break;
      }
    }
    update();
  }

  void leaveEvent(QEvent *) override
  {
    cursor_.reset();
    update();
  }

private:
  void includePosition(double x, double y)
  {
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return;
    }
    const QPointF point(x, y);
    if (!has_position_) {
      has_position_ = true;
      if (!world_bounds_.contains(point)) {
        world_bounds_ = QRectF(x - 10., y - 7., 20., 14.);
      }
    }
    if (!world_bounds_.contains(point)) {
      constexpr double padding = 2.;
      world_bounds_ = world_bounds_.united(QRectF(x - padding, y - padding, 2 * padding, 2 * padding));
    }
  }

  double timelineStart() const {return full_run ? 0. : time_start;}
  double timelineSpan() const
  {
    return full_run ? std::max(5., std::ceil(duration() / 5.) * 5.) : page_seconds;
  }

  QRectF plotBox(int row) const
  {
    const double row_height = height() / 3.;
    return QRectF(58, row * row_height + 21, width() - 77, row_height - 43);
  }

  using SampleIter = std::vector<Sample>::const_iterator;
  static SampleIter sampleAt(const Run & run, double time)
  {
    return std::lower_bound(run.samples.begin(), run.samples.end(), time,
      [&](const Sample & sample, double t) {return elapsed(run.samples.front(), sample) < t;});
  }

  static bool validValue(const Sample & sample, bool reference, bool error)
  {
    return error ? sample.error_valid : !reference || sample.reference_valid;
  }

  template<typename Project>
  void drawSeries(QPainter & painter, const Run & run, SampleIter first, SampleIter last,
    bool error, Project project) const
  {
    for (bool reference : {false, true}) {
      if (error && reference) {
        continue;
      }
      QPainterPath path;
      std::vector<QPointF> reference_dots;
      const Sample * previous = nullptr;
      QPointF segment_start;
      bool has_line = false;
      const auto finish_segment = [&]() {
        if (reference && previous && !has_line) {
          reference_dots.push_back(segment_start);
        }
      };
      for (auto sample = first; sample != last; ++sample) {
        const QPointF point = project(*sample, reference);
        if (!validValue(*sample, reference, error) ||
          !std::isfinite(point.x()) || !std::isfinite(point.y()))
        {
          finish_segment();
          previous = nullptr;
          continue;
        }
        if (previous && continuous(*previous, *sample)) {
          path.lineTo(point);
          has_line = has_line || point != segment_start;
        } else {
          finish_segment();
          path.moveTo(point);
          segment_start = point;
          has_line = false;
        }
        previous = &*sample;
      }
      finish_segment();
      // Put contrasting dashes on top: exact overlap still shows both strokes.
      QPen pen(run.color(reference), reference ? 2.3 : 4.0, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
      if (reference) {
        pen.setDashPattern({4.0, 3.0});
      }
      painter.setPen(pen);
      painter.drawPath(path);
      for (const auto & dot : reference_dots) {
        drawDot(painter, dot, pen.color(), true);
      }
    }
  }

  void drawDot(QPainter & painter, const QPointF & point, const QColor & color, bool reference) const
  {
    if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
      return;
    }
    painter.setPen(QPen(color, 1.5));
    painter.setBrush(reference ? QBrush(Qt::NoBrush) : QBrush(color));
    painter.drawEllipse(point, reference ? 4. : 3., reference ? 4. : 3.);
    painter.setBrush(Qt::NoBrush);
  }

  const Sample * cursorSample(const Run & run) const
  {
    if (!cursor_ || *cursor_ > run.duration()) {
      return nullptr;
    }
    const auto next = sampleAt(run, *cursor_);
    if (next == run.samples.begin() || next == run.samples.end()) {
      return next == run.samples.end() ? nullptr : &*next;
    }
    const auto previous = std::prev(next);
    return elapsed(run.samples.front(), *next) - *cursor_ <
           *cursor_ - elapsed(run.samples.front(), *previous) ? &*next : &*previous;
  }

  void drawPosition(QPainter & painter) const
  {
    const auto box = plotBox(0);
    const double scale = std::min(box.width() / world_bounds_.width(), box.height() / world_bounds_.height());
    const QPointF center = world_bounds_.center();
    const auto project = [&](double x, double y) {
      return box.center() + QPointF((x - center.x()) * scale, -(y - center.y()) * scale);
    };
    const auto position = [&](const Sample & sample, bool reference) {
      return project(reference ? sample.reference_x : sample.actual_x,
        reference ? sample.reference_y : sample.actual_y);
    };
    const auto text = palette().text().color();
    auto grid = text;
    grid.setAlpha(58);
    painter.setPen(grid);
    painter.drawRect(box);
    const double xmin = center.x() - box.width() / (2 * scale);
    const double ymin = center.y() - box.height() / (2 * scale);
    const double spacing = std::max(.5, std::ceil((box.width() / scale) / 8. * 2.) / 2.);
    for (double x = std::ceil(xmin / spacing) * spacing; x <= xmin + box.width() / scale; x += spacing) {
      const double px = project(x, center.y()).x();
      painter.setPen(grid);
      painter.drawLine(QPointF(px, box.top()), QPointF(px, box.bottom()));
      painter.setPen(text);
      painter.drawText(QRectF(px - 21, box.bottom() + 2, 42, 18), Qt::AlignHCenter, QString::number(x));
    }
    for (double y = std::ceil(ymin / spacing) * spacing; y <= ymin + box.height() / scale; y += spacing) {
      const double py = project(center.x(), y).y();
      painter.setPen(grid);
      painter.drawLine(QPointF(box.left(), py), QPointF(box.right(), py));
      painter.setPen(text);
      painter.drawText(QRectF(0, py - 8, box.left() - 4, 18), Qt::AlignRight, QString::number(y));
    }
    painter.setPen(text);
    painter.drawText(QPointF(box.left(), box.top() - 6), cursor_ ?
      QStringLiteral("Position XY (m)   ·   t = %1 s").arg(*cursor_, 0, 'f', 2) :
      QStringLiteral("Position XY (m)"));
    painter.save();
    painter.setClipRect(box);
    for (const auto & run : runs_) {
      if (!run.visible) {
        continue;
      }
      drawSeries(painter, run, run.samples.begin(), run.samples.end(), false, position);
      const auto * sample = cursor_ ? cursorSample(run) : &run.samples.back();
      if (sample) {
        drawDot(painter, position(*sample, false), run.color(), false);
        if (sample->reference_valid) {
          drawDot(painter, position(*sample, true), run.color(true), true);
        }
      }
    }
    painter.restore();
  }

  double timeBound(Series series) const
  {
    double bound = series == Series::linear ? 1.1 : series == Series::angular ? .9 : .2;
    const double tick = errors ? .01 : .1;
    for (const auto & run : runs_) {
      if (!run.visible) {
        continue;
      }
      for (const auto & sample : run.samples) {
        for (bool reference : {false, true}) {
          if ((errors && reference) || !validValue(sample, reference, errors)) {
            continue;
          }
          const double value = std::abs(seriesValue(sample, series, reference));
          if (std::isfinite(value) && value > bound) {
            bound = std::ceil(value / tick) * tick;
          }
        }
      }
    }
    return bound;
  }

  void drawTime(QPainter & painter, Series series, int row, const QString & label) const
  {
    const auto box = plotBox(row);
    const double bound = timeBound(series);
    const double left = timelineStart();
    const double span = timelineSpan();
    const auto x = [&](double t) {return box.left() + (t - left) / span * box.width();};
    const auto y = [&](double value) {return box.center().y() - value / bound * box.height() / 2.;};
    const auto text = palette().text().color();
    auto grid = text;
    grid.setAlpha(58);
    painter.setPen(grid);
    painter.drawRect(box);
    painter.drawLine(QPointF(box.left(), y(0)), QPointF(box.right(), y(0)));
    for (int i = 0; i <= 4; ++i) {
      const double time = left + i * span / 4.;
      const double px = x(time);
      painter.setPen(grid);
      painter.drawLine(QPointF(px, box.top()), QPointF(px, box.bottom()));
      painter.setPen(text);
      painter.drawText(QRectF(px - 22, box.bottom() + 2, 44, 18), Qt::AlignHCenter,
        QString::number(time, 'g', 5));
    }
    painter.setPen(text);
    painter.drawText(QPointF(box.left(), box.top() - 5), label);
    for (double value : {-bound, 0., bound}) {
      painter.drawText(QRectF(0, y(value) - 8, box.left() - 5, 18), Qt::AlignRight,
        QString::number(value, 'g', 3));
    }
    painter.save();
    painter.setClipRect(box);
    if (cursor_) {
      painter.setPen(QPen(text, 1, Qt::DotLine));
      painter.drawLine(QPointF(x(*cursor_), box.top()), QPointF(x(*cursor_), box.bottom()));
    }
    for (const auto & run : runs_) {
      if (!run.visible) {
        continue;
      }
      const auto project = [&](const Sample & sample, bool reference) {
        return QPointF(x(elapsed(run.samples.front(), sample)), y(seriesValue(sample, series, reference)));
      };
      auto first = sampleAt(run, left);
      auto last = sampleAt(run, left + span);
      if (first != run.samples.begin()) {
        --first;
      }
      if (last != run.samples.end()) {
        ++last;
      }
      drawSeries(painter, run, first, last, errors, project);
      if (const auto * sample = cursorSample(run)) {
        if (validValue(*sample, false, errors)) {
          drawDot(painter, project(*sample, false), run.color(), false);
        }
        if (!errors && sample->reference_valid) {
          drawDot(painter, project(*sample, true), run.color(true), true);
        }
      }
    }
    painter.restore();
  }

  const QRectF configured_bounds_;
  QRectF world_bounds_;
  bool has_position_ = false;
  const std::vector<Run> & runs_;
  std::optional<double> cursor_;
};

const QString runs_header = QStringLiteral(
  "run_id,complete,task_id,kx,ky,k_yaw,start_x,start_y,start_yaw,goal_valid,goal_x,goal_y,goal_yaw,"
  "end_x,end_y,end_yaw,route_revision,duration_s,sample_count");
const QString samples_header = QStringLiteral(
  "run_id,time_s,stamp_sec,stamp_nanosec,odom_sec,odom_nanosec,task_active,stationary,"
  "actual_x,actual_y,actual_z,actual_yaw,actual_v,actual_w,"
  "reference_valid,reference_x,reference_y,reference_z,reference_v,reference_w,"
  "error_valid,error_x,error_y,error_yaw,route_revision");

template<typename Write>
void writeCsv(const QString & path, const QString & header, Write rows)
{
  QSaveFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
    throw std::runtime_error(file.errorString().toStdString());
  }
  QTextStream out(&file);
  out.setRealNumberPrecision(17);
  out << header << '\n';
  rows(out);
  out.flush();
  if (out.status() != QTextStream::Ok || !file.commit()) {
    throw std::runtime_error(file.errorString().toStdString());
  }
}

void exportRuns(const QString & directory, const std::vector<Run> & runs)
{
  const QDir dir(directory);
  writeCsv(dir.filePath("samples.csv"), samples_header, [&](QTextStream & out) {
    for (const auto & run : runs) {
      for (const auto & s : run.samples) {
        out << run.id << ',' << elapsed(run.samples.front(), s) << ','
          << s.header.stamp.sec << ',' << s.header.stamp.nanosec << ','
          << s.odom_stamp.sec << ',' << s.odom_stamp.nanosec << ','
          << int(s.task_active) << ',' << int(s.stationary) << ','
          << s.actual_x << ',' << s.actual_y << ',' << s.actual_z << ',' << s.actual_yaw << ','
          << s.actual_v << ',' << s.actual_w << ',' << int(s.reference_valid) << ','
          << s.reference_x << ',' << s.reference_y << ',' << s.reference_z << ',' << s.reference_v << ','
          << s.reference_w << ',' << int(s.error_valid) << ',' << s.error_x << ',' << s.error_y << ','
          << s.error_yaw << ',' << s.route_revision << '\n';
      }
    }
  });
  writeCsv(dir.filePath("runs.csv"), runs_header, [&](QTextStream & out) {
    for (const auto & run : runs) {
      const auto & start = run.samples.front();
      const auto & end = run.samples.back();
      out << run.id << ',' << int(run.complete) << ',' << start.task_id << ',' << start.kx << ','
        << start.ky << ',' << start.k_yaw << ',' << start.actual_x << ',' << start.actual_y << ','
        << start.actual_yaw << ',' << int(start.goal_valid) << ',' << start.goal_x << ','
        << start.goal_y << ',' << start.goal_yaw << ',' << end.actual_x << ',' << end.actual_y << ','
        << end.actual_yaw << ',' << end.route_revision << ',' << run.duration() << ','
        << run.samples.size() << '\n';
    }
  });
}

class CsvRow
{
public:
  explicit CsvRow(const QStringList & cells) : cells_(cells) {}
  double real(int index) const
  {
    bool ok = false;
    const double number = cells_.at(index).toDouble(&ok);
    if (!ok || !std::isfinite(number)) {
      throw std::runtime_error("Invalid number");
    }
    return number;
  }
  std::uint64_t natural(int index) const
  {
    bool ok = false;
    const auto number = cells_.at(index).toULongLong(&ok);
    if (!ok) {
      throw std::runtime_error("Invalid unsigned integer");
    }
    return number;
  }
  bool boolean(int index) const
  {
    const auto value = natural(index);
    if (value > 1) {
      throw std::runtime_error("Invalid boolean");
    }
    return value != 0;
  }
  builtin_interfaces::msg::Time time(int sec_index) const
  {
    bool ok = false;
    builtin_interfaces::msg::Time stamp;
    stamp.sec = cells_.at(sec_index).toInt(&ok);
    const auto nanos = natural(sec_index + 1);
    if (!ok || nanos >= 1000000000) {
      throw std::runtime_error("Invalid timestamp");
    }
    stamp.nanosec = static_cast<std::uint32_t>(nanos);
    return stamp;
  }

private:
  const QStringList & cells_;
};

template<typename Read>
void readCsv(const QString & path, const QString & header, Read consume)
{
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
    throw std::runtime_error(file.errorString().toStdString());
  }
  QTextStream in(&file);
  if (in.readLine() != header) {
    throw std::runtime_error(QFileInfo(file).fileName().toStdString() + ": unexpected columns");
  }
  const int column_count = header.count(',') + 1;
  for (int line = 2; !in.atEnd(); ++line) {
    try {
      const auto cells = in.readLine().split(',');
      if (cells.size() != column_count) {
        throw std::runtime_error("Unexpected number of fields");
      }
      consume(CsvRow(cells));
    } catch (const std::exception & error) {
      throw std::runtime_error(QStringLiteral("%1:%2: %3").arg(QFileInfo(file).fileName())
        .arg(line).arg(QString::fromUtf8(error.what())).toStdString());
    }
  }
}

std::vector<Run> importRuns(const QString & directory)
{
  const QDir dir(directory);
  struct Metadata {
    std::size_t index;
    std::uint64_t sample_count;
    Sample sample;
  };
  std::unordered_map<std::uint64_t, Metadata> metadata;
  std::vector<Run> runs;
  readCsv(dir.filePath("runs.csv"), runs_header, [&](const CsvRow & row) {
    const auto id = row.natural(0);
    Sample sample;
    sample.header.frame_id = "world";
    sample.task_id = row.natural(2);
    sample.kx = row.real(3);
    sample.ky = row.real(4);
    sample.k_yaw = row.real(5);
    sample.goal_valid = row.boolean(9);
    sample.goal_x = row.real(10);
    sample.goal_y = row.real(11);
    sample.goal_yaw = row.real(12);
    const auto count = row.natural(18);
    if (id == 0 || count == 0 || !metadata.emplace(id, Metadata{runs.size(), count, sample}).second) {
      throw std::runtime_error("Invalid or repeated run ID");
    }
    runs.push_back(Run{id, true, row.boolean(1), {}, 0});
  });
  readCsv(dir.filePath("samples.csv"), samples_header, [&](const CsvRow & row) {
    const auto entry = metadata.find(row.natural(0));
    if (entry == metadata.end()) {
      throw std::runtime_error("Unknown run ID");
    }
    auto & run = runs[entry->second.index];
    auto sample = entry->second.sample;
    sample.header.stamp = row.time(2);
    sample.odom_stamp = row.time(4);
    sample.task_active = row.boolean(6);
    sample.stationary = row.boolean(7);
    sample.actual_x = row.real(8);
    sample.actual_y = row.real(9);
    sample.actual_z = row.real(10);
    sample.actual_yaw = row.real(11);
    sample.actual_v = row.real(12);
    sample.actual_w = row.real(13);
    sample.reference_valid = row.boolean(14);
    sample.reference_x = row.real(15);
    sample.reference_y = row.real(16);
    sample.reference_z = row.real(17);
    sample.reference_v = row.real(18);
    sample.reference_w = row.real(19);
    sample.error_valid = row.boolean(20);
    sample.error_x = row.real(21);
    sample.error_y = row.real(22);
    sample.error_yaw = row.real(23);
    sample.route_revision = row.natural(24);
    if ((!run.samples.empty() && stamp(sample) <= stamp(run.samples.back())) ||
      run.samples.size() >= entry->second.sample_count)
    {
      throw std::runtime_error("Out-of-order or excess samples");
    }
    run.samples.push_back(std::move(sample));
  });
  if (runs.empty() || !std::all_of(runs.begin(), runs.end(), [&](const Run & run) {
      return run.samples.size() == metadata.at(run.id).sample_count;
    }))
  {
    throw std::runtime_error("Run sample counts do not match");
  }
  return runs;
}

struct Inbox
{
  std::mutex mutex;
  std::deque<Sample> samples;
};

QRectF mapBounds(const rclcpp::Node::SharedPtr & node)
{
  const std::string parameter = "tracking_plots.map_bounds";
  const auto bounds = node->has_parameter(parameter) ? node->get_parameter(parameter).as_double_array() :
    node->declare_parameter<std::vector<double>>(parameter, {-45., -8., 20., 20.});
  if (bounds.size() != 4 ||
    !std::all_of(bounds.begin(), bounds.end(), [](double value) {return std::isfinite(value);}) ||
    bounds[2] <= bounds[0] || bounds[3] <= bounds[1])
  {
    return QRectF(-45., -8., 65., 28.);
  }
  return QRectF(QPointF(bounds[0], bounds[1]), QPointF(bounds[2], bounds[3]));
}

class TrackingWidget : public QWidget
{
public:
  explicit TrackingWidget(const rclcpp::Node::SharedPtr & node)
  : marker_pub_(node->create_publisher<Markers>("/sim/tracking_debug/markers", 1)),
    reload_client_(node->create_client<Reload>("/local_node/reload_tracking_gains")),
    inbox_(std::make_shared<Inbox>()), curves_(mapBounds(node), runs_)
  {
    auto layout = new QVBoxLayout(this);
    auto legend = new QLabel(QStringLiteral("Actual: solid   ·   Reference: dashed or hollow dot"));
    legend->setWordWrap(true);
    layout->addWidget(legend);
    layout->addWidget(&curves_, 1);
    timeline_.setOrientation(Qt::Horizontal);
    timeline_.setToolTip(QStringLiteral("Scroll the shared time axis"));
    timeline_.setPageStep(page_seconds);
    timeline_.hide();
    layout->addWidget(&timeline_);
    run_list_.setMaximumHeight(86);
    run_list_.setToolTip(QStringLiteral("Check runs to overlay. Ref = valid reference samples / total samples."));
    run_list_.setSelectionMode(QAbstractItemView::NoSelection);
    run_list_.hide();
    layout->addWidget(&run_list_);
    status_.setText(QStringLiteral("Waiting for a T01 navigation task"));
    status_.setWordWrap(true);
    layout->addWidget(&status_);
    notice_.setWordWrap(true);
    notice_.hide();
    layout->addWidget(&notice_);
    auto view_controls = new QHBoxLayout;
    auto full_run = new QPushButton(QStringLiteral("Full Run"));
    full_run->setCheckable(true);
    full_run->setChecked(true);
    curves_.full_run = true;
    auto errors = new QPushButton(QStringLiteral("Errors"));
    errors->setCheckable(true);
    auto clear = new QPushButton(QStringLiteral("Clear"));
    view_controls->addWidget(full_run);
    view_controls->addWidget(errors);
    view_controls->addStretch();
    view_controls->addWidget(clear);
    layout->addLayout(view_controls);
    auto actions = new QHBoxLayout;
    auto load = new QPushButton(QStringLiteral("Import CSV"));
    export_.setEnabled(false);
    reload_.setEnabled(false);
    actions->addWidget(&reload_);
    actions->addStretch();
    actions->addWidget(load);
    actions->addWidget(&export_);
    layout->addLayout(actions);

    connect(&timeline_, &QScrollBar::valueChanged, this, [this](int start) {
      curves_.time_start = start;
      curves_.update();
    });
    connect(full_run, &QPushButton::toggled, this, [this](bool checked) {
      curves_.full_run = checked;
      updateTimeline();
      curves_.update();
    });
    connect(errors, &QPushButton::toggled, this, [this](bool checked) {
      curves_.errors = checked;
      curves_.update();
    });
    connect(&run_list_, &QListWidget::itemChanged, this, [this](QListWidgetItem * item) {
      runs_[static_cast<std::size_t>(run_list_.row(item))].visible = item->checkState() == Qt::Checked;
      clearMap();
      updatePlots();
    });
    connect(clear, &QPushButton::clicked, this, [this] {clearHistory();});
    connect(load, &QPushButton::clicked, this, [this] {loadCsv();});
    connect(&export_, &QPushButton::clicked, this, [this] {saveCsv();});
    connect(&reload_, &QPushButton::clicked, this, [this] {reloadGains();});
    subscription_ = node->create_subscription<Sample>(
      "/planning/tracking_debug", rclcpp::QoS(100).best_effort(),
      [inbox = inbox_](Sample::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        inbox->samples.push_back(*message);
      });
    connect(&refresh_, &QTimer::timeout, this, [this] {refresh();});
    refresh_.start(100);
  }

  void setMapVisible(bool visible)
  {
    map_visible_ = visible;
    if (visible) {
      updatePlots();
    } else {
      clearMap();
    }
  }

private:
  using Clock = std::chrono::steady_clock;
  void setNotice(const QString & message)
  {
    notice_.setText(message);
    notice_.setVisible(!message.isEmpty());
  }

  void clearHistory()
  {
    {
      std::lock_guard<std::mutex> lock(inbox_->mutex);
      inbox_->samples.clear();
    }
    if (latest_ && latest_->task_active) {
      skip_task_ = latest_->task_id;  // Do not record a partial run when clearing during a test.
    }
    runs_.clear();
    live_.reset();
    next_id_ = 1;
    curves_.resetHistory();
    timeline_.setValue(0);
    run_list_.clear();
    run_list_.hide();
    export_.setEnabled(false);
    setNotice({});
    clearMap();
    updatePlots();
    updateStatus();
  }

  void clearMap()
  {
    Markers markers;
    Marker clear;
    clear.header.frame_id = "world";
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(clear);
    marker_pub_->publish(markers);
    for (auto & run : runs_) {
      run.map_segments = 0;
    }
  }

  void updateTimeline()
  {
    timeline_.setRange(0, std::max(0, static_cast<int>(std::ceil(curves_.duration() - page_seconds))));
    timeline_.setVisible(!curves_.full_run && timeline_.maximum() > 0);
  }

  void updatePlots()
  {
    updateTimeline();
    if (map_visible_) {
      drawMap();
    }
    curves_.update();
  }

  static bool containsId(const std::vector<Run> & runs, std::uint64_t id)
  {
    return std::any_of(runs.begin(), runs.end(), [id](const Run & run) {return run.id == id;});
  }

  void addRun(Run run, const std::vector<Run> * imported = nullptr)
  {
    if (run.id == 0 || containsId(runs_, run.id)) {
      // Leave any unclaimed IDs for the remaining runs in the same CSV import.
      while (next_id_ == 0 || containsId(runs_, next_id_) ||
        (imported && containsId(*imported, next_id_)))
      {
        ++next_id_;
      }
      run.id = next_id_++;
    }
    run.reference_samples = 0;
    for (const auto & sample : run.samples) {
      curves_.includeSample(sample);
      run.reference_samples += sample.reference_valid;
    }
    QPixmap swatch(24, 16);
    swatch.fill(Qt::transparent);
    QPainter legend(&swatch);
    legend.setPen(QPen(run.color(), 3., Qt::SolidLine, Qt::FlatCap));
    legend.drawLine(1, 4, 23, 4);
    QPen reference(run.color(true), 2., Qt::SolidLine, Qt::FlatCap);
    reference.setDashPattern({3., 2.});
    legend.setPen(reference);
    legend.drawLine(1, 12, 23, 12);
    legend.end();
    const QSignalBlocker block(run_list_);
    auto * item = new QListWidgetItem(QIcon(swatch), runLabel(run, false), &run_list_);
    item->setCheckState(run.visible ? Qt::Checked : Qt::Unchecked);
    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
    runs_.push_back(std::move(run));
    run_list_.show();
    export_.setEnabled(true);
  }

  void updateRunLabel(std::size_t index)
  {
    auto * item = run_list_.item(static_cast<int>(index));
    const auto text = runLabel(runs_[index], live_ == index);
    if (item->text() != text) {
      const QSignalBlocker block(run_list_);
      item->setText(text);
    }
  }

  bool capture(const Sample & sample)
  {
    const bool restarted = latest_ && stamp(sample) < stamp(*latest_);
    latest_ = sample;
    latest_received_ = Clock::now();
    bool changed = false;
    if (skip_task_ && (restarted || !sample.task_active || sample.task_id != *skip_task_)) {
      skip_task_.reset();
    }
    if (live_ && (restarted || sample.task_id != runs_[*live_].samples.front().task_id)) {
      const auto index = *live_;
      live_.reset();
      updateRunLabel(index);  // No terminal sample was received for this run.
      changed = true;
    }
    if (live_) {
      const auto index = *live_;
      auto & run = runs_[index];
      if (stamp(sample) <= stamp(run.samples.back())) {
        return changed;
      }
      run.samples.push_back(sample);
      run.reference_samples += sample.reference_valid;
      curves_.includeSample(sample);
      if (!sample.task_active) {
        run.complete = true;
        live_.reset();
      }
      updateRunLabel(index);
      return true;
    }
    if (!skip_task_ && sample.task_active) {
      addRun(Run{0, true, false, {sample}, 0});
      live_ = runs_.size() - 1;
      updateRunLabel(*live_);
      return true;
    }
    return changed;
  }

  void updateStatus()
  {
    if (!latest_ || Clock::now() - latest_received_ > std::chrono::seconds(2)) {
      status_.setText(QStringLiteral("Waiting for live T01 tracking data"));
      reload_.setEnabled(false);
      return;
    }
    const auto mode = latest_->task_active ?
      (latest_->reference_valid ? QStringLiteral("Tracking") : QStringLiteral("Waiting or braking (no reference)")) :
      latest_->stationary ? QStringLiteral("Stopped") : QStringLiteral("Waiting for standstill");
    status_.setText(QStringLiteral("%1  ·  %2").arg(mode).arg(gainLabel(*latest_)));
    reload_.setEnabled(!reload_request_ && !latest_->task_active && latest_->stationary &&
      reload_client_->service_is_ready());
  }

  void refresh()
  {
    std::deque<Sample> updates;
    {
      std::lock_guard<std::mutex> lock(inbox_->mutex);
      updates.swap(inbox_->samples);
    }
    bool changed = false;
    for (const auto & sample : updates) {
      changed = capture(sample) || changed;
    }
    if (reload_request_) {
      if (reload_request_->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const auto reply = reload_request_->get();
        setNotice(QStringLiteral("%1 %2").arg(reply->success ? QStringLiteral("Loaded:") :
          QStringLiteral("Reload rejected:")).arg(QString::fromStdString(reply->message)));
        reload_request_.reset();
      } else if (Clock::now() > reload_deadline_) {
        reload_client_->remove_pending_request(reload_request_->request_id);
        reload_request_.reset();
        setNotice(QStringLiteral("No reload response. Check the reported gains before starting another run."));
      }
    }
    updateStatus();
    if (changed) {
      updatePlots();
    }
  }

  void reloadGains()
  {
    if (reload_request_ || !reload_client_->service_is_ready()) {
      return;
    }
    reload_request_.emplace(reload_client_->async_send_request(std::make_shared<Reload::Request>()));
    reload_deadline_ = Clock::now() + std::chrono::seconds(5);
    reload_.setEnabled(false);
    setNotice(QStringLiteral("Loading tracking gains from the robot's local.yaml…"));
  }

  void saveCsv()
  {
    const auto directory = QFileDialog::getExistingDirectory(this, QStringLiteral("Export runs.csv and samples.csv"));
    if (directory.isEmpty()) {
      return;
    }
    const QDir dir(directory);
    if (dir.exists("runs.csv") || dir.exists("samples.csv")) {
      setNotice(QStringLiteral("Choose a directory without runs.csv or samples.csv to keep previous exports."));
      return;
    }
    try {
      exportRuns(directory, runs_);
      setNotice(QStringLiteral("Exported %1 runs to %2").arg(runs_.size()).arg(directory));
    } catch (const std::exception & error) {
      setNotice(QStringLiteral("Export failed: %1").arg(QString::fromUtf8(error.what())));
    }
  }

  void loadCsv()
  {
    const auto directory = QFileDialog::getExistingDirectory(this, QStringLiteral("Import runs.csv and samples.csv"));
    if (directory.isEmpty()) {
      return;
    }
    try {
      auto imported = importRuns(directory);
      const auto count = imported.size();
      for (auto & run : imported) {
        addRun(std::move(run), &imported);
      }
      updatePlots();
      setNotice(QStringLiteral("Imported %1 runs").arg(count));
    } catch (const std::exception & error) {
      setNotice(QStringLiteral("Import failed: %1").arg(QString::fromUtf8(error.what())));
    }
  }

  void drawMap()
  {
    Markers markers;
    for (auto & run : runs_) {
      drawRunMarkers(run, markers);
    }
    if (!markers.markers.empty()) {
      marker_pub_->publish(markers);
    }
  }

  static void drawRunMarkers(Run & run, Markers & markers)
  {
    if (!run.visible || run.samples.size() < 2) {
      return;
    }
    const auto & samples = run.samples;
    auto line = [&](std::size_t chunk, bool reference) {
      const auto color = run.color(reference);
      Marker marker;
      marker.header.frame_id = samples.back().header.frame_id;
      marker.ns = "run_" + std::to_string(run.id) + (reference ? "_reference" : "_actual");
      marker.id = static_cast<int>(chunk);
      marker.type = Marker::LINE_LIST;
      marker.pose.orientation.w = 1.;
      marker.scale.x = reference ? .06 : .08;
      marker.color.r = color.redF();
      marker.color.g = color.greenF();
      marker.color.b = color.blueF();
      marker.color.a = 1.;
      return marker;
    };
    auto point = [](const Sample & sample, bool reference) {
      geometry_msgs::msg::Point p;
      p.x = reference ? sample.reference_x : sample.actual_x;
      p.y = reference ? sample.reference_y : sample.actual_y;
      // Give coincident RViz lines a small rendering-only height separation.
      p.z = (reference ? sample.reference_z : sample.actual_z) + .28;
      return p;
    };
    const std::size_t segments = samples.size() - 1;
    if (segments == run.map_segments) {
      return;
    }
    for (std::size_t chunk = run.map_segments / marker_chunk_size; chunk * marker_chunk_size < segments; ++chunk) {
      auto actual = line(chunk, false);
      auto reference = line(chunk, true);
      double arc = 0.;
      const auto end = std::min(segments, (chunk + 1) * marker_chunk_size);
      for (std::size_t i = chunk * marker_chunk_size; i < end; ++i) {
        const auto & a = samples[i];
        const auto & b = samples[i + 1];
        if (!continuous(a, b)) {
          arc = 0.;
          continue;
        }
        actual.points.push_back(point(a, false));
        actual.points.push_back(point(b, false));
        if (!a.reference_valid || !b.reference_valid) {
          arc = 0.;
          continue;
        }
        const auto start = point(a, true);
        const auto stop = point(b, true);
        const double length = std::hypot(stop.x - start.x, stop.y - start.y);
        if (!std::isfinite(length)) {
          arc = 0.;
          continue;
        }
        constexpr double dash = .15;
        auto interpolate = [&](double distance) {
          const double u = distance / length;
          auto p = start;
          p.x += u * (stop.x - start.x);
          p.y += u * (stop.y - start.y);
          p.z += u * (stop.z - start.z);
          return p;
        };
        for (double offset = 0.; offset < length;) {
          const double band = std::floor((arc + offset + 1e-9) / dash);
          const double next = std::min(length, (band + 1.) * dash - arc);
          if (next <= offset) {
            break;
          }
          if (std::fmod(band, 2.) == 0.) {
            reference.points.push_back(interpolate(offset));
            reference.points.push_back(interpolate(next));
          }
          offset = next;
        }
        arc += length;
      }
      for (auto * marker : {&actual, &reference}) {
        marker->action = marker->points.empty() ? Marker::DELETE : Marker::ADD;
        markers.markers.push_back(std::move(*marker));
      }
    }
    run.map_segments = segments;
  }

  rclcpp::Publisher<Markers>::SharedPtr marker_pub_;
  rclcpp::Client<Reload>::SharedPtr reload_client_;
  std::optional<rclcpp::Client<Reload>::FutureAndRequestId> reload_request_;
  Clock::time_point reload_deadline_, latest_received_;
  std::shared_ptr<Inbox> inbox_;
  std::vector<Run> runs_;
  Curves curves_;
  QScrollBar timeline_;
  QListWidget run_list_;
  QLabel status_, notice_;
  QPushButton reload_{QStringLiteral("Reload Gains")}, export_{QStringLiteral("Export CSV")};
  QTimer refresh_;
  rclcpp::Subscription<Sample>::SharedPtr subscription_;
  std::optional<std::size_t> live_;
  std::optional<Sample> latest_;
  std::optional<std::uint64_t> skip_task_;
  std::uint64_t next_id_ = 1;
  bool map_visible_ = false;
};
}  // namespace

class TrackingDebugTool : public rviz_common::Tool
{
public:
  ~TrackingDebugTool() override
  {
    if (dock_) {
      if (widget_) {
        widget_->setMapVisible(false);
      }
      delete dock_;
    } else {
      delete widget_;
    }
  }

  void onInitialize() override
  {
    setName(title);
    QPixmap icon(24, 24);
    icon.fill(Qt::transparent);
    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(actual_color, 2));
    painter.drawPolyline(QPolygon(QVector<QPoint>{QPoint(2, 18), QPoint(7, 11), QPoint(11, 15),
      QPoint(16, 5), QPoint(22, 8)}));
    setIcon(QIcon(icon));
    prepareWidget();
  }

  void activate() override
  {
    if (dock_) {
      dock_->setVisible(!dock_->isVisible());
    } else if (auto * manager = context_->getWindowManager(); manager && prepareWidget()) {
      dock_ = manager->addPane(title, widget_, Qt::RightDockWidgetArea);
      connect(dock_, &QDockWidget::visibilityChanged, widget_, [this](bool visible) {
        if (widget_) {
          widget_->setMapVisible(visible);
        }
      });
      dock_->show();
      widget_->setMapVisible(dock_->isVisible());
    }
    QTimer::singleShot(0, this, [this] {
      auto * manager = context_->getToolManager();
      auto * default_tool = manager->getDefaultTool();
      // RViz reactivates a tool even when it is already selected.
      if (default_tool && default_tool != this && manager->getCurrentTool() == this) {
        manager->setCurrentTool(default_tool);
      }
    });
  }

  void deactivate() override {}

private:
  bool prepareWidget()
  {
    if (!widget_) {
      const auto abstraction = context_->getRosNodeAbstraction().lock();
      if (abstraction) {
        widget_ = new TrackingWidget(abstraction->get_raw_node());
      }
    }
    return bool(widget_);
  }

  QPointer<rviz_common::PanelDockWidget> dock_;
  QPointer<TrackingWidget> widget_;
};
}  // namespace t01_control_plot

PLUGINLIB_EXPORT_CLASS(t01_control_plot::TrackingDebugTool, rviz_common::Tool)
