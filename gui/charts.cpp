#include "charts.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QToolTip>
#include <algorithm>
#include <cmath>

namespace
{

constexpr int kGridCols = 16;

struct Theme
{
  QColor              surface, text, text2, grid, series, highlight;
  std::vector<QColor> v_ramp;  // From near zero, close to the surface, to the maximum
};

const Theme&
theme(const QWidget& _widget)
{
  static const std::vector<QColor> v_ramp = {"#cce3fd",
                                             "#b6d5f8",
                                             "#9dc8f7",
                                             "#84b9f3",
                                             "#6aabf1",
                                             "#519ced",
                                             "#338ced",
                                             "#257de0",
                                             "#2370cd",
                                             "#1b64be",
                                             "#1757ac",
                                             "#0f4a96",
                                             "#0e3d7e"};
  static const Theme               light  = {"#ffffff", "#191919", "#666666", "#e2e2e2", "#257de0", "#f47230", v_ramp};
  static const Theme               dark   = {"#191919",
                                             "#efefef",
                                             "#9c9c9c",
                                             "#383838",
                                             "#338ced",
                                             "#e76624",
                                             std::vector<QColor>(v_ramp.rbegin(), v_ramp.rend())};

  return _widget.palette().color(QPalette::Window).lightness() < 128 ? dark : light;
}

QColor
rampColor(const Theme& _theme, const double _ratio)
{
  const double  pos = std::min(1., std::max(0., _ratio)) * (_theme.v_ramp.size() - 1);
  const size_t  idx = std::min(static_cast<size_t>(pos), _theme.v_ramp.size() - 2);
  const double  t   = pos - idx;
  const QColor &a = _theme.v_ramp[idx], &b = _theme.v_ramp[idx + 1];
  return QColor::fromRgbF(a.redF() + t * (b.redF() - a.redF()),
                          a.greenF() + t * (b.greenF() - a.greenF()),
                          a.blueF() + t * (b.blueF() - a.blueF()));
}

double
median(std::vector<double> _v_vals)
{
  std::nth_element(_v_vals.begin(), _v_vals.begin() + _v_vals.size() / 2, _v_vals.end());
  return _v_vals[_v_vals.size() / 2];
}

// Step of 1, 2 or 5 x 10^n such that the maximum is reached in at most _nb_steps
double
niceStep(const double _max, const int _nb_steps)
{
  const double raw = std::max(_max, 1e-9) / _nb_steps;
  const double mag = std::pow(10., std::floor(std::log10(raw)));
  for (const double mult : {1., 2., 5.})
  {
    if (mult * mag >= raw * (1. - 1e-9))
    {
      return mult * mag;
    }
  }
  return 10. * mag;
}

void
drawEmpty(QPainter& _painter, const QRect& _rect, const Theme& _theme)
{
  _painter.setPen(_theme.text2);
  _painter.drawText(_rect, Qt::AlignCenter, "Run a calibration to see this chart");
}

void
drawTitle(QPainter& _painter, const QWidget& _widget, const Theme& _theme, const QString& _title)
{
  QFont font = _widget.font();
  font.setBold(true);
  _painter.setFont(font);
  _painter.setPen(_theme.text);
  _painter.drawText(QRect(12, 6, _widget.width() - 24, 20), Qt::AlignLeft | Qt::AlignVCenter, _title);
  _painter.setFont(_widget.font());
}

}  // namespace

ImageGridMap::ImageGridMap(const Mode _mode, QWidget* _parent)
    : QWidget(_parent)
    , m_mode(_mode)
{
  setMouseTracking(true);
  setMinimumSize(280, 200);
}

void
ImageGridMap::setData(const cv::Size& _img_size, const std::vector<CornerSample>& _v_samples)
{
  m_img_size  = _img_size;
  m_v_samples = _v_samples;
  m_max_value = 0.;
  m_rows
      = _img_size.area() > 0
            ? std::max(
                  1, static_cast<int>(std::lround(static_cast<double>(kGridCols) * _img_size.height / _img_size.width)))
            : 0;
  m_v_cells.assign(m_rows * kGridCols, Cell());

  std::vector<std::vector<double>> v_dx(m_v_cells.size()), v_dy(m_v_cells.size()), v_norm(m_v_cells.size());
  for (const auto& sample : m_v_samples)
  {
    const int col
        = std::min(kGridCols - 1, std::max(0, static_cast<int>((sample.px.x + 0.5) * kGridCols / m_img_size.width)));
    const int row
        = std::min(m_rows - 1, std::max(0, static_cast<int>((sample.px.y + 0.5) * m_rows / m_img_size.height)));
    const int idx = row * kGridCols + col;
    v_dx[idx].push_back(sample.err.x);
    v_dy[idx].push_back(sample.err.y);
    v_norm[idx].push_back(std::hypot(sample.err.x, sample.err.y));
  }

  for (size_t i = 0; i < m_v_cells.size(); ++i)
  {
    Cell& cell = m_v_cells[i];
    cell.count = static_cast<int>(v_norm[i].size());
    if (cell.count > 0)
    {
      cell.value   = m_mode == Mode::Coverage ? cell.count : median(v_norm[i]);
      cell.med_err = cv::Point2d(median(v_dx[i]), median(v_dy[i]));
      m_max_value  = std::max(m_max_value, cell.value);
    }
  }
  update();
}

double
ImageGridMap::coveredRatio() const
{
  const auto nb = std::count_if(m_v_cells.begin(), m_v_cells.end(), [](const Cell& _cell) { return _cell.count > 0; });
  return m_v_cells.empty() ? 0. : static_cast<double>(nb) / m_v_cells.size();
}

QRectF
ImageGridMap::imageArea() const
{
  const QRectF area = QRectF(rect()).adjusted(12., 32., -84., -30.);
  const double zoom = std::min(area.width() / m_img_size.width, area.height() / m_img_size.height);
  return QRectF(area.topLeft(), QSizeF(m_img_size.width * zoom, m_img_size.height * zoom));
}

QRectF
ImageGridMap::cellArea(const int _idx) const
{
  const QRectF area = imageArea();
  const double w = area.width() / kGridCols, h = area.height() / m_rows;
  return QRectF(area.left() + (_idx % kGridCols) * w, area.top() + (_idx / kGridCols) * h, w, h);
}

void
ImageGridMap::paintEvent(QPaintEvent*)
{
  const Theme& colors = theme(*this);
  QPainter     painter(this);
  painter.fillRect(rect(), colors.surface);
  if (m_v_samples.empty())
  {
    drawEmpty(painter, rect(), colors);
    return;
  }

  const bool is_coverage = m_mode == Mode::Coverage;
  drawTitle(painter,
            *this,
            colors,
            is_coverage ? "Number of corners over the image" : "Median reprojection error over the image (px)");
  painter.setRenderHint(QPainter::Antialiasing);

  const QRectF area = imageArea();
  for (size_t i = 0; i < m_v_cells.size(); ++i)
  {
    if (m_v_cells[i].count > 0)
    {
      painter.fillRect(cellArea(static_cast<int>(i)).adjusted(1., 1., -1., -1.),
                       rampColor(colors, m_v_cells[i].value / m_max_value));
    }
  }
  painter.setPen(QPen(colors.text2, 1.));
  painter.drawRect(area);

  QString      caption;
  const double zoom = area.width() / m_img_size.width;
  if (is_coverage)
  {
    caption = "Dots: corners of the selected view. Empty cells: no corner.";
    painter.setPen(QPen(colors.surface, 1.));
    painter.setBrush(colors.highlight);
    for (const auto& sample : m_v_samples)
    {
      if (sample.selected)
      {
        painter.drawEllipse(area.topLeft() + zoom * QPointF(sample.px.x + 0.5, sample.px.y + 0.5), 4., 4.);
      }
    }
  }
  else
  {
    // Median errors that point to the same direction in an area reveal a distortion that is not modeled
    double max_arrow = 1e-9;
    for (const auto& cell : m_v_cells)
    {
      max_arrow = std::max(max_arrow, std::hypot(cell.med_err.x, cell.med_err.y));
    }
    const double scale = 0.9 * area.width() / kGridCols / max_arrow;
    for (size_t i = 0; i < m_v_cells.size(); ++i)
    {
      const Cell& cell = m_v_cells[i];
      if (cell.count == 0)
      {
        continue;
      }
      const QPointF start = cellArea(static_cast<int>(i)).center(),
                    end   = start + scale * QPointF(cell.med_err.x, cell.med_err.y);
      // The line is outlined to remain visible on all the colors of the cells
      for (const auto& pen : {QPen(colors.surface, 4., Qt::SolidLine, Qt::RoundCap),
                              QPen(colors.highlight, 2., Qt::SolidLine, Qt::RoundCap)})
      {
        painter.setPen(pen);
        painter.setBrush(pen.color());
        painter.drawLine(start, end);
        painter.drawEllipse(start, 1.5, 1.5);
      }
    }
    caption = QString("Lines: direction of the median error, from the dot (longest: %1 px).").arg(max_arrow, 0, 'f', 3);
  }
  painter.setPen(colors.text2);
  painter.drawText(QRectF(area.left(), area.bottom() + 6., width() - 2. * area.left(), 20.),
                   Qt::AlignLeft | Qt::AlignVCenter,
                   caption);

  // Color scale
  const QRectF    bar(area.right() + 14., area.top(), 12., area.height());
  QLinearGradient gradient(bar.bottomLeft(), bar.topLeft());
  for (int i = 0; i <= 12; ++i)
  {
    gradient.setColorAt(i / 12., rampColor(colors, i / 12.));
  }
  painter.fillRect(bar, gradient);
  const auto drawValue = [&](const double _y, const QString& _text) {
    painter.drawText(QRectF(bar.right() + 5., _y - 8., 60., 16.), Qt::AlignLeft | Qt::AlignVCenter, _text);
  };
  drawValue(bar.top() + 6., QString::number(m_max_value, 'f', is_coverage ? 0 : 3));
  drawValue(bar.bottom() - 6., "0");
}

void
ImageGridMap::mouseMoveEvent(QMouseEvent* _event)
{
  QString tip;
  for (size_t i = 0; !m_v_samples.empty() && i < m_v_cells.size(); ++i)
  {
    if (cellArea(static_cast<int>(i)).contains(_event->pos()))
    {
      const Cell& cell = m_v_cells[i];
      tip              = QString("%1 corner(s)").arg(cell.count);
      if (m_mode == Mode::Error && cell.count > 0)
      {
        tip += QString("\nMedian error: %1 px\nMedian dx: %2, dy: %3")
                   .arg(cell.value, 0, 'f', 3)
                   .arg(cell.med_err.x, 0, 'f', 3)
                   .arg(cell.med_err.y, 0, 'f', 3);
      }
      break;
    }
  }
  QToolTip::showText(mapToGlobal(_event->pos()), tip, this);
}

ErrorScatter::ErrorScatter(QWidget* _parent)
    : QWidget(_parent)
{
  setMinimumSize(240, 240);
}

void
ErrorScatter::setData(const std::vector<CornerSample>& _v_samples)
{
  m_v_samples  = _v_samples;
  m_nb_outside = 0;
  if (!m_v_samples.empty())
  {
    // The axes are chosen without the largest errors, as a single outlier would squash the other ones
    std::vector<double> v_abs;
    for (const auto& sample : m_v_samples)
    {
      v_abs.push_back(std::max(std::abs(sample.err.x), std::abs(sample.err.y)));
    }
    std::sort(v_abs.begin(), v_abs.end());
    const double max_err = 1.1 * v_abs[static_cast<size_t>(0.98 * (v_abs.size() - 1))];
    m_step               = niceStep(max_err, 3);
    m_nb_steps           = std::max(1, static_cast<int>(std::ceil(max_err / m_step - 1e-9)));

    const double limit = m_step * m_nb_steps;
    m_nb_outside       = static_cast<int>(
        std::count_if(v_abs.begin(), v_abs.end(), [&](const double _err) { return !(_err <= limit); }));
  }
  update();
}

void
ErrorScatter::paintEvent(QPaintEvent*)
{
  const Theme& colors = theme(*this);
  QPainter     painter(this);
  painter.fillRect(rect(), colors.surface);
  if (m_v_samples.empty())
  {
    drawEmpty(painter, rect(), colors);
    return;
  }
  drawTitle(painter, *this, colors, "Reprojection errors (px)");
  painter.setRenderHint(QPainter::Antialiasing);

  const QRectF space = QRectF(rect()).adjusted(52., 34., -14., -60.);
  const double size  = std::min(space.width(), space.height());
  const QRectF area(space.left() + (space.width() - size) / 2., space.top(), size, size);
  const double limit = m_step * m_nb_steps;
  const auto   toWidget
      = [&](const double _x, const double _y) { return area.center() + QPointF(_x, _y) * (size / 2. / limit); };
  const int nb_decimals = std::max(0, static_cast<int>(std::ceil(-std::log10(m_step) - 1e-9)));

  for (int i = -m_nb_steps; i <= m_nb_steps; ++i)
  {
    const double  val = i * m_step;
    const QPointF pos = toWidget(val, val);
    painter.setPen(QPen(i == 0 ? colors.text2 : colors.grid, 1.));
    painter.drawLine(QPointF(pos.x(), area.top()), QPointF(pos.x(), area.bottom()));
    painter.drawLine(QPointF(area.left(), pos.y()), QPointF(area.right(), pos.y()));
    painter.setPen(colors.text2);
    const QString text = QString::number(val, 'f', nb_decimals);
    painter.drawText(QRectF(pos.x() - 25., area.bottom() + 3., 50., 16.), Qt::AlignCenter, text);
    painter.drawText(QRectF(area.left() - 50., pos.y() - 8., 45., 16.), Qt::AlignRight | Qt::AlignVCenter, text);
  }

  // The selected view is drawn last, on top of the other ones
  for (const bool selected : {false, true})
  {
    QColor color = selected ? colors.highlight : colors.series;
    color.setAlpha(selected ? 255 : 90);
    painter.setPen(selected ? QPen(colors.surface, 1.) : QPen(Qt::NoPen));
    painter.setBrush(color);
    for (const auto& sample : m_v_samples)
    {
      if (sample.selected == selected && std::abs(sample.err.x) <= limit && std::abs(sample.err.y) <= limit)
      {
        painter.drawEllipse(toWidget(sample.err.x, sample.err.y), selected ? 4. : 2.5, selected ? 4. : 2.5);
      }
    }
  }

  // Legend
  double       x          = 14.;
  const double y          = area.bottom() + 34.;
  const auto   drawLegend = [&](const QColor& _color, const QString& _text) {
    painter.setPen(Qt::NoPen);
    painter.setBrush(_color);
    painter.drawEllipse(QPointF(x + 4., y), 4., 4.);
    painter.setPen(colors.text2);
    painter.drawText(QPointF(x + 13., y + 4.), _text);
    x += 28. + painter.fontMetrics().horizontalAdvance(_text);
  };
  drawLegend(colors.series, "All views");
  drawLegend(colors.highlight, "Selected view");
  painter.drawText(QPointF(x, y + 4.), "x: dx, y: dy");
  if (m_nb_outside > 0)
  {
    painter.drawText(QPointF(14., y + 20.), QString("%1 larger error(s) not shown").arg(m_nb_outside));
  }
}

BarChart::BarChart(const QString& _title, const QString& _unit, QWidget* _parent)
    : QWidget(_parent)
    , m_title(_title)
    , m_unit(_unit)
{
  setMouseTracking(true);
  setMinimumSize(240, 140);
}

void
BarChart::setData(const QStringList& _names, const std::vector<double>& _v_values)
{
  m_names    = _names;
  m_v_values = _v_values;
  m_selected = -1;
  update();
}

void
BarChart::setSelected(const int _idx)
{
  m_selected = _idx;
  update();
}

QRectF
BarChart::plotArea() const
{
  return QRectF(rect()).adjusted(52., 34., -14., -24.);
}

int
BarChart::barAt(const QPoint& _pos) const
{
  const QRectF area = plotArea();
  if (m_v_values.empty() || _pos.x() < area.left() || _pos.x() >= area.right())
  {
    return -1;
  }
  return std::min(static_cast<int>(m_v_values.size()) - 1,
                  static_cast<int>((_pos.x() - area.left()) * m_v_values.size() / area.width()));
}

void
BarChart::paintEvent(QPaintEvent*)
{
  const Theme& colors = theme(*this);
  QPainter     painter(this);
  painter.fillRect(rect(), colors.surface);
  if (m_v_values.empty())
  {
    drawEmpty(painter, rect(), colors);
    return;
  }
  drawTitle(painter, *this, colors, m_title);
  painter.setRenderHint(QPainter::Antialiasing);

  const QRectF area        = plotArea();
  const double max_val     = *std::max_element(m_v_values.begin(), m_v_values.end());
  const double step        = niceStep(max_val, 3);
  const int    nb_steps    = std::max(1, static_cast<int>(std::ceil(max_val / step - 1e-9)));
  const double scale       = area.height() / (nb_steps * step);
  const int    nb_decimals = std::max(0, static_cast<int>(std::ceil(-std::log10(step) - 1e-9)));
  for (int i = 0; i <= nb_steps; ++i)
  {
    const double y = area.bottom() - i * step * scale;
    painter.setPen(QPen(i == 0 ? colors.text2 : colors.grid, 1.));
    painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
    painter.setPen(colors.text2);
    painter.drawText(QRectF(0., y - 8., area.left() - 6., 16.),
                     Qt::AlignRight | Qt::AlignVCenter,
                     QString::number(i * step, 'f', nb_decimals));
  }

  const double slot = area.width() / m_v_values.size();
  const double w    = std::max(1., std::min(28., slot - 2.));

  double max_name_width = 0.;
  for (const auto& name : m_names)
  {
    max_name_width = std::max<double>(max_name_width, painter.fontMetrics().horizontalAdvance(name) + 12.);
  }
  const int name_step = std::max(1, static_cast<int>(std::ceil(max_name_width / slot)));

  for (int i = 0; i < static_cast<int>(m_v_values.size()); ++i)
  {
    const double x = area.left() + (i + 0.5) * slot, h = m_v_values[i] * scale;
    painter.setPen(Qt::NoPen);
    painter.setBrush(i == m_selected ? colors.highlight : colors.series);
    painter.save();
    painter.setClipRect(area.adjusted(0., -1., 0., 0.));
    const double radius = std::min(w / 2., 4.);
    painter.drawRoundedRect(QRectF(x - w / 2., area.bottom() - h, w, h + radius), radius, radius);
    painter.restore();

    const double left = x - max_name_width / 2.;
    if (i % name_step == 0 && left > 0. && left + max_name_width < width())
    {
      painter.setPen(colors.text2);
      painter.drawText(QRectF(left, area.bottom() + 4., max_name_width, 16.), Qt::AlignCenter, m_names[i]);
    }
  }
}

void
BarChart::mouseMoveEvent(QMouseEvent* _event)
{
  const int idx = barAt(_event->pos());
  QToolTip::showText(
      mapToGlobal(_event->pos()),
      idx < 0 ? QString() : QString("%1: %2 %3").arg(m_names[idx]).arg(m_v_values[idx], 0, 'g', 4).arg(m_unit),
      this);
}

void
BarChart::mousePressEvent(QMouseEvent* _event)
{
  const int idx = barAt(_event->pos());
  if (idx >= 0)
  {
    emit barClicked(idx);
  }
}
