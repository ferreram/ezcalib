#include "image_view.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QToolTip>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

QImage
toQImage(const cv::Mat& _bgr_img)
{
  cv::Mat rgb;
  cv::cvtColor(_bgr_img, rgb, cv::COLOR_BGR2RGB);
  return QImage(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888).copy();
}

ImageView::ImageView(QWidget* _parent)
    : QWidget(_parent)
{
  setMouseTracking(true);
  setMinimumSize(160, 120);
}

void
ImageView::setImage(const QImage& _img)
{
  const bool same_size = _img.size() == m_img.size();
  m_img                = _img;
  m_msg.clear();
  if (!same_size)
  {
    fit();
  }
  update();
}

void
ImageView::setMessage(const QString& _msg)
{
  m_img      = QImage();
  m_msg      = _msg;
  m_has_view = false;
  update();
}

void
ImageView::setCorners(const ViewReport* _view)
{
  m_has_view = _view != nullptr;
  m_view     = _view != nullptr ? *_view : ViewReport();
  update();
}

void
ImageView::setErrorScale(const double _scale)
{
  m_err_scale = _scale;
  update();
}

void
ImageView::setGuideLines(const bool _show)
{
  m_guide_lines = _show;
  update();
}

void
ImageView::fit()
{
  m_fitted = true;
  if (m_img.isNull())
  {
    return;
  }
  m_zoom   = std::min(static_cast<double>(width()) / m_img.width(), static_cast<double>(height()) / m_img.height());
  m_offset = QPointF(width() - m_zoom * m_img.width(), height() - m_zoom * m_img.height()) / 2.;
}

QPointF
ImageView::toWidget(const cv::Point2d& _px) const
{
  // (0., 0.) is the center of the top-left pixel in OpenCV, and its corner in Qt
  return m_offset + m_zoom * QPointF(_px.x + 0.5, _px.y + 0.5);
}

void
ImageView::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.fillRect(rect(), palette().color(QPalette::Base));

  if (m_img.isNull())
  {
    painter.setPen(palette().color(QPalette::Text));
    painter.drawText(rect().adjusted(20, 20, -20, -20), Qt::AlignCenter | Qt::TextWordWrap, m_msg);
    return;
  }

  painter.setRenderHint(QPainter::SmoothPixmapTransform, m_zoom < 4.);
  painter.drawImage(QRectF(m_offset, QSizeF(m_img.size()) * m_zoom), m_img);
  painter.setRenderHint(QPainter::Antialiasing);

  if (m_guide_lines)
  {
    const QRectF area(m_offset, QSizeF(m_img.size()) * m_zoom);
    painter.setPen(QPen(QColor(51, 140, 237, 170), 1.));
    for (int i = 1; i < 12; ++i)
    {
      const double x = area.left() + area.width() * i / 12., y = area.top() + area.height() * i / 12.;
      painter.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()));
      painter.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
    }
  }

  if (m_has_view)
  {
    const QColor detected("#00b894"), reprojected("#f47230");
    for (size_t i = 0; i < m_view.v_obs.size(); ++i)
    {
      const QPointF obs = toWidget(m_view.v_obs[i]);
      const QPointF end = toWidget(m_view.v_obs[i] + m_err_scale * (m_view.v_proj[i] - m_view.v_obs[i]));
      if (!std::isfinite(end.x()) || !std::isfinite(end.y()))
      {
        continue;
      }

      painter.setBrush(Qt::NoBrush);
      painter.setPen(QPen(detected, 2.));
      painter.drawEllipse(obs, 5., 5.);
      painter.setPen(QPen(reprojected, 2.));
      painter.drawLine(obs, end);
      painter.drawLine(end - QPointF(3., 3.), end + QPointF(3., 3.));
      painter.drawLine(end - QPointF(3., -3.), end + QPointF(3., -3.));
    }
  }
}

void
ImageView::wheelEvent(QWheelEvent* _event)
{
  if (m_img.isNull())
  {
    return;
  }
  const QPointF pos  = _event->position();
  const double  zoom = std::min(60., std::max(0.05, m_zoom * std::pow(1.0015, _event->angleDelta().y())));
  m_offset           = pos - (pos - m_offset) * (zoom / m_zoom);
  m_zoom             = zoom;
  m_fitted           = false;
  update();
  _event->accept();
}

void
ImageView::mousePressEvent(QMouseEvent* _event)
{
  m_last_pos = _event->pos();
}

void
ImageView::mouseMoveEvent(QMouseEvent* _event)
{
  if (_event->buttons() & Qt::LeftButton)
  {
    m_offset += _event->pos() - m_last_pos;
    m_last_pos = _event->pos();
    m_fitted   = false;
    update();
    return;
  }

  QString tip;
  double  best_dist = 10.;
  for (size_t i = 0; m_has_view && i < m_view.v_obs.size(); ++i)
  {
    const QPointF diff = toWidget(m_view.v_obs[i]) - QPointF(_event->pos());
    const double  dist = std::hypot(diff.x(), diff.y());
    if (dist < best_dist)
    {
      const cv::Point2d &obs = m_view.v_obs[i], err = m_view.v_proj[i] - obs;
      best_dist = dist;
      tip       = QString("Corner %1 at (%2, %3)\nError: %4 px (dx %5, dy %6)")
                .arg(m_view.v_ids[i])
                .arg(obs.x, 0, 'f', 2)
                .arg(obs.y, 0, 'f', 2)
                .arg(std::hypot(err.x, err.y), 0, 'f', 3)
                .arg(err.x, 0, 'f', 3)
                .arg(err.y, 0, 'f', 3);
    }
  }
  QToolTip::showText(mapToGlobal(_event->pos()), tip, this);
}

void
ImageView::mouseDoubleClickEvent(QMouseEvent*)
{
  fit();
  update();
}

void
ImageView::resizeEvent(QResizeEvent*)
{
  if (m_fitted)
  {
    fit();
  }
}
