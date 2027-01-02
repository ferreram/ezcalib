#pragma once

#include <QImage>
#include <QWidget>
#include <opencv2/core.hpp>

#include "calib_report.hpp"

QImage toQImage(const cv::Mat& _bgr_img);

// Shows an image, with the corners of a view on top of it. Wheel to zoom, drag to move, double-click to fit.
class ImageView : public QWidget
{
  Q_OBJECT

public:
  explicit ImageView(QWidget* _parent = nullptr);

  void setImage(const QImage& _img);     // The zoom is kept if the size of the image does not change
  void setMessage(const QString& _msg);  // Shown instead of the image
  void setCorners(const ViewReport* _view);
  void setErrorScale(double _scale);
  void setGuideLines(bool _show);

  const QImage& image() const
  {
    return m_img;
  }
  QSize sizeHint() const override
  {
    return {640, 480};
  }

protected:
  void paintEvent(QPaintEvent* _event) override;
  void wheelEvent(QWheelEvent* _event) override;
  void mousePressEvent(QMouseEvent* _event) override;
  void mouseMoveEvent(QMouseEvent* _event) override;
  void mouseDoubleClickEvent(QMouseEvent* _event) override;
  void resizeEvent(QResizeEvent* _event) override;

private:
  void    fit();
  QPointF toWidget(const cv::Point2d& _px) const;

  QImage     m_img;
  QString    m_msg;
  bool       m_has_view = false;
  ViewReport m_view;
  double     m_err_scale   = 1.;
  bool       m_guide_lines = false;

  bool    m_fitted = true;
  double  m_zoom   = 1.;
  QPointF m_offset;
  QPoint  m_last_pos;
};
