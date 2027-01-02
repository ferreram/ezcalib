#pragma once

#include <QColor>
#include <QStringList>
#include <QWidget>
#include <opencv2/core.hpp>
#include <vector>

// A detected corner, with the error (reprojection - detection) of its reprojection
struct CornerSample
{
  cv::Point2d px;
  cv::Point2d err;
  bool        selected = false;  // Belongs to the selected view
};

// Value of each cell of a grid over the image: number of corners, or median reprojection error
class ImageGridMap : public QWidget
{
  Q_OBJECT

public:
  enum class Mode
  {
    Coverage,
    Error
  };

  explicit ImageGridMap(Mode _mode, QWidget* _parent = nullptr);

  void setData(const cv::Size& _img_size, const std::vector<CornerSample>& _v_samples);

  double coveredRatio() const;  // Ratio of the cells with at least one corner
  QSize  sizeHint() const override
  {
    return {640, 440};
  }

protected:
  void paintEvent(QPaintEvent* _event) override;
  void mouseMoveEvent(QMouseEvent* _event) override;

private:
  struct Cell
  {
    int         count = 0;
    double      value = 0.;
    cv::Point2d med_err;  // Median along each axis
  };

  QRectF imageArea() const;
  QRectF cellArea(int _idx) const;

  Mode                      m_mode;
  cv::Size                  m_img_size;
  std::vector<CornerSample> m_v_samples;
  int                       m_rows = 0;
  std::vector<Cell>         m_v_cells;
  double                    m_max_value = 0.;
};

// Reprojection errors along x and y
class ErrorScatter : public QWidget
{
  Q_OBJECT

public:
  explicit ErrorScatter(QWidget* _parent = nullptr);

  void  setData(const std::vector<CornerSample>& _v_samples);
  QSize sizeHint() const override
  {
    return {360, 380};
  }

protected:
  void paintEvent(QPaintEvent* _event) override;

private:
  std::vector<CornerSample> m_v_samples;
  double                    m_step       = 1.;
  int                       m_nb_steps   = 1;
  int                       m_nb_outside = 0;
};

class BarChart : public QWidget
{
  Q_OBJECT

public:
  BarChart(const QString& _title, const QString& _unit, QWidget* _parent = nullptr);

  // All the names are shown in the tooltips, but on the axis only if there is enough space
  void  setData(const QStringList& _names, const std::vector<double>& _v_values);
  void  setSelected(int _idx);
  QSize sizeHint() const override
  {
    return {360, 180};
  }

signals:
  void barClicked(int _idx);

protected:
  void paintEvent(QPaintEvent* _event) override;
  void mouseMoveEvent(QMouseEvent* _event) override;
  void mousePressEvent(QMouseEvent* _event) override;

private:
  QRectF plotArea() const;
  int    barAt(const QPoint& _pos) const;

  QString             m_title, m_unit;
  QStringList         m_names;
  std::vector<double> m_v_values;
  int                 m_selected = -1;
};
