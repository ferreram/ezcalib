#pragma once

#include <QMainWindow>
#include <QSet>
#include <functional>
#include <memory>
#include <vector>

#include "calib_report.hpp"
#include "calib_runner.hpp"
#include "camera_model.hpp"

class BarChart;
class ConfigPanel;
class ErrorScatter;
class ImageGridMap;
class ImageView;
class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QSlider;
class QTableWidget;
class QTabWidget;
class QTextBrowser;
class RosBagDialog;
struct CornerSample;

class MainWindow : public QMainWindow
{
  Q_OBJECT

public:
  explicit MainWindow(QWidget* _parent = nullptr);

  void openConfig(const QString& _path);  // Throws std::runtime_error on failure
  void openReport(const QString& _path);  // Throws std::runtime_error on failure

  void setOutputPath(const QString& _path);

  // Returns an explanation if the calibration can not be started
  QString startCalibration();

  // Dialog to extract the images from ROS bags, created at the first call
  RosBagDialog* rosBagDialog();

  // Undistorts all the images of the current camera. Throws std::runtime_error on failure
  void exportUndistorted(const QString& _dir);

signals:
  void calibrationFinished(bool _success);

private:
  QWidget* makeSetupPanel();
  QWidget* makeResultsPanel();
  void     makeMenus();

  // The config and the report are written next to the calibration file
  QString calibPath() const;
  QString configPath() const;
  QString reportPath() const;

  void onRunClicked();
  void onFinished(bool _success, const QString& _error);
  void clearReport();
  void setReport(const CalibReport& _report);
  void onExportClicked();
  void guarded(const std::function<void()>& _f);  // Shows the exceptions in a message box

  int               currentCamera() const;
  QString           currentFolder() const;
  const ViewReport* currentView() const;
  void              selectView(const QString& _img);

  void updateCameraList();
  void updateViewList();
  void updateCharts();
  void updateImages();
  void updateUndistorted();
  void updateSummary();

  ConfigPanel*  m_config_panel;
  QWidget*      m_form;
  RosBagDialog* m_ros_bag_dialog = nullptr;
  QLineEdit*    m_output_path;
  QPushButton * m_run, *m_cancel;
  QProgressBar* m_progress;
  QLabel*       m_status;

  QComboBox*      m_cam_list;
  QTableWidget*   m_view_list;
  QCheckBox*      m_all_views;
  QTabWidget*     m_tabs;
  ImageView *     m_image, *m_undist_source, *m_undist_image;
  QLabel*         m_undist_label;
  QSlider *       m_err_scale, *m_undist_scale;
  QPushButton*    m_export;
  ImageGridMap *  m_coverage, *m_error_map;
  QLabel*         m_coverage_label;
  BarChart *      m_angle_chart, *m_view_chart;
  ErrorScatter*   m_error_scatter;
  QTextBrowser*   m_summary;
  QPlainTextEdit* m_log;

  CalibRunner   m_runner;
  QSet<QString> m_written_files;  // Files of this session, which can be overwritten without asking
  CalibReport   m_report;         // Without cameras if there is no result
  bool          m_report_from_run = false;
  std::vector<std::unique_ptr<CameraModel>> m_v_models;
  cv::Mat                                   m_current_img;
};
