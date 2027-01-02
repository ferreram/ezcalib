#include "main_window.hpp"

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QProgressDialog>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QTableWidget>
#include <QTextBrowser>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

#include "charts.hpp"
#include "config_panel.hpp"
#include "image_view.hpp"
#include "ros_bag_dialog.hpp"

namespace
{

const char* const kUndistortedCalibName = "undistorted_calib.yaml";

enum Column
{
  kColName,
  kColStatus,
  kColMedian,
  kColRmse,
  kColOutliers,
  kNbCols
};

// Sorted by value, and by text if there is no value
class ValueItem : public QTableWidgetItem
{
public:
  explicit ValueItem(const double _val = -1., const int _nb_decimals = 0)
      : QTableWidgetItem(_val < 0. ? QString("-") : QString::number(_val, 'f', _nb_decimals))
      , m_val(_val)
  {
    setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
  }

  bool operator<(const QTableWidgetItem& _other) const override
  {
    return m_val < static_cast<const ValueItem&>(_other).m_val;
  }

private:
  double m_val;
};

std::vector<CornerSample>
makeSamples(const std::vector<const ViewReport*>& _v_views, const ViewReport* _selected)
{
  std::vector<CornerSample> v_samples;
  for (const auto* pview : _v_views)
  {
    const auto& view = *pview;
    for (size_t i = 0; i < view.v_obs.size(); ++i)
    {
      v_samples.push_back({view.v_obs[i], view.v_proj[i] - view.v_obs[i], &view == _selected});
    }
  }
  return v_samples;
}

QStringList
distCoefNames(const std::string& _model)
{
  if (_model == "radtan4")
    return {"k1", "k2", "p1", "p2"};
  if (_model == "radtan5")
    return {"k1", "k2", "k3", "p1", "p2"};
  if (_model == "radtan8")
    return {"k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2"};
  return {"k1", "k2", "k3", "k4"};
}

}  // namespace

MainWindow::MainWindow(QWidget* _parent)
    : QMainWindow(_parent)
{
  setWindowTitle("EZCalib");

  auto* splitter = new QSplitter;
  splitter->addWidget(makeSetupPanel());
  splitter->addWidget(makeResultsPanel());
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({370, 1070});
  setCentralWidget(splitter);
  makeMenus();
  resize(1440, 900);

  connect(m_config_panel, &ConfigPanel::inputsChanged, this, &MainWindow::clearReport);
  connect(m_run, &QPushButton::clicked, this, &MainWindow::onRunClicked);
  connect(m_cancel, &QPushButton::clicked, &m_runner, &CalibRunner::cancel);
  connect(&m_runner, &CalibRunner::output, m_log, &QPlainTextEdit::appendPlainText);
  connect(&m_runner, &CalibRunner::finished, this, &MainWindow::onFinished);
  connect(
      &m_runner, &CalibRunner::progress, this, [this](const int _nb_done, const int _nb_images, const QString& _step) {
        m_progress->setRange(0, _nb_images);
        m_progress->setValue(_nb_done);
        m_status->setText(_step);
      });

  connect(m_cam_list, static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged), this, [this] {
    updateViewList();
    updateSummary();
  });
  connect(m_view_list, &QTableWidget::itemSelectionChanged, this, [this] {
    updateImages();
    updateCharts();
  });
  connect(m_view_chart, &BarChart::barClicked, this, [this](const int _idx) {
    selectView(QString::fromStdString(m_report.v_cameras.at(currentCamera()).v_views.at(_idx).img_name));
  });
  connect(m_all_views, &QCheckBox::toggled, this, &MainWindow::updateCharts);
  connect(m_err_scale, &QSlider::valueChanged, m_image, &ImageView::setErrorScale);
  connect(m_undist_scale, &QSlider::valueChanged, this, &MainWindow::updateUndistorted);
  connect(m_export, &QPushButton::clicked, this, [this] { guarded([this] { onExportClicked(); }); });
  // The undistortion is only computed when it is visible
  connect(m_tabs, &QTabWidget::currentChanged, this, &MainWindow::updateUndistorted);

  clearReport();
}

QWidget*
MainWindow::makeSetupPanel()
{
  auto* panel  = new QWidget;
  auto* layout = new QVBoxLayout(panel);

  m_form            = new QWidget;
  auto* form_layout = new QVBoxLayout(m_form);
  form_layout->setContentsMargins(0, 0, 0, 0);

  auto* ros_bags = new QPushButton("Images from ROS bags...");
  ros_bags->setToolTip("Extract the images of each camera from ROS1 or ROS2 bags");
  form_layout->addWidget(ros_bags);
  connect(ros_bags, &QPushButton::clicked, this, [this] { rosBagDialog()->open(); });

  m_config_panel = new ConfigPanel;
  auto* scroll   = new QScrollArea;
  scroll->setWidget(m_config_panel);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  form_layout->addWidget(scroll, 1);

  form_layout->addWidget(new QLabel("Output calibration file"));
  auto* row     = new QHBoxLayout;
  m_output_path = new QLineEdit(QDir::current().filePath("cam_calib.yaml"));
  m_output_path->setToolTip(
      "The config and the detailed report are written next to it, as *_config.yaml and *_report.json");
  auto* browse = new QPushButton("Browse...");
  row->addWidget(m_output_path);
  row->addWidget(browse);
  form_layout->addLayout(row);
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString path = QFileDialog::getSaveFileName(this,
                                                      "Output calibration file",
                                                      calibPath(),
                                                      "Calibration (*.yaml)",
                                                      nullptr,
                                                      QFileDialog::DontConfirmOverwrite);
    if (!path.isEmpty())
    {
      setOutputPath(path);
    }
  });
  layout->addWidget(m_form, 1);

  auto* buttons = new QHBoxLayout;
  m_run         = new QPushButton("Run the calibration");
  m_run->setDefault(true);
  m_cancel = new QPushButton("Cancel");
  m_cancel->setEnabled(false);
  buttons->addWidget(m_run, 1);
  buttons->addWidget(m_cancel);
  layout->addLayout(buttons);

  m_progress = new QProgressBar;
  m_progress->setValue(0);
  layout->addWidget(m_progress);
  m_status = new QLabel("Choose the image folders, then run the calibration.");
  m_status->setWordWrap(true);
  m_status->setAlignment(Qt::AlignLeft | Qt::AlignTop);
  m_status->setMinimumHeight(3 * m_status->fontMetrics().lineSpacing());
  m_status->setTextInteractionFlags(Qt::TextSelectableByMouse);
  layout->addWidget(m_status);

  panel->setMinimumWidth(330);
  return panel;
}

QWidget*
MainWindow::makeResultsPanel()
{
  auto* splitter = new QSplitter;

  auto* list_panel  = new QWidget;
  auto* list_layout = new QVBoxLayout(list_panel);
  list_layout->setContentsMargins(0, 9, 0, 9);
  m_cam_list = new QComboBox;
  m_cam_list->setObjectName("cameras");
  m_cam_list->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  m_view_list = new QTableWidget(0, kNbCols);
  m_view_list->setHorizontalHeaderLabels({"Image", "Status", "Med.", "RMSE", "> 1 px"});
  m_view_list->horizontalHeaderItem(kColMedian)->setToolTip("Median reprojection error (px)");
  m_view_list->horizontalHeaderItem(kColRmse)->setToolTip("RMS reprojection error (px)");
  m_view_list->horizontalHeaderItem(kColOutliers)->setToolTip("Number of corners with a reprojection error above 1 px");
  m_view_list->setSelectionBehavior(QAbstractItemView::SelectRows);
  m_view_list->setSelectionMode(QAbstractItemView::SingleSelection);
  m_view_list->setEditTriggers(QAbstractItemView::NoEditTriggers);
  m_view_list->verticalHeader()->hide();
  m_view_list->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  m_view_list->horizontalHeader()->setStretchLastSection(true);
  list_layout->addWidget(m_cam_list);
  list_layout->addWidget(m_view_list, 1);
  m_all_views = new QCheckBox("Include badly fitted views in the charts");
  m_all_views->setToolTip("The corners of these views are left out of the coverage and error charts by default, as "
                          "they are by the calibration.");
  list_layout->addWidget(m_all_views);
  splitter->addWidget(list_panel);

  m_tabs = new QTabWidget;
  splitter->addWidget(m_tabs);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({385, 685});

  // Images
  auto* image_tab    = new QWidget;
  auto* image_layout = new QVBoxLayout(image_tab);
  m_image            = new ImageView;
  image_layout->addWidget(m_image, 1);
  auto* image_row = new QHBoxLayout;
  image_row->addWidget(
      new QLabel("Green circles: detected corners. Orange crosses: reprojections. Errors enlarged by:"));
  m_err_scale = new QSlider(Qt::Horizontal);
  m_err_scale->setRange(1, 200);
  m_err_scale->setMaximumWidth(200);
  auto* err_scale_label = new QLabel("x1");
  err_scale_label->setMinimumWidth(40);
  connect(m_err_scale, &QSlider::valueChanged, err_scale_label, [err_scale_label](const int _val) {
    err_scale_label->setText(QString("x%1").arg(_val));
  });
  image_row->addWidget(m_err_scale);
  image_row->addWidget(err_scale_label);
  image_row->addStretch();
  image_layout->addLayout(image_row);
  m_tabs->addTab(image_tab, "Image");

  // Undistorted images
  auto* undist_tab    = new QWidget;
  auto* undist_layout = new QVBoxLayout(undist_tab);
  auto* undist_views  = new QSplitter;
  m_undist_source     = new ImageView;
  m_undist_image      = new ImageView;
  undist_views->addWidget(m_undist_source);
  undist_views->addWidget(m_undist_image);
  undist_views->setSizes({1000, 1000});
  undist_layout->addWidget(undist_views, 1);
  auto* undist_row = new QHBoxLayout;
  undist_row->addWidget(new QLabel("Focal scale:"));
  m_undist_scale = new QSlider(Qt::Horizontal);
  m_undist_scale->setRange(20, 150);
  m_undist_scale->setValue(100);
  m_undist_scale->setMaximumWidth(200);
  m_undist_label = new QLabel;
  auto* guides   = new QCheckBox("Show straight lines");
  m_export       = new QPushButton("Export all the undistorted images...");
  undist_row->addWidget(m_undist_scale);
  undist_row->addWidget(m_undist_label, 1);
  undist_row->addWidget(guides);
  undist_row->addWidget(m_export);
  undist_layout->addLayout(undist_row);
  connect(guides, &QCheckBox::toggled, m_undist_source, &ImageView::setGuideLines);
  connect(guides, &QCheckBox::toggled, m_undist_image, &ImageView::setGuideLines);
  m_tabs->addTab(undist_tab, "Undistorted");

  // FOV coverage
  auto* cover_tab    = new QWidget;
  auto* cover_layout = new QVBoxLayout(cover_tab);
  m_coverage_label   = new QLabel;
  m_coverage_label->setWordWrap(true);
  m_coverage    = new ImageGridMap(ImageGridMap::Mode::Coverage);
  m_angle_chart = new BarChart("Number of corners by angle to the optical axis (degrees)", "corners");
  cover_layout->addWidget(m_coverage_label);
  cover_layout->addWidget(m_coverage, 3);
  cover_layout->addWidget(m_angle_chart, 1);
  m_tabs->addTab(cover_tab, "FOV coverage");

  // Reprojection errors
  auto* error_tab    = new QWidget;
  auto* error_layout = new QVBoxLayout(error_tab);
  m_error_map        = new ImageGridMap(ImageGridMap::Mode::Error);
  m_error_scatter    = new ErrorScatter;
  m_view_chart       = new BarChart("RMS error of each view (px)", "px");
  auto* error_row    = new QHBoxLayout;
  error_row->addWidget(m_error_scatter, 1);
  error_row->addWidget(m_view_chart, 1);
  error_layout->addWidget(m_error_map, 4);
  error_layout->addLayout(error_row, 3);
  m_tabs->addTab(error_tab, "Reprojection errors");

  m_summary = new QTextBrowser;
  m_tabs->addTab(m_summary, "Parameters");

  m_log = new QPlainTextEdit;
  m_log->setReadOnly(true);
  m_log->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  m_log->setLineWrapMode(QPlainTextEdit::NoWrap);
  m_tabs->addTab(m_log, "Log");

  return splitter;
}

void
MainWindow::makeMenus()
{
  auto* menu = menuBar()->addMenu("&File");

  auto* open_config = menu->addAction("&Open config...");
  open_config->setShortcut(QKeySequence::Open);
  connect(open_config, &QAction::triggered, this, [this] {
    const QString path = QFileDialog::getOpenFileName(this, "Open config", {}, "Config (*.yaml *.yml)");
    if (!path.isEmpty())
      guarded([&] { openConfig(path); });
  });

  auto* save_config = menu->addAction("&Save config as...");
  save_config->setShortcut(QKeySequence::SaveAs);
  connect(save_config, &QAction::triggered, this, [this] {
    const QString path = QFileDialog::getSaveFileName(this, "Save config", "config.yaml", "Config (*.yaml)");
    if (!path.isEmpty())
      guarded([&] { m_config_panel->config().save(path); });
  });

  menu->addSeparator();
  auto* open_report = menu->addAction("Open &results...");
  connect(open_report, &QAction::triggered, this, [this] {
    const QString path = QFileDialog::getOpenFileName(this, "Open the report of a calibration", {}, "Report (*.json)");
    if (!path.isEmpty())
      guarded([&] { openReport(path); });
  });

  menu->addSeparator();
  auto* quit = menu->addAction("&Quit");
  quit->setShortcut(QKeySequence::Quit);
  connect(quit, &QAction::triggered, this, &QWidget::close);

  // Opening files would change the inputs of the running calibration
  const auto update_actions = [this, open_config, open_report] {
    open_config->setEnabled(!m_runner.isRunning());
    open_report->setEnabled(!m_runner.isRunning());
  };
  connect(menu, &QMenu::aboutToShow, this, update_actions);
  connect(m_run, &QPushButton::clicked, this, update_actions, Qt::QueuedConnection);
  connect(this, &MainWindow::calibrationFinished, this, update_actions);
}

void
MainWindow::guarded(const std::function<void()>& _f)
{
  try
  {
    _f();
  }
  catch (const std::exception& e)
  {
    QMessageBox::warning(this, "EZCalib", QString::fromStdString(e.what()));
  }
}

void
MainWindow::openConfig(const QString& _path)
{
  m_config_panel->setConfig(CalibConfig::load(_path));
  m_status->setText("Config loaded: " + _path);
}

void
MainWindow::openReport(const QString& _path)
{
  setReport(readCalibReport(_path.toStdString()));
  m_report_from_run = false;
  updateViewList();
  m_status->setText("Results loaded: " + _path);
}

void
MainWindow::setOutputPath(const QString& _path)
{
  m_output_path->setText(_path);
}

RosBagDialog*
MainWindow::rosBagDialog()
{
  // Kept once closed, to change the options and extract the images again
  if (m_ros_bag_dialog == nullptr)
  {
    m_ros_bag_dialog = new RosBagDialog(this);
    connect(m_ros_bag_dialog, &RosBagDialog::imagesAccepted, this, [this](const QStringList& _folders) {
      m_config_panel->setImagesFolders(_folders);
      m_status->setText("Images loaded. Check the parameters, then run the calibration.");
    });
  }
  return m_ros_bag_dialog;
}

QString
MainWindow::calibPath() const
{
  // The calibration only writes files with the yaml extension
  QString path = m_output_path->text();
  if (path.endsWith(".yml"))
    path.chop(4);
  return path.endsWith(".yaml") ? path : path + ".yaml";
}

QString
MainWindow::configPath() const
{
  return calibPath().chopped(5) + "_config.yaml";
}

QString
MainWindow::reportPath() const
{
  return calibPath().chopped(5) + "_report.json";
}

void
MainWindow::onRunClicked()
{
  QStringList existing;
  for (const auto& path : {calibPath(), configPath(), reportPath()})
  {
    if (QFileInfo::exists(path) && !m_written_files.contains(QFileInfo(path).absoluteFilePath()))
    {
      existing << path;
    }
  }
  if (!existing.isEmpty()
      && QMessageBox::question(
             this, "EZCalib", "These files will be replaced:\n\n" + existing.join('\n') + "\n\nContinue?")
             != QMessageBox::Yes)
  {
    return;
  }

  const QString error = startCalibration();
  if (!error.isEmpty())
  {
    QMessageBox::warning(this, "EZCalib", error);
  }
}

QString
MainWindow::startCalibration()
{
  if (m_runner.isRunning())
  {
    return "A calibration is already running.";
  }

  const CalibConfig config = m_config_panel->config();
  const QString     error  = config.checkInputs();
  if (!error.isEmpty())
  {
    return error;
  }
  if (m_output_path->text().isEmpty() || !QFileInfo(calibPath()).absoluteDir().exists())
  {
    return "The folder of the output calibration file does not exist.";
  }
  if (!QFileInfo(CalibRunner::executablePath()).isExecutable())
  {
    return "The ezcalib program was not found. It must be in the same folder as the GUI: "
           + CalibRunner::executablePath();
  }

  try
  {
    config.save(configPath());
  }
  catch (const std::exception& e)
  {
    return QString::fromStdString(e.what());
  }
  for (const auto& path : {calibPath(), configPath(), reportPath()})
  {
    m_written_files.insert(QFileInfo(path).absoluteFilePath());
  }

  clearReport();

  std::vector<QStringList> v_images;
  for (const auto& cam : config.v_cameras)
  {
    v_images.push_back(listImages(cam.images_folder));
  }

  const QStringList args = CalibRunner::arguments(configPath(), calibPath(), reportPath());
  m_log->setPlainText("$ " + commandLine(CalibRunner::executablePath(), args) + "\n");

  m_form->setEnabled(false);
  m_run->setEnabled(false);
  m_cancel->setEnabled(true);
  m_progress->setRange(0, 0);
  m_status->setText("Starting the calibration...");
  m_runner.start(args, v_images);
  return {};
}

void
MainWindow::onFinished(bool _success, const QString& _error)
{
  QString message = _error;
  if (_success)
  {
    try
    {
      setReport(readCalibReport(reportPath().toStdString()));
      m_report_from_run = true;
      updateViewList();
      message = (m_report.v_warnings.empty() ? "Done! Written to " : "Done, but with warnings: see the parameters. Written to ") + calibPath();
    }
    catch (const std::exception& e)
    {
      _success = false;
      message  = QString::fromStdString(e.what());
    }
  }

  m_form->setEnabled(true);
  m_run->setEnabled(true);
  m_cancel->setEnabled(false);
  m_progress->setRange(0, 1);
  m_progress->setValue(_success ? 1 : 0);
  m_status->setText(message);
  if (_success)
    m_tabs->setCurrentWidget(m_summary);
  else
    m_tabs->setCurrentWidget(m_log);

  emit calibrationFinished(_success);
}

void
MainWindow::clearReport()
{
  m_report = CalibReport();
  m_v_models.clear();
  updateCameraList();
}

void
MainWindow::setReport(const CalibReport& _report)
{
  std::vector<std::unique_ptr<CameraModel>> v_models;
  for (const auto& cam : _report.v_cameras)
  {
    v_models.push_back(std::make_unique<CameraModel>(cam));
  }
  m_report   = _report;
  m_v_models = std::move(v_models);
  updateCameraList();
}

int
MainWindow::currentCamera() const
{
  return std::max(0, m_cam_list->currentIndex());
}

QString
MainWindow::currentFolder() const
{
  if (!m_report.v_cameras.empty())
  {
    return QString::fromStdString(m_report.v_cameras[currentCamera()].input_images_path);
  }
  const auto config = m_config_panel->config();
  return currentCamera() < static_cast<int>(config.v_cameras.size()) ? config.v_cameras[currentCamera()].images_folder
                                                                     : QString();
}

const ViewReport*
MainWindow::currentView() const
{
  const int row = m_view_list->currentRow();
  if (m_report.v_cameras.empty() || row < 0)
  {
    return nullptr;
  }
  const std::string name = m_view_list->item(row, kColName)->text().toStdString();
  for (const auto& view : m_report.v_cameras[currentCamera()].v_views)
  {
    if (view.img_name == name)
    {
      return &view;
    }
  }
  return nullptr;
}

void
MainWindow::selectView(const QString& _img)
{
  for (int row = 0; row < m_view_list->rowCount(); ++row)
  {
    if (m_view_list->item(row, kColName)->text() == _img)
    {
      m_view_list->setCurrentCell(row, kColName);
      return;
    }
  }
}

void
MainWindow::updateCameraList()
{
  QStringList      folders;
  std::vector<int> v_ids;
  if (!m_report.v_cameras.empty())
  {
    for (const auto& cam : m_report.v_cameras)
    {
      folders << QString::fromStdString(cam.input_images_path);
      v_ids.push_back(cam.id);
    }
  }
  else
  {
    for (const auto& cam : m_config_panel->config().v_cameras)
    {
      v_ids.push_back(static_cast<int>(v_ids.size()));
      folders << cam.images_folder;
    }
  }

  {
    const QSignalBlocker blocker(m_cam_list);
    const int            idx = std::min(currentCamera(), static_cast<int>(folders.size()) - 1);
    m_cam_list->clear();
    for (int i = 0; i < folders.size(); ++i)
    {
      m_cam_list->addItem(QString("Camera %1: %2")
                              .arg(v_ids[i])
                              .arg(folders[i].isEmpty() ? QString("no image folder")
                                                        : QFileInfo(QDir(folders[i]).absolutePath()).fileName()));
      m_cam_list->setItemData(i, folders[i], Qt::ToolTipRole);
    }
    m_cam_list->setCurrentIndex(idx);
  }
  updateViewList();
  updateSummary();
}

void
MainWindow::updateViewList()
{
  const QString selected
      = m_view_list->currentRow() >= 0 ? m_view_list->item(m_view_list->currentRow(), kColName)->text() : QString();

  const CameraReport* cam = m_report.v_cameras.empty() ? nullptr : &m_report.v_cameras[currentCamera()];

  // The images of the results are listed even if their folder is not available anymore
  QStringList images = listImages(currentFolder());
  if (cam != nullptr)
  {
    for (const auto& view : cam->v_views)
    {
      const QString name = QString::fromStdString(view.img_name);
      if (!images.contains(name))
        images << name;
    }
  }

  {
    const QSignalBlocker blocker(m_view_list);
    m_view_list->setSortingEnabled(false);
    m_view_list->clearContents();
    m_view_list->setRowCount(static_cast<int>(images.size()));
    for (int row = 0; row < m_view_list->rowCount(); ++row)
    {
      const ViewReport* view = nullptr;
      for (size_t i = 0; cam != nullptr && i < cam->v_views.size(); ++i)
      {
        if (cam->v_views[i].img_name == images[row].toStdString())
          view = &cam->v_views[i];
      }

      QString status, tip;
      if (view != nullptr && !view->well_fitted)
      {
        status = "Badly fitted";
        tip = "The median error is above 1 px: this view is left out of the last optimization, if enough other views "
              "remain.";
      }
      else if (view != nullptr)
      {
        status = view->nb_outliers > 0 ? "Outliers" : "Good";
      }
      else if (cam != nullptr)
      {
        status = m_report_from_run ? m_runner.missingViewReason(cam->id, images[row]) : "Not used";
        if (status == "Skipped")
          tip = "EZCalib skips some images after the ones where the target is not found, for speed-up.";
        else if (status == "Too blurry")
          tip = "The blur is above the maximum of the config: see the log.";
      }

      m_view_list->setItem(row, kColName, new QTableWidgetItem(images[row]));
      auto* status_item = new QTableWidgetItem(status);
      status_item->setToolTip(tip);
      m_view_list->setItem(row, kColStatus, status_item);
      m_view_list->setItem(row, kColMedian, view != nullptr ? new ValueItem(view->med_err, 3) : new ValueItem);
      m_view_list->setItem(row, kColRmse, view != nullptr ? new ValueItem(view->rmse_err, 3) : new ValueItem);
      m_view_list->setItem(row, kColOutliers, view != nullptr ? new ValueItem(view->nb_outliers) : new ValueItem);
    }
    m_view_list->horizontalHeader()->setSortIndicator(kColName, Qt::AscendingOrder);
    m_view_list->setSortingEnabled(true);
    m_view_list->setCurrentCell(m_view_list->rowCount() > 0 ? 0 : -1, kColName);
    if (!selected.isEmpty())
    {
      selectView(selected);
    }
  }
  updateImages();
  updateCharts();
}

void
MainWindow::updateImages()
{
  const int row = m_view_list->currentRow();
  m_current_img = cv::Mat();
  if (row < 0)
  {
    m_image->setMessage("Choose an image folder to see its images here.");
  }
  else
  {
    const QString path = QDir(currentFolder()).filePath(m_view_list->item(row, kColName)->text());
    m_current_img      = cv::imread(path.toStdString(), cv::IMREAD_COLOR);
    if (m_current_img.empty())
    {
      m_image->setMessage("This image can not be read:\n" + path);
    }
    else
    {
      m_image->setImage(toQImage(m_current_img));
      m_image->setCorners(currentView());
    }
  }
  updateUndistorted();
}

void
MainWindow::updateUndistorted()
{
  const double scale = m_undist_scale->value() / 100.;
  m_undist_label->setText(QString("x%1").arg(scale, 0, 'f', 2));
  m_export->setEnabled(!m_report.v_cameras.empty());

  if (m_tabs->currentIndex() != 1)
  {
    return;
  }
  if (m_report.v_cameras.empty() || m_current_img.empty())
  {
    m_undist_source->setMessage({});
    m_undist_image->setMessage(m_report.v_cameras.empty() ? "Run a calibration to see the undistorted images."
                                                          : "This image can not be read.");
    return;
  }

  const auto& cam = m_report.v_cameras[currentCamera()];
  m_undist_source->setImage(toQImage(m_current_img));
  if (m_current_img.size() != cam.img_size)
  {
    m_undist_image->setMessage("This image does not have the same size as the calibrated ones.");
    return;
  }
  m_undist_image->setImage(toQImage(m_v_models[currentCamera()]->undistort(m_current_img, scale)));
}

void
MainWindow::updateCharts()
{
  if (m_report.v_cameras.empty())
  {
    m_coverage->setData({}, {});
    m_error_map->setData({}, {});
    m_error_scatter->setData({});
    m_angle_chart->setData({}, {});
    m_view_chart->setData({}, {});
    m_coverage_label->clear();
    return;
  }

  const auto&       cam   = m_report.v_cameras[currentCamera()];
  const auto&       model = *m_v_models[currentCamera()];
  const ViewReport* view  = currentView();

  // The views left out by the calibration would hide the errors of the other ones
  std::vector<const ViewReport*> v_views;
  for (const bool all_views : {m_all_views->isChecked(), true})
  {
    for (const auto& cam_view : cam.v_views)
    {
      if (all_views || cam_view.well_fitted)
        v_views.push_back(&cam_view);
    }
    if (!v_views.empty())
      break;
  }
  const auto v_samples = makeSamples(v_views, view);

  m_coverage->setData(cam.img_size, v_samples);
  m_error_map->setData(cam.img_size, v_samples);
  m_error_scatter->setData(v_samples);

  QStringList         view_names;
  std::vector<double> v_rmse;
  for (const auto& cam_view : cam.v_views)
  {
    view_names << QString::fromStdString(cam_view.img_name);
    v_rmse.push_back(cam_view.rmse_err);
  }
  m_view_chart->setData(view_names, v_rmse);
  m_view_chart->setSelected(view != nullptr ? static_cast<int>(view - cam.v_views.data()) : -1);

  double              max_corner_angle = 0.;
  std::vector<double> v_angles;
  for (const auto& sample : v_samples)
  {
    const double angle = model.angleToAxis(sample.px);
    if (angle >= 0.)
    {
      v_angles.push_back(angle);
      max_corner_angle = std::max(max_corner_angle, angle);
    }
  }
  const double max_angle = model.maxAngle();

  constexpr double    kBinSize = 5.;
  const int           nb_bins  = static_cast<int>(std::max(max_angle, max_corner_angle) / kBinSize) + 1;
  std::vector<double> v_counts(nb_bins, 0.);
  QStringList         bin_names;
  for (int i = 0; i < nb_bins; ++i)
  {
    bin_names << QString("%1-%2").arg(i * kBinSize).arg((i + 1) * kBinSize);
  }
  for (const double angle : v_angles)
  {
    v_counts[static_cast<int>(angle / kBinSize)] += 1.;
  }
  m_angle_chart->setData(bin_names, v_counts);

  QString text
      = QString(
            "%1 corners in %2 views, in %3% of the cells of the image. They go up to %4 degrees from the optical axis")
            .arg(v_samples.size())
            .arg(v_views.size())
            .arg(100. * m_coverage->coveredRatio(), 0, 'f', 0)
            .arg(max_corner_angle, 0, 'f', 1);
  text += max_angle >= 0. ? QString(", and the corners of the image are at up to %1 degrees.").arg(max_angle, 0, 'f', 1)
                          : QString(".");
  m_coverage_label->setText(text);
}

void
MainWindow::updateSummary()
{
  if (m_report.v_cameras.empty())
  {
    m_summary->setHtml("<p>Run a calibration, or open the results of a previous one, to see its parameters.</p>");
    return;
  }

  const auto& cam = m_report.v_cameras[currentCamera()];
  QString     html;
  const auto  addRow = [&](const QString& _name, const double _val, const double _std, const int _nb_decimals) {
    html += QString("<tr><td>%1</td><td align='right'>%2</td><td align='right'>%3</td></tr>")
                .arg(_name)
                .arg(_val, 0, 'f', _nb_decimals)
                .arg(_std > 0. ? QString("± %1").arg(_std, 0, 'f', _nb_decimals) : QString("-"));
  };
  const QString kTable = "<table cellpadding='4'>";

  if (!m_report.v_warnings.empty())
  {
    html += "<h3>Warnings</h3><ul>";
    for (const auto& warning : m_report.v_warnings)
    {
      html += "<li><b>" + QString::fromStdString(warning).toHtmlEscaped() + "</b></li>";
    }
    html += "</ul>";
  }

  html += QString("<h3>Camera %1</h3><p>%2<br/>Image size: %3 x %4<br/>Distortion model: %5</p>")
              .arg(cam.id)
              .arg(QString::fromStdString(cam.input_images_path).toHtmlEscaped())
              .arg(cam.img_size.width)
              .arg(cam.img_size.height)
              .arg(QString::fromStdString(cam.dist_model));

  html += "<h4>Intrinsic parameters (px)</h4>" + kTable
          + "<tr><th align='left'>Parameter</th><th align='right'>Value</th><th align='right'>Std</th></tr>";
  const QStringList names = {"fx", "fy", "cx", "cy"};
  for (int i = 0; i < 4; ++i)
  {
    addRow(names[i], cam.v_intrinsics[i], cam.v_intrinsics_std[i], 4);
  }
  html += "</table><h4>Distortion coefficients</h4>" + kTable
          + "<tr><th align='left'>Parameter</th><th align='right'>Value</th><th align='right'>Std</th></tr>";
  const QStringList coef_names = distCoefNames(cam.dist_model);
  for (size_t i = 0; i < cam.v_dist.size(); ++i)
  {
    addRow(coef_names[static_cast<int>(i)], cam.v_dist[i], cam.v_dist_std[i], 6);
  }
  html += "</table>";

  std::vector<double> v_err;
  int                 nb_good_views = 0;
  for (const auto& view : cam.v_views)
  {
    if (!view.well_fitted)
    {
      continue;
    }
    ++nb_good_views;
    for (size_t i = 0; i < view.v_obs.size(); ++i)
    {
      const cv::Point2d err = view.v_proj[i] - view.v_obs[i];
      v_err.push_back(std::hypot(err.x, err.y));
    }
  }
  html += "<h4>Reprojection errors</h4>";
  if (v_err.empty())
  {
    html += "<p><b>No view is well fitted: this calibration is likely wrong.</b></p>";
  }
  else
  {
    std::sort(v_err.begin(), v_err.end());
    double sum = 0., sum_sq = 0.;
    for (const double err : v_err)
    {
      sum += err;
      sum_sq += err * err;
    }
    html
        += QString("<p>Well fitted views: %1 out of %2<br/>Over their corners: median %3 px, mean %4 px, RMS %5 px</p>")
               .arg(nb_good_views)
               .arg(cam.v_views.size())
               .arg(v_err[v_err.size() / 2], 0, 'f', 3)
               .arg(sum / v_err.size(), 0, 'f', 3)
               .arg(std::sqrt(sum_sq / v_err.size()), 0, 'f', 3);
  }

  if (cam.id > 0 && !cam.v_T_cam0_2_cam.empty())
  {
    const auto&  v_T   = cam.v_T_cam0_2_cam;
    const double angle = std::acos(std::min(1., std::max(-1., (v_T[0] + v_T[5] + v_T[10] - 1.) / 2.))) * 180. / M_PI;
    html += QString("<h4>Transformation from camera 0 to camera %1</h4>").arg(cam.id) + kTable;
    for (int r = 0; r < 3; ++r)
    {
      html += "<tr>";
      for (int c = 0; c < 4; ++c)
      {
        html += QString("<td align='right'>%1</td>").arg(v_T[4 * r + c], 0, 'f', 6);
      }
      html += "</tr>";
    }
    html += QString("</table><p>Distance between the cameras: %1 m<br/>Rotation: %2 degrees</p>")
                .arg(std::sqrt(v_T[3] * v_T[3] + v_T[7] * v_T[7] + v_T[11] * v_T[11]), 0, 'f', 5)
                .arg(angle, 0, 'f', 3);

    if (!cam.v_trans_std.empty())
    {
      html += QString("<p>Std along x / y / z: ± %1 / %2 / %3 m<br/>Std around x / y / z: ± %4 / %5 / %6 degrees</p>")
                  .arg(cam.v_trans_std[0], 0, 'f', 6)
                  .arg(cam.v_trans_std[1], 0, 'f', 6)
                  .arg(cam.v_trans_std[2], 0, 'f', 6)
                  .arg(cam.v_rot_std_deg[0], 0, 'f', 4)
                  .arg(cam.v_rot_std_deg[1], 0, 'f', 4)
                  .arg(cam.v_rot_std_deg[2], 0, 'f', 4);
    }
    else
    {
      html += "<p>Std: not available</p>";
    }

    if (!cam.v_pairs.empty())
    {
      html += QString("<p>%1 image pair(s). Errors when the target is placed from the image of another camera: "
                      "median %2 px, RMS %3 px</p>")
                  .arg(cam.v_pairs.size())
                  .arg(cam.pairs_med_err, 0, 'f', 3)
                  .arg(cam.pairs_rmse_err, 0, 'f', 3);

      QString bad_pairs;
      for (const auto& pair : cam.v_pairs)
      {
        if (pair.med_err > CalibFrame::kMaxMedErr)
          bad_pairs += QString("<tr><td>%1</td><td align='right'>%2</td><td align='right'>%3</td></tr>")
                           .arg(QString::fromStdString(pair.img_name).toHtmlEscaped())
                           .arg(pair.ref_cam)
                           .arg(pair.med_err, 0, 'f', 3);
      }
      if (!bad_pairs.isEmpty())
      {
        html += "<h4>Image pairs that do not match this transformation</h4>" + kTable
                + "<tr><th align='left'>Image</th><th align='right'>Compared to camera</th><th align='right'>Median error (px)</th></tr>" + bad_pairs + "</table>";
      }
    }
  }
  m_summary->setHtml(html);
}

void
MainWindow::onExportClicked()
{
  const QString dir = QFileDialog::getExistingDirectory(this, "Folder of the undistorted images");
  if (dir.isEmpty())
  {
    return;
  }
  for (const auto& name : listImages(currentFolder()) + QStringList {kUndistortedCalibName})
  {
    if (QFileInfo::exists(QDir(dir).filePath(name)))
    {
      if (QMessageBox::question(
              this, "EZCalib", "Some files of this folder will be replaced, such as " + name + ". Continue?")
          != QMessageBox::Yes)
      {
        return;
      }
      break;
    }
  }
  exportUndistorted(dir);
}

void
MainWindow::exportUndistorted(const QString& _dir)
{
  // The original images must never be replaced
  for (const auto& report_cam : m_report.v_cameras)
  {
    if (QFileInfo(_dir).canonicalFilePath()
        == QFileInfo(QString::fromStdString(report_cam.input_images_path)).canonicalFilePath())
    {
      throw std::runtime_error("Choose another folder: this one contains the original images.");
    }
  }

  const auto&       cam    = m_report.v_cameras.at(currentCamera());
  const QString     folder = currentFolder();
  const QStringList images = listImages(folder);

  const double    scale = m_undist_scale->value() / 100.;
  QProgressDialog progress("Undistorting the images...", "Cancel", 0, static_cast<int>(images.size()), this);
  progress.setWindowModality(Qt::WindowModal);
  int nb_exported = 0;
  for (int i = 0; i < images.size() && !progress.wasCanceled(); ++i)
  {
    progress.setValue(i);
    const cv::Mat img = cv::imread(QDir(folder).filePath(images[i]).toStdString(), cv::IMREAD_COLOR);
    if (img.size() != cam.img_size)
    {
      continue;
    }
    const std::string path = QDir(_dir).filePath(images[i]).toStdString();
    if (!cv::imwrite(path, m_v_models[currentCamera()]->undistort(img, scale)))
    {
      throw std::runtime_error("Failed to write " + path);
    }
    ++nb_exported;
  }
  progress.setValue(static_cast<int>(images.size()));

  std::ofstream calib_file(QDir(_dir).filePath(kUndistortedCalibName).toStdString());
  calib_file << std::fixed << std::setprecision(9)
             << "%YAML:1.0\n---\n\n# Pinhole camera without distortion\nimage_size: [" << cam.img_size.width << ", "
             << cam.img_size.height << "]\nintrisics_parameters: [" << scale * cam.v_intrinsics[0] << ", "
             << scale * cam.v_intrinsics[1] << ", " << cam.v_intrinsics[2] << ", " << cam.v_intrinsics[3] << "]\n";
  calib_file.close();
  if (!calib_file)
  {
    throw std::runtime_error("Failed to write " + std::string(kUndistortedCalibName));
  }
  m_status->setText(QString("%1 undistorted image(s) out of %2 written to %3, with their intrinsics in %4.")
                        .arg(nb_exported)
                        .arg(images.size())
                        .arg(_dir, kUndistortedCalibName));
}
