#include "config_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleValidator>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>
#include <algorithm>

#include "target_detectors/aprilgrid_detector.hpp"

namespace
{

// A text field, and not a spin box, as the latter would round the values of the loaded configs
QLineEdit*
makeNumberEdit()
{
  auto* edit      = new QLineEdit;
  auto* validator = new QDoubleValidator(0., 1e6, 17, edit);
  validator->setLocale(QLocale::c());
  edit->setValidator(validator);
  return edit;
}

void
setNumber(QLineEdit* _edit, const double _val)
{
  _edit->setText(QString::number(_val, 'g', QLocale::FloatingPointShortest));
}

}  // namespace

ConfigPanel::ConfigPanel(QWidget* _parent)
    : QWidget(_parent)
{
  auto* layout = new QVBoxLayout(this);

  m_cams_layout = new QVBoxLayout;
  layout->addLayout(m_cams_layout);

  auto* add_cam = new QPushButton("Add a camera");
  add_cam->setToolTip("The other cameras are registered with respect to camera 0. Images taken simultaneously must "
                      "have the same name.");
  layout->addWidget(add_cam);
  connect(add_cam, &QPushButton::clicked, this, [this] {
    // The cameras of a rig are often identical
    CalibConfig::CameraConfig cam = config().v_cameras.back();
    cam.images_folder.clear();
    addCamera(cam);
    emit inputsChanged();
  });

  auto* target_box    = new QGroupBox("Calibration target");
  auto* target_layout = new QVBoxLayout(target_box);
  auto* target_form   = new QFormLayout;
  target_layout->addLayout(target_form);

  m_target_type = new QComboBox;
  m_target_type->addItem("Chessboard", "chessboard");
  m_target_type->addItem("AprilGrid", "aprilgrid");
  m_rows = new QSpinBox;
  m_cols = new QSpinBox;
  m_rows->setRange(0, 10000);
  m_cols->setRange(0, 10000);
  target_form->addRow("Type", m_target_type);
  target_form->addRow("Rows", m_rows);
  target_form->addRow("Columns", m_cols);

  m_square_size     = makeNumberEdit();
  m_chessboard_form = new QWidget;
  auto* chess_form  = new QFormLayout(m_chessboard_form);
  chess_form->setContentsMargins(0, 0, 0, 0);
  chess_form->addRow("Square size (m)", m_square_size);
  target_layout->addWidget(m_chessboard_form);

  m_tag_size       = makeNumberEdit();
  m_tag_space      = makeNumberEdit();
  m_aprilgrid_form = new QWidget;
  auto* april_form = new QFormLayout(m_aprilgrid_form);
  april_form->setContentsMargins(0, 0, 0, 0);
  april_form->addRow("Tag size (m)", m_tag_size);
  april_form->addRow("Tag spacing ratio", m_tag_space);
  m_tag_space->setToolTip("Space between two tags divided by the size of a tag");

  // No value: not written to the config file, so the default is the one of the calibration
  m_subpix_window = new QComboBox;
  m_subpix_window->addItem("Default");
  m_subpix_window->addItem("Fixed size", false);
  m_subpix_window->addItem("Adapted to the tags", true);
  m_subpix_window->setToolTip("Window used to refine the corners. The fixed one shifts the corners of the tags that "
                              "are smaller than about 40 px.\n"
                              "The log shows the one that is used.");
  m_subpix_ratio = makeNumberEdit();
  m_subpix_ratio->setPlaceholderText(
      QString("Default (%1)").arg(double(AprilTagCalibDetector::kDefaultSubpixWindowRatio)));
  m_subpix_ratio->setToolTip("Size of the adaptive window, above 0 and at most 1. Above 0.7, the corners get shifted.");
  april_form->addRow("Corner window", m_subpix_window);
  april_form->addRow("Window ratio", m_subpix_ratio);
  connect(m_subpix_window, static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged), this, [this] {
    const QVariant adaptive = m_subpix_window->currentData();
    m_subpix_ratio->setEnabled(!adaptive.isValid() || adaptive.toBool());
  });
  target_layout->addWidget(m_aprilgrid_form);

  m_target_help = new QLabel;
  m_target_help->setWordWrap(true);
  target_layout->addWidget(m_target_help);
  layout->addWidget(target_box);

  m_multi_form     = new QWidget;
  auto* multi_form = new QFormLayout(m_multi_form);
  multi_form->setContentsMargins(0, 0, 0, 0);
  m_refine_intrinsics = new QComboBox;
  m_refine_intrinsics->setObjectName("refine_intrinsics");
  m_refine_intrinsics->addItem("Default");
  m_refine_intrinsics->addItem("From each camera alone", false);
  m_refine_intrinsics->addItem("Refined all together", true);
  m_refine_intrinsics->setToolTip(
      "Intrinsics and distortion of the cameras. Refining them with all the cameras is usually more accurate.\n"
      "Otherwise, only the transformations between the cameras are optimized, and their uncertainty is not given.");
  multi_form->addRow("Intrinsics", m_refine_intrinsics);
  layout->addWidget(m_multi_form);

  auto* blur_form = new QFormLayout;
  m_max_blur      = makeNumberEdit();
  m_max_blur->setObjectName("max_blur");
  m_max_blur->setPlaceholderText("All the images are used");
  m_max_blur->setToolTip(
      "The images with a higher blur are not used, e.g. because the target or the camera was moving.\n"
      "It is the length of the motion in pixels, compared to the sharpest images of the camera. 3.5 is a good value.\n"
      "The log gives the blur of each image.");
  blur_form->addRow("Maximum blur (px)", m_max_blur);
  layout->addLayout(blur_form);

  m_debug = new QCheckBox("Show the detections during the calibration");
  m_debug->setToolTip("Same as 'debug: 1' in the config file: each image is displayed for half a second.");
  layout->addWidget(m_debug);
  layout->addStretch();

  connect(m_target_type,
          static_cast<void (QComboBox::*)(int)>(&QComboBox::currentIndexChanged),
          this,
          &ConfigPanel::updateTargetForm);

  setConfig(CalibConfig());
}

void
ConfigPanel::addCamera(const CalibConfig::CameraConfig& _config)
{
  CameraForm form;
  form.box     = new QGroupBox;
  auto* layout = new QFormLayout(form.box);

  form.folder = new QLineEdit(_config.images_folder);
  form.folder->setPlaceholderText("Folder of png or jpg images");
  auto* browse = new QPushButton("Browse...");
  auto* row    = new QHBoxLayout;
  row->addWidget(form.folder);
  row->addWidget(browse);
  layout->addRow("Images", row);

  form.nb_images = new QLabel;
  layout->addRow("", form.nb_images);

  form.dist_model = new QComboBox;
  form.dist_model->addItem("Radial, 1 coef. (rad1)", "rad1");
  form.dist_model->addItem("Radial, 2 coefs. (rad2)", "rad2");
  form.dist_model->addItem("Radial, 3 coefs. (rad3)", "rad3");
  form.dist_model->addItem("Rad-tan, 4 coefs. (radtan4)", "radtan4");
  form.dist_model->addItem("Rad-tan, 5 coefs. (radtan5)", "radtan5");
  form.dist_model->addItem("Rad-tan, 8 coefs. (radtan8)", "radtan8");
  form.dist_model->addItem("Kannala-Brandt, large FOV", "kannalabrandt");
  form.dist_model->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  form.dist_model->setMinimumContentsLength(18);
  form.dist_model->setCurrentIndex(form.dist_model->findData(_config.dist_model));
  layout->addRow("Distortion", form.dist_model);

  form.prior_fov = makeNumberEdit();
  form.prior_fov->setToolTip("Rough value, below 180 degrees. Only used if the focal can not be estimated from the images");
  setNumber(form.prior_fov, _config.prior_fov);
  layout->addRow("Prior FOV (deg)", form.prior_fov);

  form.mono_focal = new QCheckBox("Same focal along x and y");
  form.mono_focal->setChecked(_config.use_mono_focal);
  layout->addRow("", form.mono_focal);

  form.remove = new QPushButton("Remove this camera");
  layout->addRow("", form.remove);

  QLineEdit* folder = form.folder;
  connect(browse, &QPushButton::clicked, this, [this, folder] {
    const QString dir = QFileDialog::getExistingDirectory(this, "Folder of the images", folder->text());
    if (!dir.isEmpty())
    {
      folder->setText(dir);
    }
  });
  connect(folder, &QLineEdit::textChanged, this, [this] {
    updateCameraBoxes();
    emit inputsChanged();
  });
  connect(form.remove, &QPushButton::clicked, this, [this, box = form.box] {
    m_v_cams.erase(
        std::find_if(m_v_cams.begin(), m_v_cams.end(), [&](const CameraForm& _form) { return _form.box == box; }));
    box->hide();
    box->deleteLater();
    updateCameraBoxes();
    emit inputsChanged();
  });

  m_cams_layout->addWidget(form.box);
  m_v_cams.push_back(form);
  updateCameraBoxes();
}

void
ConfigPanel::updateCameraBoxes()
{
  m_multi_form->setVisible(m_v_cams.size() > 1);
  for (size_t i = 0; i < m_v_cams.size(); ++i)
  {
    auto& form = m_v_cams[i];
    form.box->setTitle(QString("Camera %1").arg(i));
    form.remove->setVisible(m_v_cams.size() > 1);

    const int nb = static_cast<int>(listImages(form.folder->text()).size());
    form.nb_images->setText(form.folder->text().isEmpty() ? "No folder selected"
                                                          : QString("%1 image(s) found").arg(nb));
  }
}

void
ConfigPanel::updateTargetForm()
{
  const bool is_chessboard = m_target_type->currentData() == "chessboard";
  m_chessboard_form->setVisible(is_chessboard);
  m_aprilgrid_form->setVisible(!is_chessboard);
  m_target_help->setText(is_chessboard ? "Rows and columns are numbers of squares, not of inner corners."
                                       : "Rows and columns are numbers of tags. They must be from the 36h11 family, "
                                         "with a black border of 2 cells as in the Kalibr targets.");
}

CalibConfig
ConfigPanel::config() const
{
  CalibConfig config;
  config.v_cameras.clear();
  for (const auto& form : m_v_cams)
  {
    CalibConfig::CameraConfig cam;
    cam.images_folder  = form.folder->text();
    cam.use_mono_focal = form.mono_focal->isChecked();
    cam.dist_model     = form.dist_model->currentData().toString();
    cam.prior_fov      = form.prior_fov->text().toDouble();
    config.v_cameras.push_back(cam);
  }

  config.target_type    = m_target_type->currentData().toString();
  config.target_nb_rows = m_rows->value();
  config.target_nb_cols = m_cols->value();
  config.square_size    = m_square_size->text().toDouble();
  config.tag_size       = m_tag_size->text().toDouble();
  config.tag_space      = m_tag_space->text().toDouble();
  if (m_subpix_window->currentData().isValid())
    config.adaptive_subpix_window = m_subpix_window->currentData().toBool();
  if (!m_subpix_ratio->text().isEmpty())
    config.subpix_window_ratio = m_subpix_ratio->text().toDouble();
  if (m_refine_intrinsics->currentData().isValid())
    config.refine_intrinsics = m_refine_intrinsics->currentData().toBool();
  if (!m_max_blur->text().isEmpty())
    config.max_blur = m_max_blur->text().toDouble();
  config.debug = m_debug->isChecked();
  return config;
}

void
ConfigPanel::setConfig(const CalibConfig& _config)
{
  for (auto& form : m_v_cams)
  {
    form.box->hide();
    form.box->deleteLater();
  }
  m_v_cams.clear();
  for (const auto& cam : _config.v_cameras)
  {
    addCamera(cam);
  }

  m_target_type->setCurrentIndex(m_target_type->findData(_config.target_type));
  m_rows->setValue(_config.target_nb_rows);
  m_cols->setValue(_config.target_nb_cols);
  setNumber(m_square_size, _config.square_size);
  setNumber(m_tag_size, _config.tag_size);
  setNumber(m_tag_space, _config.tag_space);
  m_subpix_window->setCurrentIndex(!_config.adaptive_subpix_window ? 0 : *_config.adaptive_subpix_window ? 2 : 1);
  m_subpix_ratio->clear();
  if (_config.subpix_window_ratio)
    setNumber(m_subpix_ratio, *_config.subpix_window_ratio);
  m_refine_intrinsics->setCurrentIndex(!_config.refine_intrinsics ? 0 : *_config.refine_intrinsics ? 2 : 1);
  m_max_blur->clear();
  if (_config.max_blur)
    setNumber(m_max_blur, *_config.max_blur);
  m_debug->setChecked(_config.debug);
  updateTargetForm();
  emit inputsChanged();
}

void
ConfigPanel::setImagesFolders(const QStringList& _folders)
{
  CalibConfig new_config = config();
  // The cameras of a rig are often identical
  const CalibConfig::CameraConfig last_cam = new_config.v_cameras.back();
  new_config.v_cameras.resize(_folders.size(), last_cam);
  for (int i = 0; i < _folders.size(); ++i)
  {
    new_config.v_cameras[i].images_folder = _folders[i];
  }
  setConfig(new_config);
}
