#pragma once

#include <QWidget>
#include <vector>

#include "calib_config.hpp"

class QCheckBox;
class QComboBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QVBoxLayout;

// Form to edit the parameters of the calibration
class ConfigPanel : public QWidget
{
  Q_OBJECT

public:
  explicit ConfigPanel(QWidget* _parent = nullptr);

  CalibConfig config() const;
  void        setConfig(const CalibConfig& _config);

  // Uses these cameras instead of the current ones, and keeps the other parameters
  void setImagesFolders(const QStringList& _folders);

signals:
  void inputsChanged();  // The cameras or their image folders have changed

private:
  struct CameraForm
  {
    QGroupBox*   box;
    QLineEdit*   folder;
    QLabel*      nb_images;
    QCheckBox*   mono_focal;
    QComboBox*   dist_model;
    QLineEdit*   prior_fov;
    QPushButton* remove;
  };

  void addCamera(const CalibConfig::CameraConfig& _config);
  void updateCameraBoxes();
  void updateTargetForm();

  QVBoxLayout*            m_cams_layout;
  std::vector<CameraForm> m_v_cams;

  QComboBox* m_target_type;
  QSpinBox * m_rows, *m_cols;
  QWidget *  m_chessboard_form, *m_aprilgrid_form;
  QLabel*    m_target_help;
  QLineEdit *m_square_size, *m_tag_size, *m_tag_space;
  QComboBox* m_subpix_window;
  QLineEdit* m_subpix_ratio;
  QWidget*   m_multi_form;
  QComboBox* m_refine_intrinsics;
  QLineEdit* m_max_blur;
  QCheckBox* m_debug;
};
