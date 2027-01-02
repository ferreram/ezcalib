#pragma once

#include <QString>
#include <QStringList>
#include <optional>
#include <vector>

// Parameters of the calibration, stored in the same config files as the ones used by the CLI
struct CalibConfig
{
  struct CameraConfig
  {
    QString images_folder;
    bool    use_mono_focal = true;
    QString dist_model     = "radtan5";
    double  prior_fov      = 70.;
  };

  std::vector<CameraConfig> v_cameras = std::vector<CameraConfig>(1);

  QString target_type    = "chessboard";  // chessboard / aprilgrid
  int     target_nb_rows = 7;
  int     target_nb_cols = 12;
  double  square_size    = 0.05;
  double  tag_size       = 0.06;
  double  tag_space      = 0.25;

  // Optional settings of the AprilGrid. If they are not set, they are not written to the config file,
  // so that the calibration uses its own default values.
  std::optional<bool>   adaptive_subpix_window;
  std::optional<double> subpix_window_ratio;

  // Optional as well, only for several cameras
  std::optional<bool> refine_intrinsics;

  // Maximum blur of the images (in pixels). All of them are used if it is 0 or not set.
  std::optional<double> max_blur;

  bool debug = false;

  // Explains what would prevent the calibration from running (empty if nothing does)
  QString checkInputs() const;

  // Both throw std::runtime_error on failure
  void               save(const QString& _path) const;
  static CalibConfig load(const QString& _path);
};

// Names of the images of a folder that are used by the calibration, in the order they are processed
QStringList listImages(const QString& _folder);
