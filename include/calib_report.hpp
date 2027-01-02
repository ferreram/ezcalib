#pragma once

#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "camera.hpp"

// Detailed results of a calibration (per view corners and reprojections), for display purposes.
// Written by the CLI with the --report option and read by the GUI.

struct ViewReport
{
  std::string img_name;
  double      med_err     = 0.;  // As reported by the calibration
  double      rmse_err    = 0.;
  int         nb_outliers = 0;
  bool        well_fitted = false;

  // Detected corners inside the image, and their reprojection with the final calibration
  std::vector<int>         v_ids;
  std::vector<cv::Point2d> v_obs;
  std::vector<cv::Point2d> v_proj;
};

struct CameraReport
{
  int         id = 0;  // Position in the config file, where some cameras might not be calibrated
  std::string input_images_path;
  std::string dist_model;
  bool        use_mono_focal = true;
  cv::Size    img_size;

  std::vector<double> v_intrinsics, v_intrinsics_std;  // fx, fy, cx, cy
  std::vector<double> v_dist, v_dist_std;
  std::vector<double> v_T_cam0_2_cam;  // 3x4, row major. Empty if it could not be estimated
  std::vector<double> v_trans_std, v_rot_std_deg;  // Of T_cam0_2_cam. Empty if they could not be estimated

  // Errors of the image pairs between this camera and the other ones
  std::vector<PairError> v_pairs;
  double                 pairs_med_err = -1., pairs_rmse_err = -1.;

  std::vector<ViewReport> v_views;
};

// Exit code of the CLI if the results were written, but without some of the cameras or transformations
constexpr int kIncompleteExitCode = 2;

struct CalibReport
{
  static constexpr int kVersion = 1;

  std::vector<CameraReport> v_cameras;   // Only the calibrated ones
  std::vector<std::string>  v_warnings;  // For all the cameras
};

CalibReport makeCalibReport(const std::vector<Camera>& _v_cameras, const std::vector<Eigen::Vector3d>& _v_tgt_coords);

// Both throw std::runtime_error on failure
void        writeCalibReport(const CalibReport& _report, const std::string& _path);
CalibReport readCalibReport(const std::string& _path);
