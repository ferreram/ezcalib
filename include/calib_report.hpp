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
  std::string input_images_path;
  std::string dist_model;
  bool        use_mono_focal = true;
  cv::Size    img_size;

  std::vector<double> v_intrinsics, v_intrinsics_std;  // fx, fy, cx, cy
  std::vector<double> v_dist, v_dist_std;
  std::vector<double> v_T_cam0_2_cam;  // 3x4, row major

  std::vector<ViewReport> v_views;
};

struct CalibReport
{
  static constexpr int kVersion = 1;

  std::vector<CameraReport> v_cameras;
};

CalibReport makeCalibReport(const std::vector<Camera>& _v_cameras, const std::vector<Eigen::Vector3d>& _v_tgt_coords);

// Both throw std::runtime_error on failure
void        writeCalibReport(const CalibReport& _report, const std::string& _path);
CalibReport readCalibReport(const std::string& _path);
