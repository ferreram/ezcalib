#pragma once

#include "calib_models.hpp"
#include "dist_models/dist_models.hpp"

#include <iostream>
#include <vector>
#include <memory>

#include <sophus/se3.hpp>

#include <opencv2/core.hpp>

struct CalibFrame
{
  CalibFrame(const std::string& _img_name,
            const double _timestamp,
            const std::vector<cv::Point2f>& _v_corners_px,
            const Sophus::SE3d& _T_world_2_cam)
    : m_img_name(_img_name)
    , m_timestamp(_timestamp)
    , m_v_corners_px(std::move(_v_corners_px))
    , m_T_world_2_cam(_T_world_2_cam)
  {}

  std::string m_img_name = "";
  double m_timestamp = -1.;
  std::vector<cv::Point2f> m_v_corners_px;
  Sophus::SE3d m_T_world_2_cam;

  // Focal (in pixels) estimated from this view only, along with its initial pose. Not set if negative.
  double m_ini_focal = -1.;

  // A view is badly fitted if its median reprojection error (in pixels) is above this threshold.
  // The median is used so that a few outliers do not reject a good view.
  static constexpr double kMaxMedErr = 1.;

  bool isWellFitted() const
  {
    return med_err <= kMaxMedErr;
  }

  // Reproj err
  double rmse_err = -1.;
  double med_err = -1.;
  int nb_outliers = 0;
};

class Camera
{
public:
  Camera(const std::string& _config_file_path);

  Camera(const std::string& _input_images_path,
         const bool _use_mono_focal,
         const std::string& _dist_model, 
         const double _prior_fov);

  void setupInitialDistortion();
  void setupInitialCalibration(const cv::Size& _img_size);

  Eigen::Vector2d undistortPx(const cv::Point2f& _corner_pt) const;

  void displayCalibrationParameters() const;
  void displayIntrinsicParameters() const;
  void displayDistortionParameters() const;
  void displayCameraInfo() const;
  
  int m_id = -1;

  std::string m_input_images_path;

  std::unique_ptr<IntrinsicsParam> m_pcalib_params;
  std::unique_ptr<DistParam> m_pdist_params;

  std::vector<CalibFrame> m_v_calib_frames;

  Sophus::SE3d m_T_cam0_2_cam;

  bool m_use_mono_focal = true;
  std::string m_dist_model = "";
  double m_prior_fov_deg = -1.;
};
