#pragma once

#include "camera.hpp"

#include "target_detectors/aprilgrid_detector.hpp"
#include "target_detectors/chessboard_detector.hpp"


class EZCalibrator
{
public:
  EZCalibrator(const std::string& _config_file_path);

  // Detect the target in all the images of the camera and calibrate it.
  // With _skip_images, some images are skipped after the ones without target. Do not use it with several
  // cameras: the skipped images are not the same for each camera, which loses image pairs.
  void runCalibration(Camera* _pcamera, const bool _skip_images = true);

  // Add a view from already detected corners, given in the order of the target coordinates.
  // The camera must have its initial calibration set (see Camera::setupInitialCalibration()).
  bool addView(Camera& _camera, const std::vector<cv::Point2f>& _v_corners_px, const std::string& _img_name, const double _timestamp = -1.);

  // Calibrate the camera from its current views
  void calibrateViews(Camera* _pcamera);

  // Register the cameras with respect to cam0. The ones that can not be registered only get a warning,
  // see Camera::m_is_registered.
  void runMultiCameraCalib(std::vector<Camera>& _v_cameras);

  const std::vector<Eigen::Vector3d>& getTargetCoords() const { return m_pcalib_detector->getTargetCoords(); }

private:

  bool processImage(const cv::Mat& _in_img, const std::string &_img_name = "", const double _timestamp = -1.);

  // Set the initial focal from the ones estimated in each view
  void initFocalFromViews();

  void computeCalibration();
  void refineCalibration();

  // Recompute the pose of the badly fitted views with the current calibration, including its distortion
  void recoverBadViews();

  void estimateUncertainties(ceres::Problem& _problem,
                             const ceres::Solver::Summary& _summary,
                             const std::vector<double>& _v_err,
                             const std::vector<double>& _focal_param,
                             const std::vector<double>& _pp_param,
                             const std::vector<double>& _dist_param);

  // Compute the errors of the image pairs used to register the camera, and warn if they are inconsistent
  void checkRegistration(Camera& _camera, const size_t _cam_id, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs) const;

  void setupCalibrationProblem(const std::string& _config_file_path);

  // Estimate the pose of a view along with a focal and a distortion coef., without prior calibration
  bool computePoseAndFocal(const std::vector<cv::Point2f>& _v_px_obs,
                           const std::vector<Eigen::Vector3d>& _v_wpts,
                           const IntrinsicsParam& _calib_params,
                           Sophus::SE3d& _T_world_2_cam,
                           double& _focal) const;

  bool computeP3PRansac(const std::vector<cv::Point2f>& _v_px_obs,
                        const std::vector<Eigen::Vector3d>& _v_wpts,
                        const IntrinsicsParam& _calib_params,
                        const DistParam* _pdist_params,
                        Sophus::SE3d& _T_world_2_cam,
                        std::vector<int>& _v_inliers);

  Camera* m_pcamera = nullptr;

  std::unique_ptr<CalibDetector> m_pcalib_detector;
  
  bool m_debug_display;
};
