#pragma once

#include <map>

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

  // Register the cameras with respect to cam0, and refine their calibration all together (except their intrinsics and
  // distortion if refine_intrinsics is 0 in the config file). The ones that can not
  // be registered only get a warning and keep their calibration, see Camera::m_is_registered.
  void runMultiCameraCalib(std::vector<Camera>& _v_cameras);

  const std::vector<Eigen::Vector3d>& getTargetCoords() const { return m_pcalib_detector->getTargetCoords(); }

private:

  bool processImage(const cv::Mat& _in_img, const std::string &_img_name = "", const double _timestamp = -1.);

  // Remove the views that are more blurry than m_max_blur, compared to the sharpest ones of the camera.
  // Returns a warning if some of them had to be kept (empty otherwise).
  std::string rejectBlurryViews();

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

  // Well fitted views of each camera (or null) for each image name
  using ViewsMap = std::map<std::string, std::vector<CalibFrame*>>;

  // Transformation between two cameras, from their common images
  struct CameraLink
  {
    Sophus::SE3d m_T;
    double m_score = 0.;       // Number of image pairs, where the ones that do not agree count less
    bool m_is_matched = false; // False if most of the pairs do not agree, e.g. if the cameras are not synchronized
  };

  // Results of a registered camera, to go back to them if an optimization degrades them
  struct CameraState
  {
    std::unique_ptr<IntrinsicsParam> m_calib_params; // Null if the camera is not registered
    std::vector<double> m_v_dist, m_v_dist_std;
    std::vector<CalibFrame> m_v_frames;
    Sophus::SE3d m_T_cam0_2_cam;
  };
  using RigState = std::vector<CameraState>;

  RigState saveState(const std::vector<Camera>& _v_cameras) const;
  void restoreState(std::vector<Camera>& _v_cameras, const RigState& _state) const;

  // Maximum error (median, in pixels) of an image pair in _camera, when the target is placed from _ref_camera
  double getMaxPairError(const Camera& _ref_camera, const Camera& _camera) const;

  CameraLink linkCameras(const Camera& _ref_camera, const Camera& _camera, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs) const;

  // Compute the transformations with the current intrinsics, directly from cam0 or through other cameras.
  // Returns the cameras linked to cam0 by image pairs that match.
  std::vector<bool> registerCameras(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views) const;

  // Number of matching image pairs of the weakest link between cam0 and each camera
  std::vector<size_t> countMatchingPairs(const std::vector<Camera>& _v_cameras, const ViewsMap& _map_views) const;

  // Optimize the intrinsics, the transformations and the poses of the target together, for the cameras in _v_use_cam.
  // The views whose error is above _max_pair_err (in pixels) from the other cameras are not linked to them. If
  // negative, getMaxPairError() is used. Returns false if it fails, without any change.
  bool optimizeRig(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views, const std::vector<bool>& _v_use_cam, const double _max_pair_err) const;

  double computePairError(const Camera& _camera, const CalibFrame& _view, const Sophus::SE3d& _T_world_2_cam) const;
  std::vector<size_t> getInlierCorners(const Camera& _camera, const CalibFrame& _view) const;
  bool optimizePose(const Camera& _camera, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs, Sophus::SE3d& _T) const;

  // Compute the errors of the image pairs of the camera, and warn if they are inconsistent.
  // Returns true if the transformation can be trusted.
  bool checkRegistration(std::vector<Camera>& _v_cameras, const size_t _cam_id, const ViewsMap& _map_views, const size_t _nb_links, const bool _is_matched) const;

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

  // Whether the multi-camera calibration also optimizes the intrinsics and the distortion of the cameras
  bool m_refine_intrinsics = true;

  // Maximum blur of the images, as the length of a motion (in pixels). The blur is not measured if it is 0.
  double m_max_blur = 0.;
};
