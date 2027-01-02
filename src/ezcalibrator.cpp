#include "ezcalibrator.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include <PoseLib/robust.h>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;

namespace
{

// RANSAC inlier threshold (in pixels) for the initial poses
constexpr double kRansacErr = 4.;

// Corners whose reprojection error (in pixels) is above this threshold are counted as outliers
constexpr double kOutlierErr = 1.;

// Minimum number of well fitted views required to refine the calibration
constexpr int kMinRefineViews = 3;

// Minimum number of image pairs to trust the transformation between two cameras
constexpr size_t kMinPairs = 3ul;

// Options shared by the estimators of the initial poses
poselib::AbsolutePoseOptions
getPoseOptions(const double _max_err)
{
  poselib::AbsolutePoseOptions options;
  options.max_error = _max_err;
  options.ransac.max_iterations = 1000;
  options.ransac.min_iterations = 100;
  options.ransac.success_prob = 0.999;

  // Final refinement on the inliers, with a robust loss as the camera model is only approximated
  options.bundle.loss_type = poselib::BundleOptions::LossType::CAUCHY;
  options.bundle.loss_scale = _max_err / kRansacErr;
  return options;
}

// Return false if the pose is not finite
bool
toSophus(const poselib::CameraPose& _pose, Sophus::SE3d& _T)
{
  if (!_pose.q.allFinite() || !_pose.t.allFinite())
  {
    return false;
  }

  // PoseLib stores the real part of the quaternion first
  _T = Sophus::SE3d(Sophus::SO3d(Eigen::Quaterniond(_pose.q[0], _pose.q[1], _pose.q[2], _pose.q[3])), _pose.t);
  return true;
}

void
printErrorStats(const std::string& _label, std::vector<double> _v_err)
{
  if (_v_err.empty())
  {
    std::cout << "\n" << _label << " reproj error: no observation!\n";
    return;
  }

  cv::Scalar mean, std;
  cv::meanStdDev(_v_err, mean, std);
  std::sort(_v_err.begin(), _v_err.end());

  const auto nb_inliers = std::lower_bound(_v_err.begin(), _v_err.end(), 1.) - _v_err.begin();

  std::cout << "\n" << _label << " reproj error (Mean / Std / Med) : " << mean[0] << " / " << std[0] << " / " << _v_err[_v_err.size() / 2]
            << "  (" << nb_inliers << " out of " << _v_err.size() << " corners below 1 px)\n";
}

// Reprojection error (in pixels) of a corner with the current calibration
double
computeCornerError(const Camera& _camera, const Eigen::Vector3d& _tgt_coord, const CalibFrame& _calib_frame, const size_t _corner_id)
{
  const cv::Point2f& corner = _calib_frame.m_v_corners_px[_corner_id];

  const Eigen::Vector2d dist_cam_pt = _camera.m_pdist_params->distortCamPoint(_calib_frame.m_T_world_2_cam * _tgt_coord);
  const Eigen::Vector2d px_proj = _camera.m_pcalib_params->projCamToImage(dist_cam_pt);

  return (Eigen::Vector2d(corner.x, corner.y) - px_proj).norm();
}

// Update the errors of the view from the current calibration, and return the error of each of its corners
std::vector<double>
updateViewErrors(const Camera& _camera, const std::vector<Eigen::Vector3d>& _v_tgt_coords, CalibFrame& _calib_frame)
{
  std::vector<double> v_err;
  v_err.reserve(_v_tgt_coords.size());

  double sum_sq_err = 0.;
  _calib_frame.nb_outliers = 0;

  for (size_t j = 0ul; j < _v_tgt_coords.size(); ++j)
  {
    const cv::Point2f& corner = _calib_frame.m_v_corners_px[j];
    if (!_camera.m_pcalib_params->isPointInImage(corner.x, corner.y))
    {
      continue;
    }

    const double err = computeCornerError(_camera, _v_tgt_coords[j], _calib_frame, j);
    v_err.push_back(err);
    sum_sq_err += err * err;
    _calib_frame.nb_outliers += err > kOutlierErr;
  }

  if (v_err.empty())
  {
    _calib_frame.rmse_err = std::numeric_limits<double>::max();
    _calib_frame.med_err = std::numeric_limits<double>::max();
    return v_err;
  }

  std::vector<double> v_sorted_err = v_err;
  std::nth_element(v_sorted_err.begin(), v_sorted_err.begin() + v_sorted_err.size() / 2, v_sorted_err.end());

  _calib_frame.rmse_err = std::sqrt(sum_sq_err / static_cast<double>(v_err.size()));
  _calib_frame.med_err = v_sorted_err[v_sorted_err.size() / 2];

  return v_err;
}

void
printViewsToCheck(const std::vector<CalibFrame>& _v_calib_frames)
{
  for (const auto& calib_frame : _v_calib_frames)
  {
    if (!calib_frame.isWellFitted() || calib_frame.nb_outliers > 0)
    {
      std::cout << (calib_frame.isWellFitted() ? "\nView with outliers: " : "\nBadly fitted view: ") << calib_frame.m_img_name
                << " (Median: " << calib_frame.med_err << " px / RMSE: " << calib_frame.rmse_err << " px / "
                << calib_frame.nb_outliers << " corners above " << kOutlierErr << " px)";
    }
  }
  std::cout << "\n";
}

} // namespace


EZCalibrator::EZCalibrator(const std::string& _config_file_path)
{
  setupCalibrationProblem(_config_file_path);
}

void 
EZCalibrator::runCalibration(Camera* _pcamera, const bool _skip_images /*= true*/)
{
  // Set m_pcamera to point on current camera to calibrate
  m_pcamera = _pcamera; 

  // Get image files in ascending order
  std::set<fs::path> set_ordered_images;

  for (const auto& file_path : fs::directory_iterator(m_pcamera->m_input_images_path))
  {
    const std::string& file_ext = file_path.path().extension();
    if (file_ext == ".png" || file_ext == ".jpg" || file_ext == ".jpeg" || file_ext == ".PNG" || file_ext == ".JPG" || file_ext == ".JPEG")
    {
      set_ordered_images.insert(file_path);
    }
  }

  // Process every images
  int nb_consec_bad_img = 0;
  for (auto it = set_ordered_images.begin(); it != set_ordered_images.end(); ++it)
  {
    std::cout << "\nAdding image : " << it->c_str() << "\n";

    const cv::Mat gray_img = cv::imread(it->c_str(), cv::IMREAD_GRAYSCALE);

    if (processImage(gray_img, it->filename()))
    {
      nb_consec_bad_img = 0;
    }
    else
    {
      if (!_skip_images)
      {
        std::cout << "\nNo target detected!\n";
        continue;
      }

      ++nb_consec_bad_img;
      // Stop on the last image, the outer loop then moves to end()
      for (int i=0; i < nb_consec_bad_img / 2 && std::next(it) != set_ordered_images.end(); ++i)
      {
        ++it;
      }
      std::cout << "\nNo target detected!  Going to skip the next " << nb_consec_bad_img / 2 << " images for speed-up\n";
    }
  }
  
  calibrateViews(_pcamera);
}

void
EZCalibrator::calibrateViews(Camera* _pcamera)
{
  m_pcamera = _pcamera;
  m_pcamera->m_is_calibrated = false;
  m_pcamera->m_v_warnings.clear();

  if (m_pcamera->m_v_calib_frames.empty())
  {
    throw std::runtime_error("No usable view of the calibration target in: " + m_pcamera->m_input_images_path);
  }

  initFocalFromViews();

  // Calibrate
  computeCalibration();

  // The initial poses might be wrong for some views
  recoverBadViews();

  // Calibrate again with the recovered views and without the remaining badly fitted ones
  const auto& v_frames = m_pcamera->m_v_calib_frames;
  const auto nb_good_views = std::count_if(v_frames.begin(), v_frames.end(),
                                           [](const CalibFrame& _frame) { return _frame.isWellFitted(); });

  if (nb_good_views >= kMinRefineViews)
  {
    refineCalibration();
  }
  else
  {
    std::ostringstream warning;
    warning << "Only " << nb_good_views << " views with a median error below " << CalibFrame::kMaxMedErr
            << " px: calibration not refined and likely inaccurate!";
    m_pcamera->addWarning(warning.str());
  }

  m_pcamera->m_is_calibrated = true;

  // Leave Camera pointer
  m_pcamera = nullptr;
}

bool 
EZCalibrator::processImage(const cv::Mat& _in_img, const std::string &_img_name /*= ""*/, const double _timestamp /*= -1.*/)
{
  if (_in_img.empty())
    return false;

  if (m_pcamera->m_pcalib_params == nullptr)
  {
    m_pcamera->setupInitialCalibration(_in_img.size());
  }

  std::vector<cv::Point2f> v_corners_pts;

  const bool success = m_pcalib_detector->detectTarget(_in_img, v_corners_pts);
  
  if (success)
  {
    addView(*m_pcamera, v_corners_pts, _img_name, _timestamp);
  }

  return success;
}

bool
EZCalibrator::addView(Camera& _camera, const std::vector<cv::Point2f>& _v_corners_px, const std::string& _img_name, const double _timestamp /*= -1.*/)
{
  Sophus::SE3d T_world_2_cam;
  double focal = -1.;

  if (computePoseAndFocal(_v_corners_px, m_pcalib_detector->getTargetCoords(), *_camera.m_pcalib_params, T_world_2_cam, focal))
  {
    _camera.m_v_calib_frames.emplace_back(_img_name, _timestamp, _v_corners_px, T_world_2_cam);
    _camera.m_v_calib_frames.back().m_ini_focal = focal;
    return true;
  }

  // Otherwise, rely on the prior focal
  std::vector<int> vinliers;

  const bool p3p_success = computeP3PRansac(_v_corners_px, 
                                            m_pcalib_detector->getTargetCoords(), 
                                            *_camera.m_pcalib_params, 
                                            nullptr,
                                            T_world_2_cam,
                                            vinliers);

  if (p3p_success)
  {
    _camera.m_v_calib_frames.emplace_back(_img_name, _timestamp, _v_corners_px, T_world_2_cam);
  }

  return p3p_success;
}

void
EZCalibrator::initFocalFromViews()
{
  auto& v_frames = m_pcamera->m_v_calib_frames;

  std::vector<double> v_focals;
  v_focals.reserve(v_frames.size());
  for (const auto& calib_frame : v_frames)
  {
    if (calib_frame.m_ini_focal > 0.)
    {
      v_focals.push_back(calib_frame.m_ini_focal);
    }
  }

  auto& calib_params = *m_pcamera->m_pcalib_params;
  const double prior_focal = calib_params.getMeanFocal();

  if (v_focals.empty())
  {
    std::cout << "\nInitial focal: " << prior_focal << " px, from prior_fov\n";
    return;
  }

  // The focal is poorly constrained by the views in which the target faces the camera: use the median
  std::nth_element(v_focals.begin(), v_focals.begin() + v_focals.size() / 2, v_focals.end());
  const double focal = v_focals[v_focals.size() / 2];

  std::cout << "\nInitial focal: " << focal << " px, estimated from " << v_focals.size() << " out of " << v_frames.size()
            << " views (" << prior_focal << " px from prior_fov)\n";

  const std::vector<double> v_pp = calib_params.getPrincipalPoint();
  calib_params.resetParameters(focal, v_pp[0], v_pp[1]);

  for (auto& calib_frame : v_frames)
  {
    // The poses computed with the prior focal have to be updated
    if (calib_frame.m_ini_focal <= 0.)
    {
      Sophus::SE3d T_world_2_cam;
      std::vector<int> vinliers;
      if (computeP3PRansac(calib_frame.m_v_corners_px, m_pcalib_detector->getTargetCoords(), calib_params, nullptr, T_world_2_cam, vinliers))
      {
        calib_frame.m_T_world_2_cam = T_world_2_cam;
      }
    }

    // Only used once, so that calibrating again starts from the last calibration
    calib_frame.m_ini_focal = -1.;
  }
}

void
EZCalibrator::recoverBadViews()
{
  const std::vector<Eigen::Vector3d>& v_tgt_coords = m_pcalib_detector->getTargetCoords();

  for (auto& calib_frame : m_pcamera->m_v_calib_frames)
  {
    if (calib_frame.isWellFitted())
    {
      continue;
    }

    CalibFrame new_frame = calib_frame;
    std::vector<int> vinliers;

    const bool p3p_success = computeP3PRansac(calib_frame.m_v_corners_px,
                                              v_tgt_coords,
                                              *m_pcamera->m_pcalib_params,
                                              m_pcamera->m_pdist_params.get(),
                                              new_frame.m_T_world_2_cam,
                                              vinliers);
    if (!p3p_success)
    {
      continue;
    }

    updateViewErrors(*m_pcamera, v_tgt_coords, new_frame);

    if (new_frame.med_err < calib_frame.med_err)
    {
      std::cout << "\nPose recomputed for view: " << calib_frame.m_img_name << " (Median error: "
                << calib_frame.med_err << " -> " << new_frame.med_err << " px)\n";
      calib_frame = new_frame;
    }
  }
}


void
EZCalibrator::computeCalibration()
{
  // Setup Calibration Optimization Problem!
  // =======================================
  ceres::Problem problem;
  ceres::LossFunctionWrapper* loss_function;
  loss_function = new ceres::LossFunctionWrapper(new ceres::CauchyLoss(1.0), ceres::TAKE_OWNERSHIP);

  // Setup Intrinsic & Distortion parameters
  std::vector<double> opt_focal_param = m_pcamera->m_pcalib_params->getFocal();
  std::vector<double> opt_pp_param = m_pcamera->m_pcalib_params->getPrincipalPoint();
  std::vector<double> opt_dist_param = m_pcamera->m_pdist_params->getDistParameters();
  
  // Setup Intrinsic & Distortion parameters
  problem.AddParameterBlock(opt_focal_param.data(), opt_focal_param.size());
  problem.AddParameterBlock(opt_pp_param.data(), opt_pp_param.size());
  problem.AddParameterBlock(opt_dist_param.data(), opt_dist_param.size());

  const std::vector<Eigen::Vector3d> &v_tgt_coords = m_pcalib_detector->getTargetCoords();

  // Setup residuals
  const size_t nb_views = m_pcamera->m_v_calib_frames.size();
  const size_t nb_residuals = nb_views * v_tgt_coords.size();

  std::vector<double> vini_err;
  vini_err.reserve(nb_residuals);

  for (auto& calib_frame : m_pcamera->m_v_calib_frames)
  {
    // auto to handle LocalParametrization / Manifold changes in Ceres
    auto *local_param = new AutoDiffLocalLeftSE3();
    problem.AddParameterBlock(calib_frame.m_T_world_2_cam.data(), 7, local_param);

    for (size_t j = 0ul; j < v_tgt_coords.size(); ++j)
    {
      if (!m_pcamera->m_pcalib_params->isPointInImage(calib_frame.m_v_corners_px[j].x, 
                                                      calib_frame.m_v_corners_px[j].y))
      {
        continue;
      }

      ceres::CostFunction* f = 
          m_pcamera->m_pdist_params->createCeresCostFunction(calib_frame.m_v_corners_px[j].x, 
                                                             calib_frame.m_v_corners_px[j].y,
                                                             v_tgt_coords[j]);

      problem.AddResidualBlock(
                  f, loss_function,
                  opt_focal_param.data(), 
                  opt_pp_param.data(),
                  opt_dist_param.data(),
                  calib_frame.m_T_world_2_cam.data());

      const Eigen::Vector2d px_obs(calib_frame.m_v_corners_px[j].x,calib_frame.m_v_corners_px[j].y);
      const Eigen::Vector2d dist_cam_pt = m_pcamera->m_pdist_params->distortCamPoint(calib_frame.m_T_world_2_cam * v_tgt_coords[j]);
      const Eigen::Vector2d px_proj = m_pcamera->m_pcalib_params->projCamToImage(dist_cam_pt);

      vini_err.push_back((px_obs - px_proj).norm());
    }
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::LinearSolverType::SPARSE_SCHUR;
  options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;

  options.num_threads = 8;
  options.max_num_iterations = 1000;

  options.minimizer_progress_to_stdout = false;

  ceres::Solver::Summary summary;
  
  std::cout << "\n\n=========================================\n";
  std::cout << "     Ceres based Calibration Optimization";
  std::cout << "\n=========================================\n";

  std::cout << "\n0. Initial Parameters to Optimize";
  std::cout << "\n=================================\n";
  
  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();

  std::cout << "\n\n1. Optimize Focal & Camera Poses";
  std::cout << "\n=================================\n";

  // Optimize Focal & Poses only first
  problem.SetParameterBlockConstant(opt_pp_param.data());
  problem.SetParameterBlockConstant(opt_dist_param.data());

  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;
  
  m_pcamera->m_pcalib_params->resetParameters(opt_focal_param, opt_pp_param);
  m_pcamera->m_pdist_params->resetParameters(opt_dist_param);

  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();

  std::cout << "\n\n2. Optimize Focal & Distortion & Camera Poses";
  std::cout << "\n==============================================\n";

  problem.SetParameterBlockVariable(opt_dist_param.data());
  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;

  m_pcamera->m_pcalib_params->resetParameters(opt_focal_param, opt_pp_param);
  m_pcamera->m_pdist_params->resetParameters(opt_dist_param);

  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();
  
  std::cout << "\n\n3. Optimize Focal & Principal Point & Distortion & Camera Poses";
  std::cout << "\n================================================================\n";

  problem.SetParameterBlockVariable(opt_pp_param.data());
  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;

  m_pcamera->m_pcalib_params->resetParameters(opt_focal_param, opt_pp_param);
  m_pcamera->m_pdist_params->resetParameters(opt_dist_param);

  std::vector<double> vopt_err;
  vopt_err.reserve(vini_err.size());

  for (auto& calib_frame : m_pcamera->m_v_calib_frames)
  {
    const std::vector<double> v_view_err = updateViewErrors(*m_pcamera, v_tgt_coords, calib_frame);
    vopt_err.insert(vopt_err.end(), v_view_err.begin(), v_view_err.end());
  }

  printErrorStats("Ini Obs", vini_err);
  printErrorStats("Opt Obs", vopt_err);
  printViewsToCheck(m_pcamera->m_v_calib_frames);

  estimateUncertainties(problem, summary, vopt_err, opt_focal_param, opt_pp_param, opt_dist_param);

  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();

  std::cout << "\n\nDone!\n\n";
  
  return;
}


void
EZCalibrator::refineCalibration()
{
  // Setup Calibration Optimization Problem!
  // =======================================
  ceres::Problem problem;
  ceres::LossFunctionWrapper* loss_function;
  loss_function = new ceres::LossFunctionWrapper(new ceres::CauchyLoss(1.0), ceres::TAKE_OWNERSHIP);

  // Setup Intrinsic & Distortion parameters
  // std::array<double,2> opt_focal_param = {m_pcamera->m_pcalib_params->m_fx, m_pcamera->m_pcalib_params->m_fy};
  // std::array<double,2> opt_pp_param = {m_pcamera->m_pcalib_params->m_cx, m_pcamera->m_pcalib_params->m_cy};
  std::vector<double> opt_focal_param = m_pcamera->m_pcalib_params->getFocal();
  std::vector<double> opt_pp_param = m_pcamera->m_pcalib_params->getPrincipalPoint();
  std::vector<double> opt_dist_param = m_pcamera->m_pdist_params->getDistParameters();
  
  // Setup Intrinsic & Distortion parameters
  problem.AddParameterBlock(opt_focal_param.data(), opt_focal_param.size());
  problem.AddParameterBlock(opt_pp_param.data(), opt_pp_param.size());
  problem.AddParameterBlock(opt_dist_param.data(), opt_dist_param.size());

  const std::vector<Eigen::Vector3d> &v_tgt_coords = m_pcalib_detector->getTargetCoords();

  // Setup residuals
  const size_t nb_views = m_pcamera->m_v_calib_frames.size();
  const size_t nb_residuals = nb_views * v_tgt_coords.size();

  std::vector<double> vini_err;
  vini_err.reserve(nb_residuals);

  // Views and corners used in this last pass
  std::vector<std::pair<const CalibFrame*, size_t>> v_used_corners;
  v_used_corners.reserve(nb_residuals);
  size_t nb_used_views = 0ul;
  size_t nb_corners = 0ul;

  for (auto& calib_frame : m_pcamera->m_v_calib_frames)
  {
    nb_corners += std::count_if(calib_frame.m_v_corners_px.begin(), calib_frame.m_v_corners_px.end(),
                                [&](const cv::Point2f& _px) { return m_pcamera->m_pcalib_params->isPointInImage(_px.x, _px.y); });

    if (!calib_frame.isWellFitted())
    {
      continue;
    }
    ++nb_used_views;

    // auto to handle LocalParametrization / Manifold changes in Ceres
    auto *local_param = new AutoDiffLocalLeftSE3();
    problem.AddParameterBlock(calib_frame.m_T_world_2_cam.data(), 7, local_param);

    // Adapted to the view, so that noisy views do not lose too many corners
    const double max_corner_err = std::max(kOutlierErr, 2.5 * calib_frame.med_err);

    for (size_t j = 0ul; j < v_tgt_coords.size(); ++j)
    {
      if (!m_pcamera->m_pcalib_params->isPointInImage(calib_frame.m_v_corners_px[j].x, 
                                                      calib_frame.m_v_corners_px[j].y))
      {
        continue;
      }

      // The robust loss only limits the effect of the outliers, and many of them in
      // a view would still bias the calibration: do not use them in this last pass
      const double err = computeCornerError(*m_pcamera, v_tgt_coords[j], calib_frame, j);
      if (err > max_corner_err)
      {
        continue;
      }

      vini_err.push_back(err);
      v_used_corners.emplace_back(&calib_frame, j);

      ceres::CostFunction* f = 
          m_pcamera->m_pdist_params->createCeresCostFunction(calib_frame.m_v_corners_px[j].x, 
                                                            calib_frame.m_v_corners_px[j].y,
                                                            v_tgt_coords[j]);

      problem.AddResidualBlock(
                  f, loss_function,
                  opt_focal_param.data(), 
                  opt_pp_param.data(),
                  opt_dist_param.data(),
                  calib_frame.m_T_world_2_cam.data());
    }
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::LinearSolverType::SPARSE_SCHUR;
  options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;

  options.num_threads = 8;
  options.max_num_iterations = 1000;

  options.minimizer_progress_to_stdout = false;

  ceres::Solver::Summary summary;
  
  std::cout << "\n\n=========================================\n";
  std::cout << "     Ceres based Calibration Refinement";
  std::cout << "\n=========================================\n";

  std::cout << "\n0. Initial Parameters to Refine";
  std::cout << "\n=================================\n";
  
  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();

  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;
  
  m_pcamera->m_pcalib_params->resetParameters(opt_focal_param, opt_pp_param);
  m_pcamera->m_pdist_params->resetParameters(opt_dist_param);

  std::cout << "\n1. Refined Calibration Parameters";
  std::cout << "\n=================================\n";

  std::vector<double> vopt_err;
  vopt_err.reserve(vini_err.size());

  for (auto& calib_frame : m_pcamera->m_v_calib_frames)
  {
    if (!calib_frame.isWellFitted())
    {
      continue;
    }

    const std::vector<double> v_view_err = updateViewErrors(*m_pcamera, v_tgt_coords, calib_frame);
    vopt_err.insert(vopt_err.end(), v_view_err.begin(), v_view_err.end());
  }

  printErrorStats("Ini Obs", vini_err);
  printErrorStats("Opt Obs", vopt_err);

  // Results without the outliers, along with what was excluded to get them
  std::vector<double> vfinal_err;
  vfinal_err.reserve(v_used_corners.size());
  for (const auto& corner : v_used_corners)
  {
    vfinal_err.push_back(computeCornerError(*m_pcamera, v_tgt_coords[corner.second], *corner.first, corner.second));
  }
  printErrorStats("Final Obs", vfinal_err);
  std::cout << "Final Obs used: " << v_used_corners.size() << " out of " << nb_corners << " corners, "
            << nb_used_views << " out of " << nb_views << " views\n";

  printViewsToCheck(m_pcamera->m_v_calib_frames);

  estimateUncertainties(problem, summary, vopt_err, opt_focal_param, opt_pp_param, opt_dist_param);

  m_pcamera->m_pcalib_params->displayParamsWithStd();
  m_pcamera->m_pdist_params->displayParamsWithStd();

  std::cout << "\n\nDone!\n\n";

  return;
}

void
EZCalibrator::estimateUncertainties(
  ceres::Problem& _problem,
  const ceres::Solver::Summary& _summary,
  const std::vector<double>& _v_err,
  const std::vector<double>& _focal_param,
  const std::vector<double>& _pp_param,
  const std::vector<double>& _dist_param
)
{
  // Estimate the corner noise without the outliers, which would otherwise inflate it
  std::vector<double> v_sorted_err = _v_err;
  std::sort(v_sorted_err.begin(), v_sorted_err.end());

  const double med_err = v_sorted_err.empty() ? 0. : v_sorted_err[v_sorted_err.size() / 2];
  const double max_err = std::max(kOutlierErr, 2.5 * med_err);

  double sum_sq_err = 0.;
  int nb_inliers = 0;
  for (const double err : v_sorted_err)
  {
    if (err <= max_err)
    {
      sum_sq_err += err * err;
      ++nb_inliers;
    }
  }

  const int nb_dof = 2 * nb_inliers - _summary.num_effective_parameters_reduced;

  const std::vector<const double*> v_params = {_focal_param.data(), _pp_param.data(), _dist_param.data()};

  ceres::Covariance::Options cov_options;
  ceres::Covariance ceres_covariance(cov_options);

  if (nb_dof <= 0 || !ceres_covariance.Compute(v_params, &_problem))
  {
    std::cout << "\nCovariance Estimation Failed!\n";
    std::cout << "The Jacobian is most likely rank deficient!\n\n";
    return;
  }

  // Ceres assumes residuals with unit variance (i.e. a corner noise of 1 px),
  // so scale the covariance with the noise variance estimated from the residuals
  const double noise_var = sum_sq_err / static_cast<double>(nb_dof);

  const auto get_scaled_cov = [&](const std::vector<double>& _param)
  {
    std::vector<double> vcov(_param.size()*_param.size());
    ceres_covariance.GetCovarianceBlock(_param.data(), _param.data(), vcov.data());
    for (auto& cov : vcov)
    {
      cov *= noise_var;
    }
    return vcov;
  };

  std::cout << "\nEstimated corner noise (std) : " << std::sqrt(noise_var) << " px\n";

  m_pcamera->m_pcalib_params->setFocalStd(get_scaled_cov(_focal_param));
  m_pcamera->m_pcalib_params->setPPStd(get_scaled_cov(_pp_param));
  m_pcamera->m_pdist_params->setDistParamsStd(get_scaled_cov(_dist_param));
}

// Compute Tcw, a focal and a distortion coef. with P5Pfr LO-RANSAC from PoseLib.
bool
EZCalibrator::computePoseAndFocal(
  const std::vector<cv::Point2f>& _v_px_obs,
  const std::vector<Eigen::Vector3d>& _v_wpts,
  const IntrinsicsParam& _calib_params,
  Sophus::SE3d& _T_world_2_cam,
  double& _focal
) const
{
  assert(_v_px_obs.size() == _v_wpts.size());

  std::vector<Eigen::Vector2d> v_px;
  std::vector<Eigen::Vector3d> v_wpts;
  v_px.reserve(_v_px_obs.size());
  v_wpts.reserve(_v_px_obs.size());

  for (size_t i = 0ul; i < _v_px_obs.size(); ++i)
  {
    if (_calib_params.isPointInImage(_v_px_obs[i].x, _v_px_obs[i].y))
    {
      v_px.emplace_back(_v_px_obs[i].x, _v_px_obs[i].y);
      v_wpts.push_back(_v_wpts[i]);
    }
  }

  // The minimal solver uses 5 points: ask for more to trust the result
  const size_t nb_min_inliers = _v_wpts.size() >= 32ul ? 32ul : 8ul;
  if (v_px.size() < nb_min_inliers)
  {
    return false;
  }

  poselib::AbsolutePoseOptions options = getPoseOptions(kRansacErr);
  options.estimate_focal_length = true;
  options.estimate_extra_params = true;

  // The division model handles both the usual lenses and the fisheye ones with a single coef.
  // The focal is only used to normalize the points, and the principal point is not estimated.
  const std::vector<double> v_pp = _calib_params.getPrincipalPoint();
  poselib::Image image;
  image.camera = poselib::Camera("SIMPLE_DIVISION", {_calib_params.getMeanFocal(), v_pp[0], v_pp[1], 0.}, 0, 0);

  std::vector<char> v_is_inlier;
  poselib::estimate_absolute_pose(v_px, v_wpts, options, &image, &v_is_inlier);

  const size_t nb_inliers = std::count_if(v_is_inlier.begin(), v_is_inlier.end(), [](const char _is_inlier) { return _is_inlier != 0; });
  const double focal = image.camera.focal();

  std::cout << "\n >>>>>>>> Pose + focal nb inliers : " << nb_inliers << " out of " << v_px.size() << " pts (focal: " << focal << " px)\n";

  // Reject the focals that do not correspond to any usual lens (FOV of about 5 to 170 degrees)
  const double img_size = 2. * std::max(v_pp[0], v_pp[1]);
  if (nb_inliers < nb_min_inliers || !(focal > 0.04 * img_size && focal < 12. * img_size) || !toSophus(image.pose, _T_world_2_cam))
  {
    return false;
  }

  _focal = focal;
  return true;
}

// Compute Tcw with P3P LO-RANSAC from PoseLib.
bool 
EZCalibrator::computeP3PRansac(
  const std::vector<cv::Point2f>& _v_px_obs,
  const std::vector<Eigen::Vector3d>& _v_wpts,
  const IntrinsicsParam& _calib_params,
  const DistParam* _pdist_params,
  Sophus::SE3d& _T_world_2_cam,
  std::vector<int>& _v_inliers
)
{
  assert(_v_px_obs.size() == _v_wpts.size());

  std::vector<Eigen::Vector2d> v_unpx;
  std::vector<Eigen::Vector3d> v_wpts;
  v_unpx.reserve(_v_px_obs.size());
  v_wpts.reserve(_v_px_obs.size());

  for (size_t i = 0ul; i < _v_px_obs.size(); ++i)
  {
    if (_calib_params.isPointInImage(_v_px_obs[i].x, _v_px_obs[i].y))
    {
      Eigen::Vector3d unpx = _calib_params.projImageToCam(Eigen::Vector2d(_v_px_obs[i].x,_v_px_obs[i].y));

      if (_pdist_params != nullptr)
      {
        const Eigen::Vector2d dist_pt = unpx.head<2>();
        unpx.head<2>() = _pdist_params->undistortCamPoint(dist_pt);

        // Skip the points for which the distortion can not be inverted
        if (!((_pdist_params->distortCamPoint(unpx[0], unpx[1]) - dist_pt).norm() < 1e-6))
        {
          continue;
        }
      }

      v_unpx.push_back(unpx.head<2>());
      v_wpts.push_back(_v_wpts[i]);
    }
  }

  if (v_unpx.size() < 32ul && m_pcalib_detector->getTargetCoords().size() >= 32ul)
  {
    std::cout << "Not enough measurements for P3P... Skipping frame!\n";
    return false;
  }

  // The points are already normalized, so the thresholds are as well
  const poselib::AbsolutePoseOptions options = getPoseOptions(kRansacErr / _calib_params.getMeanFocal());

  poselib::Image image;
  image.camera = poselib::Camera("SIMPLE_PINHOLE", {1., 0., 0.}, 0, 0);

  std::vector<char> v_is_inlier;
  poselib::estimate_absolute_pose(v_unpx, v_wpts, options, &image, &v_is_inlier);

  _v_inliers.clear();
  for (size_t i = 0ul; i < v_is_inlier.size(); ++i)
  {
    if (v_is_inlier[i])
    {
      _v_inliers.push_back(static_cast<int>(i));
    }
  }

  std::cout << "\n >>>>>>>> P3P nb inliers : " << _v_inliers.size() << " out of " << v_wpts.size() << " pts\n";

  // 3 points always fit a P3P solution: at least one more is needed to trust it
  const size_t nb_min_inliers = m_pcalib_detector->getTargetCoords().size() >= 32ul ? 32ul : 4ul;

  if (_v_inliers.size() < nb_min_inliers || !toSophus(image.pose, _T_world_2_cam))
  {
    std::cout << "P3P failed... Skipping frame!\n";
    return false;
  }

  return true;
}


void
EZCalibrator::runMultiCameraCalib(std::vector<Camera>& _v_cameras)
{
  // Setup Calibration Optimization Problem!
  // =======================================
  ceres::Problem problem;

  const size_t nb_cams = _v_cameras.size();

  std::vector<std::vector<double>> v_focal_param(nb_cams-1);
  std::vector<std::vector<double>> v_pp_param(nb_cams-1);
  std::vector<std::vector<double>> v_dist_param(nb_cams-1);

  const std::vector<Eigen::Vector3d> &v_tgt_coords = m_pcalib_detector->getTargetCoords();

  std::vector<Sophus::SE3d> v_opt_Tcic0;
  v_opt_Tcic0.reserve(nb_cams-1);

  const auto& cam0 = _v_cameras[0];

  for (auto& cam : _v_cameras)
  {
    cam.m_is_registered = false;
    cam.m_v_pair_errors.clear();
  }

  if (!cam0.m_is_calibrated)
  {
    _v_cameras[0].addWarning("cam0 is not calibrated: the transformations between the cameras can not be estimated!");
    return;
  }
  _v_cameras[0].m_is_registered = true;

  std::map<std::string, const CalibFrame*> map_frames0;
  for (const auto& calib_frame0 : cam0.m_v_calib_frames)
  {
    if (calib_frame0.isWellFitted())
    {
      map_frames0[calib_frame0.m_img_name] = &calib_frame0;
    }
  }

  // Views of cam0 and of each other camera taken simultaneously
  std::vector<std::vector<std::pair<const CalibFrame*, const CalibFrame*>>> v_pairs(nb_cams);

  // Setup Intrinsic & Distortion parameters
  for (size_t i = 1ul; i < nb_cams; ++i)
  {
    auto& camj = _v_cameras[i];

    // Always added, so that the transformations have the same order as the cameras
    v_opt_Tcic0.emplace_back();

    if (!camj.m_is_calibrated)
    {
      continue;
    }

    for (const auto& calib_framej : camj.m_v_calib_frames)
    {
      const auto it = map_frames0.find(calib_framej.m_img_name);
      if (calib_framej.isWellFitted() && it != map_frames0.end())
      {
        v_pairs[i].emplace_back(it->second, &calib_framej);
      }
    }

    std::cout << "\nMulti-Camera Calib -- Nb good pairs between cam0 and cam" << i << " : " << v_pairs[i].size() << "\n";

    if (v_pairs[i].empty())
    {
      camj.addWarning("No usable image pair between cam0 and cam" + std::to_string(i)
                      + ": their transformation is not estimated (images taken simultaneously must have the same name)");
      continue;
    }
    camj.m_is_registered = true;

    v_focal_param[i-1] = camj.m_pcalib_params->getFocal();
    v_pp_param[i-1] = camj.m_pcalib_params->getPrincipalPoint();
    v_dist_param[i-1] = camj.m_pdist_params->getDistParameters();

    problem.AddParameterBlock(v_focal_param[i-1].data(), v_focal_param[i-1].size());
    problem.AddParameterBlock(v_pp_param[i-1].data(), v_pp_param[i-1].size());
    problem.AddParameterBlock(v_dist_param[i-1].data(), v_dist_param[i-1].size());

    problem.SetParameterBlockConstant(v_focal_param[i-1].data());
    problem.SetParameterBlockConstant(v_pp_param[i-1].data());
    problem.SetParameterBlockConstant(v_dist_param[i-1].data());

    std::array<std::vector<double>,6ul> tab_Tcic0_v_coefs;
    for (size_t j=0ul; j < 6ul; ++j)
    {
      tab_Tcic0_v_coefs[j].reserve(v_pairs[i].size());
    }

    for (const auto& pair : v_pairs[i])
    {
      const Sophus::SE3d Tcic0 = pair.second->m_T_world_2_cam * pair.first->m_T_world_2_cam.inverse();
      const Sophus::Vector6d T_log = Tcic0.log();
      for (size_t l=0ul; l < 6ul; ++l)
      {
        tab_Tcic0_v_coefs[l].push_back(T_log[l]);
      }
    }

    const size_t med_idx = tab_Tcic0_v_coefs[0].size() / 2ul;
    Sophus::Vector6d med_T_log;
    for (size_t j=0ul; j < 6ul; ++j)
    {
      std::sort(tab_Tcic0_v_coefs[j].begin(), tab_Tcic0_v_coefs[j].end());
      med_T_log[j] = tab_Tcic0_v_coefs[j][med_idx];
    }

    v_opt_Tcic0.back() = Sophus::SE3d::exp(med_T_log);

    // auto to handle LocalParametrization / Manifold changes in Ceres
    auto *local_param = new AutoDiffLocalLeftSE3();
    problem.AddParameterBlock(v_opt_Tcic0.back().data(), 7, local_param);
  }

  if (problem.NumParameterBlocks() == 0)
  {
    return;
  }

  ceres::LossFunctionWrapper* loss_function;
  loss_function = new ceres::LossFunctionWrapper(new ceres::CauchyLoss(1.0), ceres::TAKE_OWNERSHIP);

  for (size_t i = 1ul; i < nb_cams; ++i)
  {
    const auto& camj = _v_cameras[i];

    for (const auto& pair : v_pairs[i])
    {
      const auto& v_corners_px = pair.second->m_v_corners_px;

      for (size_t k = 0ul; k < v_tgt_coords.size(); ++k)
      {
        if (!camj.m_pcalib_params->isPointInImage(v_corners_px[k].x, v_corners_px[k].y))
        {
          continue;
        }

        ceres::CostFunction* f = 
            camj.m_pdist_params->createCeresCostFunction(v_corners_px[k].x, 
                                                         v_corners_px[k].y,
                                                         pair.first->m_T_world_2_cam * v_tgt_coords[k]);

        problem.AddResidualBlock(
                    f, loss_function,
                    v_focal_param[i-1].data(), 
                    v_pp_param[i-1].data(),
                    v_dist_param[i-1].data(),
                    v_opt_Tcic0[i-1].data());
      }
    }
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::LinearSolverType::SPARSE_SCHUR;
  options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;

  options.num_threads = 8;
  options.max_num_iterations = 1000;

  options.minimizer_progress_to_stdout = false;

  ceres::Solver::Summary summary;
  
  std::cout << "\n\n=========================================\n";
  std::cout << "     Ceres based Extrinsic Calibration";
  std::cout << "\n=========================================\n";

  std::cout << "\n0. Initial Parameters";
  std::cout << "\n=================================\n";
  
  for (size_t i=0; i < nb_cams; ++i)
  {
    if (!_v_cameras[i].m_is_calibrated)
    {
      continue;
    }

    std::cout << "\nCam #" << i << ":\n";

    _v_cameras[i].m_pcalib_params->displayParamsWithStd();
    _v_cameras[i].m_pdist_params->displayParamsWithStd();

    if (i > 0 && _v_cameras[i].m_is_registered)
    {
      std::cout << "\nCam0 to Cam" << i << " 3x4 transformation:\n";
      std::cout << v_opt_Tcic0[i-1].matrix3x4() << "\n\n";
    }
  }

  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;
  
  std::cout << "\n1. Optimized Parameters ";
  std::cout << "\n=================================\n";

  for (size_t i=0ul; i < nb_cams; ++i)
  {
    if (!_v_cameras[i].m_is_calibrated)
    {
      continue;
    }

    std::cout << "\nCam #" << i << ":\n";

    _v_cameras[i].m_pcalib_params->displayParamsWithStd();
    _v_cameras[i].m_pdist_params->displayParamsWithStd();

    if (i > 0 && _v_cameras[i].m_is_registered)
    {
      std::cout << "\nCam0 to Cam" << i << " 3x4 transformation:\n";
      std::cout << v_opt_Tcic0[i-1].matrix3x4() << "\n\n";

      _v_cameras[i].m_T_cam0_2_cam = v_opt_Tcic0[i-1];
      checkRegistration(_v_cameras[i], i, v_pairs[i]);
    }
  }
}

void
EZCalibrator::checkRegistration(Camera& _camera, const size_t _cam_id, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs) const
{
  std::vector<double> v_all_err;
  std::vector<std::string> v_bad_pairs;

  for (const auto& pair : _v_pairs)
  {
    // Same view, but with the target placed from the image of cam0
    CalibFrame frame = *pair.second;
    frame.m_T_world_2_cam = _camera.m_T_cam0_2_cam * pair.first->m_T_world_2_cam;

    const std::vector<double> v_err = updateViewErrors(_camera, m_pcalib_detector->getTargetCoords(), frame);
    v_all_err.insert(v_all_err.end(), v_err.begin(), v_err.end());

    _camera.m_v_pair_errors.push_back({frame.m_img_name, frame.med_err});
    if (!frame.isWellFitted())
    {
      v_bad_pairs.push_back(frame.m_img_name);
    }
  }

  const std::string name = "cam0 and cam" + std::to_string(_cam_id);
  printErrorStats("Pairs of " + name, v_all_err);

  double sum_sq_err = 0.;
  for (const double err : v_all_err)
  {
    sum_sq_err += err * err;
  }
  std::nth_element(v_all_err.begin(), v_all_err.begin() + v_all_err.size() / 2, v_all_err.end());
  _camera.m_pairs_med_err = v_all_err[v_all_err.size() / 2];
  _camera.m_pairs_rmse_err = std::sqrt(sum_sq_err / static_cast<double>(v_all_err.size()));

  if (_v_pairs.size() < kMinPairs)
  {
    _camera.addWarning("Only " + std::to_string(_v_pairs.size()) + " image pair(s) between " + name
                       + ": their transformation is likely inaccurate!");
  }

  if (v_bad_pairs.empty())
  {
    return;
  }

  std::ostringstream warning;
  if (_camera.m_pairs_med_err > CalibFrame::kMaxMedErr)
  {
    warning << "The transformation between " << name << " is most likely wrong (median error of "
            << _camera.m_pairs_med_err << " px over their image pairs)!";
  }
  else
  {
    warning << v_bad_pairs.size() << " out of " << _v_pairs.size() << " image pairs of " << name
            << " do not match the other ones:";
    for (size_t i = 0ul; i < std::min<size_t>(v_bad_pairs.size(), 10ul); ++i)
    {
      warning << " " << v_bad_pairs[i];
    }
    warning << (v_bad_pairs.size() > 10ul ? " ..." : ".");
  }
  warning << " Check that the images with the same name were taken simultaneously";
  if (m_pcalib_detector->isSymmetric())
  {
    warning << ", and that the cameras have the same orientation: this chessboard looks the same upside down. "
            << "A board with an even number of squares in one direction and an odd one in the other avoids this";
  }
  warning << ".";
  _camera.addWarning(warning.str());
}

void 
EZCalibrator::setupCalibrationProblem(const std::string& _config_file_path)
{
  const cv::FileStorage fsSettings(_config_file_path, cv::FileStorage::READ);

  if(!fsSettings.isOpened()) 
  {
    std::cerr << "Failed to open settings file...";
    exit(-1);
  }

  const std::string target_type = fsSettings["target_type"].string();

  m_debug_display = static_cast<int>(fsSettings["debug"]);

  if (target_type == "aprilgrid")
  {
    const int nb_rows = fsSettings["target_nb_rows"];
    const int nb_cols = fsSettings["target_nb_cols"];

    const double tag_size = fsSettings["tag_size"];
    const double tag_space = fsSettings["tag_space"];

    // Optional settings
    const cv::FileNode node_adaptive = fsSettings["adaptive_subpix_window"];
    const cv::FileNode node_ratio = fsSettings["subpix_window_ratio"];

    const bool adaptive_subpix_window = node_adaptive.empty() ? true : static_cast<int>(node_adaptive) != 0;
    const double subpix_window_ratio = node_ratio.empty() ? AprilTagCalibDetector::kDefaultSubpixWindowRatio : node_ratio.real();

    m_pcalib_detector = std::make_unique<AprilTagCalibDetector>(nb_rows,
                                                                nb_cols,
                                                                tag_size,
                                                                tag_space,
                                                                m_debug_display,
                                                                adaptive_subpix_window,
                                                                subpix_window_ratio);
  }
  else if (target_type == "chessboard")
  {
    const int nb_rows = fsSettings["target_nb_rows"];
    const int nb_cols = fsSettings["target_nb_cols"];

    const double square_size = fsSettings["square_size"];

    m_pcalib_detector = std::make_unique<ChessboardCalibDetector>(nb_rows,
                                                                  nb_cols,
                                                                  square_size,
                                                                  m_debug_display);
  }
  else
  {
    std::cerr << "\nERROR!  Not implemented target type!\n";
    std::cerr << "\nProvided target type is : " << target_type;
    std::cerr << "\nImplemented target types are : chessboard / aprilgrid\n";
    exit(-1);
  }

  m_pcalib_detector->displayInfo();

  cv::waitKey(2000);
}
