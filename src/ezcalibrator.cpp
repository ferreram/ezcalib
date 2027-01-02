#include "ezcalibrator.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include "ceres_params/rig_reproj_cost.hpp"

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

// Minimum number of views to keep when the blurry ones are rejected
constexpr size_t kMinSharpViews = 5ul;

// The blur is relative to the edges of this quantile of the views of the camera: there can be many blurry ones, and the
// very sharpest one is not representative
constexpr double kSharpQuantile = 0.25;

// Minimum number of image pairs to trust the transformation between two cameras
constexpr size_t kMinPairs = 3ul;

// Maximum error (median, in pixels) of the image pairs when the calibration of each camera alone is not accurate enough
constexpr double kMaxIniPairErr = 10.;

// An image pair matches if its error is at most this number of times the error of the views of each camera, which does
// not depend on the synchronization. The limit is lower for the median of the pairs, as it varies less.
constexpr double kMaxPairErrRatio = 3.;
constexpr double kMaxMedPairErrRatio = 2.;

// Errors of the views (in pixels) below this threshold are not considered as more accurate
constexpr double kMinViewErr = 0.1;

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

// Variance of the corner noise (in pixels^2), without the outliers which would otherwise inflate it.
// Negative if there are not enough corners.
double
computeNoiseVariance(std::vector<double> _v_err, const int _nb_params)
{
  if (_v_err.empty())
  {
    return -1.;
  }
  std::sort(_v_err.begin(), _v_err.end());

  const double max_err = std::max(kOutlierErr, 2.5 * _v_err[_v_err.size() / 2]);

  double sum_sq_err = 0.;
  int nb_inliers = 0;
  for (const double err : _v_err)
  {
    if (err <= max_err)
    {
      sum_sq_err += err * err;
      ++nb_inliers;
    }
  }

  const int nb_dof = 2 * nb_inliers - _nb_params;
  return nb_dof > 0 ? sum_sq_err / static_cast<double>(nb_dof) : -1.;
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

  const std::string blur_warning = rejectBlurryViews();

  calibrateViews(_pcamera);

  // Added afterwards, as calibrateViews() clears the previous warnings
  if (!blur_warning.empty())
  {
    _pcamera->addWarning(blur_warning);
  }
}

std::string
EZCalibrator::rejectBlurryViews()
{
  auto& v_frames = m_pcamera->m_v_calib_frames;

  std::vector<double> v_spreads;
  for (const auto& calib_frame : v_frames)
  {
    if (calib_frame.m_edge_spread >= 0.)
    {
      v_spreads.push_back(calib_frame.m_edge_spread);
    }
  }
  if (v_spreads.empty())
  {
    return "";
  }

  std::sort(v_spreads.begin(), v_spreads.end());
  const double ref_spread = v_spreads[static_cast<size_t>(kSharpQuantile * static_cast<double>(v_spreads.size() - 1ul))];

  // The views whose blur is unknown are kept
  const auto get_blur = [&](const CalibFrame& _frame) { return _frame.m_edge_spread < 0. ? 0. : computeMotionBlur(_frame.m_edge_spread, ref_spread); };

  std::vector<double> v_blurs;
  for (const auto& calib_frame : v_frames)
  {
    v_blurs.push_back(get_blur(calib_frame));
  }
  std::sort(v_blurs.begin(), v_blurs.end());

  const size_t nb_sharp = std::upper_bound(v_blurs.begin(), v_blurs.end(), m_max_blur) - v_blurs.begin();
  const size_t nb_min_views = std::min(kMinSharpViews, v_frames.size());
  const double max_blur = nb_sharp < nb_min_views ? v_blurs[nb_min_views - 1ul] : m_max_blur;

  std::cout << "\n\nBlur of the images, as the length of a motion (spread of the edges in the sharp images: " << ref_spread << " px)\n";

  std::vector<CalibFrame> v_kept_frames;
  for (const auto& calib_frame : v_frames)
  {
    const double blur = get_blur(calib_frame);
    const bool is_kept = blur <= max_blur;

    // The GUI reads the names of the rejected images from these lines
    std::cout << (is_kept ? "Blur: " : "Too blurry: ") << calib_frame.m_img_name;
    if (calib_frame.m_edge_spread < 0.)
      std::cout << " (not measured)\n";
    else
      std::cout << " (" << blur << " px)\n";

    if (is_kept)
    {
      v_kept_frames.push_back(calib_frame);
    }
  }

  std::cout << "\nImages rejected because of their blur: " << v_frames.size() - v_kept_frames.size() << " out of " << v_frames.size()
            << " (max_blur: " << m_max_blur << " px)\n";

  v_frames = std::move(v_kept_frames);

  if (nb_sharp >= nb_min_views)
  {
    return "";
  }

  std::ostringstream warning;
  warning << "Only " << nb_sharp << " images with a blur below " << m_max_blur << " px: the " << v_frames.size()
          << " sharpest ones are used, up to " << max_blur << " px. The calibration is likely inaccurate!";
  return warning.str();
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
    const bool is_added = addView(*m_pcamera, v_corners_pts, _img_name, _timestamp);

    if (is_added && m_max_blur > 0.)
    {
      m_pcamera->m_v_calib_frames.back().m_edge_spread = measureEdgeSpread(_in_img, v_corners_pts, m_pcalib_detector->getTargetEdges());
    }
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
  const double noise_var = computeNoiseVariance(_v_err, _summary.num_effective_parameters_reduced);

  const std::vector<const double*> v_params = {_focal_param.data(), _pp_param.data(), _dist_param.data()};

  ceres::Covariance::Options cov_options;
  ceres::Covariance ceres_covariance(cov_options);

  if (!(noise_var > 0.) || !ceres_covariance.Compute(v_params, &_problem))
  {
    std::cout << "\nCovariance Estimation Failed!\n";
    std::cout << "The Jacobian is most likely rank deficient!\n\n";
    return;
  }

  // Ceres assumes residuals with unit variance (i.e. a corner noise of 1 px),
  // so scale the covariance with the noise variance estimated from the residuals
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
  const size_t nb_cams = _v_cameras.size();

  for (auto& cam : _v_cameras)
  {
    cam.m_is_registered = false;
    cam.m_v_pair_errors.clear();
    cam.m_trans_std.setZero();
    cam.m_rot_std_deg.setZero();
  }

  if (!_v_cameras[0].m_is_calibrated)
  {
    _v_cameras[0].addWarning("cam0 is not calibrated: the transformations between the cameras can not be estimated!");
    return;
  }

  // Well fitted views of each image name, i.e. taken simultaneously. Null for the cameras without such a view.
  ViewsMap map_views;
  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    if (!_v_cameras[i].m_is_calibrated)
    {
      continue;
    }

    for (auto& calib_frame : _v_cameras[i].m_v_calib_frames)
    {
      if (calib_frame.isWellFitted())
      {
        auto& v_views = map_views[calib_frame.m_img_name];
        v_views.resize(nb_cams, nullptr);
        v_views[i] = &calib_frame;
      }
    }
  }

  std::cout << "\n\n=========================================\n";
  std::cout << "     Ceres based Multi-Camera Calibration";
  std::cout << "\n=========================================\n";

  std::cout << "\nIntrinsics and distortion: " << (m_refine_intrinsics ? "refined with all the cameras\n" : "fixed to the calibration of each camera\n");

  // Transformations with the calibration of each camera alone
  std::vector<bool> v_is_matched = registerCameras(_v_cameras, map_views);

  for (size_t i = 1ul; i < nb_cams; ++i)
  {
    if (_v_cameras[i].m_is_calibrated && !_v_cameras[i].m_is_registered)
    {
      _v_cameras[i].addWarning("No usable image pair between cam" + std::to_string(i) + " and cam0, or a camera linked to it: "
                               "its transformation is not estimated (images taken simultaneously must have the same name)");
    }
  }

  const size_t nb_registered = std::count_if(_v_cameras.begin(), _v_cameras.end(), [](const Camera& _cam) { return _cam.m_is_registered; });
  if (nb_registered < 2ul)
  {
    return;
  }

  const auto all_matched = [&]
  {
    return static_cast<size_t>(std::count(v_is_matched.begin(), v_is_matched.end(), true)) == nb_registered;
  };

  // If some image pairs do not match, either the cameras are not synchronized, or the calibration of one of them alone
  // is not accurate enough, which the other ones can fix. Only keep the result in the second case: otherwise, the
  // calibration of each camera would be degraded.
  if (m_refine_intrinsics && !all_matched())
  {
    std::cout << "\nSome image pairs do not match: trying to optimize all the cameras together\n";

    const RigState ini_state = saveState(_v_cameras);
    const std::vector<bool> v_ini_is_matched = v_is_matched;

    std::vector<bool> v_all_cams(nb_cams);
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      v_all_cams[i] = _v_cameras[i].m_is_registered;
    }

    bool success = optimizeRig(_v_cameras, map_views, v_all_cams, kMaxIniPairErr);
    if (success)
    {
      v_is_matched = registerCameras(_v_cameras, map_views);
      success = all_matched();
    }

    if (!success)
    {
      std::cout << "\nThe image pairs still do not match: going back to the previous calibration\n";
      restoreState(_v_cameras, ini_state);
      v_is_matched = v_ini_is_matched;
    }
  }

  // Only the cameras that match are optimized together. Done twice, as the image pairs are checked with the
  // calibration given by the previous step.
  const bool is_optimized = std::count(v_is_matched.begin(), v_is_matched.end(), true) > 1
                            && optimizeRig(_v_cameras, map_views, v_is_matched, -1.)
                            && optimizeRig(_v_cameras, map_views, v_is_matched, -1.);

  const std::vector<size_t> v_nb_links = countMatchingPairs(_v_cameras, map_views);

  std::cout << "\nOptimized Parameters ";
  std::cout << "\n=================================\n";

  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    auto& cam = _v_cameras[i];
    if (!cam.m_is_registered)
    {
      continue;
    }

    std::cout << "\nCam #" << i << ":\n";

    cam.m_pcalib_params->displayParamsWithStd();
    cam.m_pdist_params->displayParamsWithStd();

    if (i == 0ul)
    {
      continue;
    }

    const bool is_reliable = checkRegistration(_v_cameras, i, map_views, v_nb_links[i], v_is_matched[i]);

    // It only reflects the noise of the corners, so it would be misleading for a wrong transformation
    if (!is_reliable || !is_optimized)
    {
      cam.m_trans_std.setZero();
      cam.m_rot_std_deg.setZero();
    }

    std::cout << "\nCam0 to Cam" << i << " 3x4 transformation:\n";
    std::cout << cam.m_T_cam0_2_cam.matrix3x4() << "\n";
    if (cam.hasTransformationStd())
    {
      std::cout << "\n Translation std : " << cam.m_trans_std.transpose();
      std::cout << "\n Rotation std (degrees) : " << cam.m_rot_std_deg.transpose() << "\n\n";
    }
    else
    {
      std::cout << "\n Std : not available\n\n";
    }
  }
}

EZCalibrator::RigState
EZCalibrator::saveState(const std::vector<Camera>& _v_cameras) const
{
  RigState state;
  for (const auto& cam : _v_cameras)
  {
    CameraState cam_state;
    if (cam.m_is_registered)
    {
      cam_state.m_calib_params.reset(new IntrinsicsParam(*cam.m_pcalib_params));
      cam_state.m_v_dist = cam.m_pdist_params->getDistParameters();
      cam_state.m_v_frames = cam.m_v_calib_frames;
      cam_state.m_T_cam0_2_cam = cam.m_T_cam0_2_cam;
    }
    cam_state.m_v_dist_std = cam.m_pdist_params->getDistParamsStd();
    state.push_back(std::move(cam_state));
  }
  return state;
}

void
EZCalibrator::restoreState(std::vector<Camera>& _v_cameras, const RigState& _state) const
{
  for (size_t i = 0ul; i < _v_cameras.size(); ++i)
  {
    auto& cam = _v_cameras[i];
    const auto& cam_state = _state[i];

    cam.m_is_registered = cam_state.m_calib_params != nullptr;
    if (!cam.m_is_registered)
    {
      continue;
    }

    cam.m_pcalib_params.reset(new IntrinsicsParam(*cam_state.m_calib_params));
    cam.m_pdist_params->resetParameters(cam_state.m_v_dist);

    // Set from the diagonal of the covariance
    const size_t nb_dist = cam_state.m_v_dist_std.size();
    std::vector<double> v_cov(nb_dist * nb_dist, 0.);
    for (size_t j = 0ul; j < nb_dist; ++j)
    {
      v_cov[nb_dist * j + j] = cam_state.m_v_dist_std[j] * cam_state.m_v_dist_std[j];
    }
    cam.m_pdist_params->setDistParamsStd(v_cov);

    // Copied one by one, to keep the pointers to the views valid
    std::copy(cam_state.m_v_frames.begin(), cam_state.m_v_frames.end(), cam.m_v_calib_frames.begin());
    cam.m_T_cam0_2_cam = cam_state.m_T_cam0_2_cam;
  }
}

double
EZCalibrator::getMaxPairError(const Camera& _ref_camera, const Camera& _camera) const
{
  const auto get_views_err = [](const Camera& _cam)
  {
    std::vector<double> v_err;
    for (const auto& calib_frame : _cam.m_v_calib_frames)
    {
      if (calib_frame.isWellFitted())
      {
        v_err.push_back(calib_frame.med_err);
      }
    }
    if (v_err.empty())
    {
      return 0.;
    }
    std::nth_element(v_err.begin(), v_err.begin() + v_err.size() / 2, v_err.end());
    return v_err[v_err.size() / 2];
  };

  // The errors of the other camera are converted to pixels of this one
  const double ref_err = get_views_err(_ref_camera) * _camera.m_pcalib_params->getMeanFocal() / _ref_camera.m_pcalib_params->getMeanFocal();
  return kMaxPairErrRatio * std::max(kMinViewErr, std::max(ref_err, get_views_err(_camera)));
}

EZCalibrator::CameraLink
EZCalibrator::linkCameras(const Camera& _ref_camera, const Camera& _camera, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs) const
{
  const double max_err = getMaxPairError(_ref_camera, _camera);

  CameraLink link;

  // Errors of the image pairs for a transformation, and a score that is the number of pairs without error
  const auto evaluate = [&](const Sophus::SE3d& _T, const size_t _step, std::vector<double>& _v_err)
  {
    double score = 0.;
    _v_err.clear();
    for (size_t k = 0ul; k < _v_pairs.size(); k += _step)
    {
      const double err = computePairError(_camera, *_v_pairs[k].second, _T * _v_pairs[k].first->m_T_world_2_cam);
      _v_err.push_back(err);
      score += 1. / (1. + err * err / (max_err * max_err));
    }
    return score;
  };

  // Start from the image pair that agrees the most with the other ones. A subset is enough, as the time is quadratic.
  const size_t step = _v_pairs.size() / 100ul + 1ul;
  std::vector<double> v_err;
  double best_score = -1.;
  for (size_t k = 0ul; k < _v_pairs.size(); k += step)
  {
    const Sophus::SE3d T = _v_pairs[k].second->m_T_world_2_cam * _v_pairs[k].first->m_T_world_2_cam.inverse();
    const double score = evaluate(T, step, v_err);
    if (score > best_score)
    {
      best_score = score;
      link.m_T = T;
    }
  }

  // Refine the transformation only, with a fixed calibration
  Sophus::SE3d opt_T = link.m_T;
  if (optimizePose(_camera, _v_pairs, opt_T))
  {
    std::vector<double> v_ini_err;
    if (evaluate(opt_T, 1ul, v_err) >= evaluate(link.m_T, 1ul, v_ini_err))
    {
      link.m_T = opt_T;
    }
  }

  link.m_score = evaluate(link.m_T, 1ul, v_err);
  std::nth_element(v_err.begin(), v_err.begin() + v_err.size() / 2, v_err.end());
  link.m_is_matched = v_err[v_err.size() / 2] <= max_err * kMaxMedPairErrRatio / kMaxPairErrRatio;
  return link;
}

std::vector<bool>
EZCalibrator::registerCameras(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views) const
{
  const size_t nb_cams = _v_cameras.size();

  std::vector<std::vector<CameraLink>> v_links(nb_cams, std::vector<CameraLink>(nb_cams));
  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    for (size_t j = i + 1ul; j < nb_cams; ++j)
    {
      std::vector<std::pair<const CalibFrame*, const CalibFrame*>> v_pairs;
      for (const auto& views : _map_views)
      {
        const CalibFrame *pview_i = views.second[i], *pview_j = views.second[j];
        if (pview_i != nullptr && pview_j != nullptr && pview_i->isWellFitted() && pview_j->isWellFitted())
        {
          v_pairs.emplace_back(pview_i, pview_j);
        }
      }

      if (!v_pairs.empty())
      {
        v_links[i][j] = linkCameras(_v_cameras[i], _v_cameras[j], v_pairs);
        v_links[j][i] = v_links[i][j];
        v_links[j][i].m_T = v_links[i][j].m_T.inverse();

        std::cout << "\nMulti-Camera Calib -- " << v_pairs.size() << " image pairs between cam" << i << " and cam" << j
                  << (v_links[i][j].m_is_matched ? "\n" : ", which do not match\n");
      }
    }
  }

  for (auto& cam : _v_cameras)
  {
    cam.m_is_registered = false;
  }
  _v_cameras[0].m_is_registered = true;
  _v_cameras[0].m_T_cam0_2_cam = Sophus::SE3d();

  std::vector<bool> v_is_matched(nb_cams, false);
  v_is_matched[0] = true;

  // Link the cameras one by one to the ones that are already registered. The links that match come first, then the
  // ones with the most image pairs that agree.
  while (true)
  {
    size_t best_i = 0ul, best_j = 0ul;
    std::pair<bool, double> best_link(false, 0.);
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      for (size_t j = 0ul; j < nb_cams; ++j)
      {
        if (!_v_cameras[i].m_is_registered || _v_cameras[j].m_is_registered)
        {
          continue;
        }

        const std::pair<bool, double> link(v_is_matched[i] && v_links[i][j].m_is_matched, v_links[i][j].m_score);
        if (link > best_link)
        {
          best_i = i;
          best_j = j;
          best_link = link;
        }
      }
    }

    if (!(best_link.second > 0.))
    {
      break;
    }

    _v_cameras[best_j].m_T_cam0_2_cam = v_links[best_i][best_j].m_T * _v_cameras[best_i].m_T_cam0_2_cam;
    _v_cameras[best_j].m_is_registered = true;
    v_is_matched[best_j] = best_link.first;
  }

  return v_is_matched;
}

std::vector<size_t>
EZCalibrator::countMatchingPairs(const std::vector<Camera>& _v_cameras, const ViewsMap& _map_views) const
{
  const size_t nb_cams = _v_cameras.size();

  std::vector<std::vector<size_t>> v_nb_pairs(nb_cams, std::vector<size_t>(nb_cams, 0ul));
  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    for (size_t j = i + 1ul; j < nb_cams; ++j)
    {
      if (!_v_cameras[i].m_is_registered || !_v_cameras[j].m_is_registered)
      {
        continue;
      }

      const double max_err = getMaxPairError(_v_cameras[i], _v_cameras[j]);
      for (const auto& views : _map_views)
      {
        if (views.second[i] != nullptr && views.second[j] != nullptr
            && computePairError(_v_cameras[j], *views.second[j], _v_cameras[j].m_T_cam0_2_cam * _v_cameras[i].m_T_cam0_2_cam.inverse()
                                                                     * views.second[i]->m_T_world_2_cam) <= max_err)
        {
          ++v_nb_pairs[i][j];
          ++v_nb_pairs[j][i];
        }
      }
    }
  }

  // Path from cam0 to each camera whose weakest link has the most pairs
  std::vector<size_t> v_nb_links(nb_cams, 0ul);
  std::vector<bool> v_is_done(nb_cams, false);
  v_nb_links[0] = std::numeric_limits<size_t>::max();
  for (size_t n = 0ul; n < nb_cams; ++n)
  {
    size_t best_i = nb_cams;
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      if (!v_is_done[i] && (best_i == nb_cams || v_nb_links[i] > v_nb_links[best_i]))
      {
        best_i = i;
      }
    }
    v_is_done[best_i] = true;
    for (size_t j = 0ul; j < nb_cams; ++j)
    {
      if (!v_is_done[j])
      {
        v_nb_links[j] = std::max(v_nb_links[j], std::min(v_nb_links[best_i], v_nb_pairs[best_i][j]));
      }
    }
  }
  return v_nb_links;
}

bool
EZCalibrator::optimizeRig(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views, const std::vector<bool>& _v_use_cam, const double _max_pair_err) const
{
  const size_t nb_cams = _v_cameras.size();
  const std::vector<Eigen::Vector3d>& v_tgt_coords = m_pcalib_detector->getTargetCoords();

  // Poses of the target with respect to cam0. All the cameras share the same pose in an image, except
  // the ones that do not match, e.g. if they are not synchronized: they only constrain their intrinsics.
  struct TargetPose
  {
    Sophus::SE3d m_T_world_2_cam0;
    std::vector<std::pair<size_t, CalibFrame*>> m_v_views;
  };
  std::vector<TargetPose> v_poses;

  for (const auto& views : _map_views)
  {
    std::vector<std::pair<size_t, CalibFrame*>> v_remaining;
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      if (_v_use_cam[i] && views.second[i] != nullptr && views.second[i]->isWellFitted())
      {
        v_remaining.emplace_back(i, views.second[i]);
      }
    }

    while (!v_remaining.empty())
    {
      // Use the pose from the camera that matches most of the other ones
      TargetPose best_pose;
      for (const auto& ref_view : v_remaining)
      {
        TargetPose pose;
        pose.m_T_world_2_cam0 = _v_cameras[ref_view.first].m_T_cam0_2_cam.inverse() * ref_view.second->m_T_world_2_cam;
        for (const auto& view : v_remaining)
        {
          const double max_pair_err = _max_pair_err > 0. ? _max_pair_err : getMaxPairError(_v_cameras[ref_view.first], _v_cameras[view.first]);
          if (view.first == ref_view.first
              || computePairError(_v_cameras[view.first], *view.second, _v_cameras[view.first].m_T_cam0_2_cam * pose.m_T_world_2_cam0) <= max_pair_err)
          {
            pose.m_v_views.push_back(view);
          }
        }
        if (pose.m_v_views.size() > best_pose.m_v_views.size())
        {
          best_pose = pose;
        }
      }

      v_remaining.erase(std::remove_if(v_remaining.begin(), v_remaining.end(),
                                       [&](const std::pair<size_t, CalibFrame*>& _view) {
                                         return std::find(best_pose.m_v_views.begin(), best_pose.m_v_views.end(), _view)
                                                != best_pose.m_v_views.end();
                                       }),
                        v_remaining.end());
      v_poses.push_back(best_pose);
    }
  }

  // Setup Calibration Optimization Problem!
  // =======================================
  ceres::Problem problem;
  ceres::LossFunctionWrapper* loss_function;
  loss_function = new ceres::LossFunctionWrapper(new ceres::CauchyLoss(1.0), ceres::TAKE_OWNERSHIP);

  std::vector<std::vector<double>> v_focal_param(nb_cams);
  std::vector<std::vector<double>> v_pp_param(nb_cams);
  std::vector<std::vector<double>> v_dist_param(nb_cams);
  std::vector<Sophus::SE3d> v_opt_Tcic0(nb_cams);

  // The cameras that share no pose with another one can not be moved
  std::vector<bool> v_is_linked(nb_cams, false);
  for (const auto& pose : v_poses)
  {
    for (const auto& view : pose.m_v_views)
    {
      v_is_linked[view.first] = v_is_linked[view.first] || pose.m_v_views.size() > 1ul;
    }
  }

  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    const auto& cam = _v_cameras[i];
    if (!_v_use_cam[i])
    {
      continue;
    }

    v_focal_param[i] = cam.m_pcalib_params->getFocal();
    v_pp_param[i] = cam.m_pcalib_params->getPrincipalPoint();
    v_dist_param[i] = cam.m_pdist_params->getDistParameters();
    v_opt_Tcic0[i] = cam.m_T_cam0_2_cam;

    problem.AddParameterBlock(v_focal_param[i].data(), v_focal_param[i].size());
    problem.AddParameterBlock(v_pp_param[i].data(), v_pp_param[i].size());
    problem.AddParameterBlock(v_dist_param[i].data(), v_dist_param[i].size());

    if (!m_refine_intrinsics)
    {
      problem.SetParameterBlockConstant(v_focal_param[i].data());
      problem.SetParameterBlockConstant(v_pp_param[i].data());
      problem.SetParameterBlockConstant(v_dist_param[i].data());
    }

    // auto to handle LocalParametrization / Manifold changes in Ceres
    auto *local_param = new AutoDiffLocalLeftSE3();
    problem.AddParameterBlock(v_opt_Tcic0[i].data(), 7, local_param);

    if (i == 0ul || !v_is_linked[i])
    {
      problem.SetParameterBlockConstant(v_opt_Tcic0[i].data());
    }
  }

  for (auto& pose : v_poses)
  {
    auto *local_param = new AutoDiffLocalLeftSE3();
    problem.AddParameterBlock(pose.m_T_world_2_cam0.data(), 7, local_param);

    for (const auto& view : pose.m_v_views)
    {
      const size_t cam_id = view.first;
      const auto& cam = _v_cameras[cam_id];

      for (const size_t j : getInlierCorners(cam, *view.second))
      {
        const cv::Point2f& corner = view.second->m_v_corners_px[j];

        problem.AddResidualBlock(
                    new RigReprojCost(cam.m_pdist_params->createCeresCostFunction(corner.x, corner.y, v_tgt_coords[j])),
                    loss_function,
                    v_focal_param[cam_id].data(),
                    v_pp_param[cam_id].data(),
                    v_dist_param[cam_id].data(),
                    v_opt_Tcic0[cam_id].data(),
                    pose.m_T_world_2_cam0.data());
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
  ceres::Solve(options, &problem, &summary);

  std::cout << summary.FullReport() << std::endl;

  if (!summary.IsSolutionUsable())
  {
    std::cout << "\nThe joint optimization of the cameras failed!\n";
    return false;
  }

  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    if (_v_use_cam[i])
    {
      _v_cameras[i].m_pcalib_params->resetParameters(v_focal_param[i], v_pp_param[i]);
      _v_cameras[i].m_pdist_params->resetParameters(v_dist_param[i]);
      _v_cameras[i].m_T_cam0_2_cam = v_opt_Tcic0[i];
    }
  }

  // Errors of the corners with the shared poses, to estimate their noise
  std::vector<double> v_err;
  for (const auto& pose : v_poses)
  {
    for (const auto& view : pose.m_v_views)
    {
      const auto& cam = _v_cameras[view.first];

      view.second->m_T_world_2_cam = cam.m_T_cam0_2_cam * pose.m_T_world_2_cam0;
      const std::vector<double> v_view_err = updateViewErrors(cam, v_tgt_coords, *view.second);
      v_err.insert(v_err.end(), v_view_err.begin(), v_view_err.end());

      // Each view then gets its own pose, so that its errors only depend on the calibration of its camera
      const std::vector<std::pair<const CalibFrame*, const CalibFrame*>> v_own_pair = {{nullptr, view.second}};
      Sophus::SE3d T_world_2_cam = view.second->m_T_world_2_cam;
      if (optimizePose(cam, v_own_pair, T_world_2_cam))
      {
        view.second->m_T_world_2_cam = T_world_2_cam;
        updateViewErrors(cam, v_tgt_coords, *view.second);
      }
    }
  }

  // With fixed intrinsics, the uncertainty of the transformations would ignore the errors of the intrinsics, which
  // are the main source of error: it would be far too optimistic. The one of the intrinsics is unchanged.
  if (!m_refine_intrinsics)
  {
    return true;
  }

  std::vector<const double*> v_params;
  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    if (_v_use_cam[i])
    {
      v_params.insert(v_params.end(), {v_focal_param[i].data(), v_pp_param[i].data(), v_dist_param[i].data()});
      if (i > 0ul && v_is_linked[i])
      {
        v_params.push_back(v_opt_Tcic0[i].data());
      }
    }
  }

  const double noise_var = computeNoiseVariance(v_err, summary.num_effective_parameters_reduced);

  ceres::Covariance::Options cov_options;
  ceres::Covariance ceres_covariance(cov_options);
  if (!(noise_var > 0.) || !ceres_covariance.Compute(v_params, &problem))
  {
    std::cout << "\nCovariance Estimation Failed!\n";
    std::cout << "The Jacobian is most likely rank deficient!\n\n";
    for (auto& cam : _v_cameras)
    {
      cam.m_trans_std.setZero();
      cam.m_rot_std_deg.setZero();
    }
    return true;
  }

  std::cout << "\nEstimated corner noise (std) : " << std::sqrt(noise_var) << " px\n";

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

  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    auto& cam = _v_cameras[i];
    if (!_v_use_cam[i])
    {
      continue;
    }

    cam.m_pcalib_params->setFocalStd(get_scaled_cov(v_focal_param[i]));
    cam.m_pcalib_params->setPPStd(get_scaled_cov(v_pp_param[i]));
    cam.m_pdist_params->setDistParamsStd(get_scaled_cov(v_dist_param[i]));

    if (i > 0ul && v_is_linked[i])
    {
      Eigen::Matrix<double,6,6,Eigen::RowMajor> cov;
      ceres_covariance.GetCovarianceBlockInTangentSpace(v_opt_Tcic0[i].data(), v_opt_Tcic0[i].data(), cov.data());
      cov *= noise_var;

      // The increments are applied on the left (translation first): they also rotate the translation
      Eigen::Matrix<double,3,6> J_trans;
      J_trans << Eigen::Matrix3d::Identity(), -Sophus::SO3d::hat(cam.m_T_cam0_2_cam.translation());

      cam.m_trans_std = (J_trans * cov * J_trans.transpose()).diagonal().cwiseSqrt();
      cam.m_rot_std_deg = cov.bottomRightCorner<3,3>().diagonal().cwiseSqrt() * 180. / M_PI;
    }
  }

  return true;
}

// Error (median, in pixels) of a view for another pose of the target
double
EZCalibrator::computePairError(const Camera& _camera, const CalibFrame& _view, const Sophus::SE3d& _T_world_2_cam) const
{
  CalibFrame frame = _view;
  frame.m_T_world_2_cam = _T_world_2_cam;
  updateViewErrors(_camera, m_pcalib_detector->getTargetCoords(), frame);
  return frame.med_err;
}

// Corners of a view that match the calibration of its camera
std::vector<size_t>
EZCalibrator::getInlierCorners(const Camera& _camera, const CalibFrame& _view) const
{
  const std::vector<Eigen::Vector3d>& v_tgt_coords = m_pcalib_detector->getTargetCoords();

  // Adapted to the view, so that noisy views do not lose too many corners
  const double max_corner_err = std::max(kOutlierErr, 2.5 * _view.med_err);

  std::vector<size_t> v_ids;
  for (size_t j = 0ul; j < v_tgt_coords.size(); ++j)
  {
    if (_camera.m_pcalib_params->isPointInImage(_view.m_v_corners_px[j].x, _view.m_v_corners_px[j].y)
        && computeCornerError(_camera, v_tgt_coords[j], _view, j) <= max_corner_err)
    {
      v_ids.push_back(j);
    }
  }
  return v_ids;
}

// Optimize a pose with a fixed calibration. It is the transformation between two cameras for pairs of views, where the
// first one gives the pose of the target, or the pose of the target in the camera if this first view is null.
bool
EZCalibrator::optimizePose(const Camera& _camera, const std::vector<std::pair<const CalibFrame*, const CalibFrame*>>& _v_pairs, Sophus::SE3d& _T) const
{
  const std::vector<Eigen::Vector3d>& v_tgt_coords = m_pcalib_detector->getTargetCoords();

  std::vector<double> focal_param = _camera.m_pcalib_params->getFocal();
  std::vector<double> pp_param = _camera.m_pcalib_params->getPrincipalPoint();
  std::vector<double> dist_param = _camera.m_pdist_params->getDistParameters();

  ceres::Problem problem;
  auto *loss_function = new ceres::LossFunctionWrapper(new ceres::CauchyLoss(1.0), ceres::TAKE_OWNERSHIP);
  auto *local_param = new AutoDiffLocalLeftSE3();

  // Added first, as there might be no corner that fits
  problem.AddParameterBlock(focal_param.data(), focal_param.size());
  problem.AddParameterBlock(pp_param.data(), pp_param.size());
  problem.AddParameterBlock(dist_param.data(), dist_param.size());
  problem.AddParameterBlock(_T.data(), 7, local_param);
  problem.SetParameterBlockConstant(focal_param.data());
  problem.SetParameterBlockConstant(pp_param.data());
  problem.SetParameterBlockConstant(dist_param.data());

  size_t nb_corners = 0ul;
  for (const auto& pair : _v_pairs)
  {
    const Sophus::SE3d T_world_2_ref = pair.first != nullptr ? pair.first->m_T_world_2_cam : Sophus::SE3d();
    for (const size_t j : getInlierCorners(_camera, *pair.second))
    {
      problem.AddResidualBlock(
                  _camera.m_pdist_params->createCeresCostFunction(pair.second->m_v_corners_px[j].x, pair.second->m_v_corners_px[j].y, T_world_2_ref * v_tgt_coords[j]),
                  loss_function,
                  focal_param.data(),
                  pp_param.data(),
                  dist_param.data(),
                  _T.data());
      ++nb_corners;
    }
  }

  // 3 corners are not enough to get a single pose. The loss function is only deleted with the residuals.
  if (nb_corners < 4ul)
  {
    if (nb_corners == 0ul)
    {
      delete loss_function;
    }
    return false;
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::LinearSolverType::DENSE_QR;
  options.logging_type = ceres::SILENT;

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return summary.IsSolutionUsable();
}

bool
EZCalibrator::checkRegistration(std::vector<Camera>& _v_cameras, const size_t _cam_id, const ViewsMap& _map_views, const size_t _nb_links, const bool _is_matched) const
{
  auto& camera = _v_cameras[_cam_id];
  const std::string name = "cam" + std::to_string(_cam_id);

  std::vector<double> v_all_err;
  std::vector<std::string> v_bad_pairs;

  for (const auto& views : _map_views)
  {
    const CalibFrame* pview = views.second[_cam_id];
    if (pview == nullptr)
    {
      continue;
    }

    // Place the target from the image of cam0 if possible, or from the camera that matches the best
    PairError pair_err;
    std::vector<double> v_pair_err;
    for (size_t i = 0ul; i < _v_cameras.size(); ++i)
    {
      if (i == _cam_id || !_v_cameras[i].m_is_registered || views.second[i] == nullptr)
      {
        continue;
      }

      CalibFrame frame = *pview;
      frame.m_T_world_2_cam = camera.m_T_cam0_2_cam * _v_cameras[i].m_T_cam0_2_cam.inverse() * views.second[i]->m_T_world_2_cam;

      const std::vector<double> v_err = updateViewErrors(camera, m_pcalib_detector->getTargetCoords(), frame);
      if (v_pair_err.empty() || frame.med_err < pair_err.med_err)
      {
        pair_err = {frame.m_img_name, static_cast<int>(i), frame.med_err};
        v_pair_err = v_err;
      }
      if (i == 0ul)
      {
        break;
      }
    }

    if (v_pair_err.empty())
    {
      continue;
    }

    v_all_err.insert(v_all_err.end(), v_pair_err.begin(), v_pair_err.end());
    camera.m_v_pair_errors.push_back(pair_err);
    if (!(pair_err.med_err <= CalibFrame::kMaxMedErr))
    {
      v_bad_pairs.push_back(pair_err.ref_cam == 0 ? pair_err.img_name : pair_err.img_name + " (with cam" + std::to_string(pair_err.ref_cam) + ")");
    }
  }

  const size_t nb_pairs = camera.m_v_pair_errors.size();
  printErrorStats("Image pairs of " + name, v_all_err);

  double sum_sq_err = 0.;
  for (const double err : v_all_err)
  {
    sum_sq_err += err * err;
  }
  std::nth_element(v_all_err.begin(), v_all_err.begin() + v_all_err.size() / 2, v_all_err.end());
  camera.m_pairs_med_err = v_all_err[v_all_err.size() / 2];
  camera.m_pairs_rmse_err = std::sqrt(sum_sq_err / static_cast<double>(v_all_err.size()));

  const bool is_wrong = !(camera.m_pairs_med_err <= CalibFrame::kMaxMedErr);

  if (_nb_links < kMinPairs && !is_wrong)
  {
    camera.addWarning("Only " + std::to_string(_nb_links) + " matching image pair(s) to link " + name
                      + " to cam0: its transformation is likely inaccurate!");
  }

  if (!_is_matched && !is_wrong)
  {
    std::ostringstream warning;
    warning << "The image pairs of " << name << " do not match as well as the views of each camera alone (median error of "
            << camera.m_pairs_med_err << " px): its transformation is likely inaccurate, and it is not optimized together with the other cameras. "
            << "The cameras might not be exactly synchronized";
    if (!m_refine_intrinsics)
    {
      warning << ", or their intrinsics might not be accurate enough (set refine_intrinsics to 1 to refine them)";
    }
    warning << ".";
    camera.addWarning(warning.str());
  }

  const bool is_reliable = _is_matched && !is_wrong && _nb_links >= kMinPairs;
  if (v_bad_pairs.empty())
  {
    return is_reliable;
  }

  std::ostringstream warning;
  if (is_wrong)
  {
    warning << "The transformation from cam0 to " << name << " is most likely wrong (median error of "
            << camera.m_pairs_med_err << " px over its image pairs)!";
  }
  else
  {
    warning << v_bad_pairs.size() << " out of " << nb_pairs << " image pairs of " << name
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
  camera.addWarning(warning.str());
  return is_reliable;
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

  // Optional setting, only used with several cameras
  const cv::FileNode node_refine_intrinsics = fsSettings["refine_intrinsics"];
  m_refine_intrinsics = node_refine_intrinsics.empty() ? true : static_cast<int>(node_refine_intrinsics) != 0;

  // Optional setting
  const cv::FileNode node_max_blur = fsSettings["max_blur"];
  m_max_blur = node_max_blur.empty() ? 0. : node_max_blur.real();
  if (!(m_max_blur >= 0.))
  {
    throw std::runtime_error("max_blur must be positive, or 0 to use all the images, but is: " + std::to_string(m_max_blur));
  }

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
