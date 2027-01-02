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

// Minimum number of image pairs to trust the transformation between two cameras
constexpr size_t kMinPairs = 3ul;

// Maximum error (median, in pixels) of the image pairs for the first joint optimization of the cameras
constexpr double kMaxIniPairErr = 10.;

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

// Covariance of some parameters of a problem, for a corner noise of 1 px. All the other parameters must be poses
// of the target, each residual depending on one of them at most.
//
// This gives the same result as ceres::Covariance, which wrongly detects rank deficient problems when there are
// hundreds of views, because of the different scales of the parameters.
class ParamsCovariance
{
public:
  // Returns false if some parameters are not constrained
  bool
  compute(ceres::Problem& _problem, const std::vector<const double*>& _v_params)
  {
    // The requested parameters come first, followed by the poses
    std::vector<double*> v_all_blocks, v_blocks, v_poses;
    _problem.GetParameterBlocks(&v_all_blocks);
    for (double* pblock : v_all_blocks)
    {
      if (std::find(_v_params.begin(), _v_params.end(), pblock) != _v_params.end())
      {
        v_blocks.push_back(pblock);
      }
      else if (!_problem.IsParameterBlockConstant(pblock))
      {
        v_poses.push_back(pblock);
      }
    }

    int nb_params = 0;
    m_map_offsets.clear();
    for (const double* pblock : v_blocks)
    {
      m_map_offsets[pblock] = nb_params;
      nb_params += getTangentSize(_problem, pblock);
    }

    ceres::Problem::EvaluateOptions options;
    options.parameter_blocks = v_blocks;
    options.parameter_blocks.insert(options.parameter_blocks.end(), v_poses.begin(), v_poses.end());

    ceres::CRSMatrix jac;
    if (!_problem.Evaluate(options, nullptr, nullptr, nullptr, &jac) || jac.num_cols != nb_params + 6 * static_cast<int>(v_poses.size()))
    {
      return false;
    }

    // Normalize the columns, as the parameters have very different scales
    Eigen::VectorXd scales = Eigen::VectorXd::Zero(jac.num_cols);
    for (size_t k = 0ul; k < jac.values.size(); ++k)
    {
      scales[jac.cols[k]] += jac.values[k] * jac.values[k];
    }
    if (!(scales.minCoeff() > 0.))
    {
      return false;
    }
    scales = scales.cwiseSqrt().cwiseInverse();

    // Hessian, whose blocks between two poses are null
    using Matrix6 = Eigen::Matrix<double,6,6>;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(nb_params, nb_params);
    std::vector<Matrix6> v_H_poses(v_poses.size(), Matrix6::Zero());
    std::vector<Eigen::MatrixXd> v_H_cross(v_poses.size(), Eigen::MatrixXd::Zero(nb_params, 6));

    for (int row = 0; row < jac.num_rows; ++row)
    {
      for (int k = jac.rows[row]; k < jac.rows[row+1]; ++k)
      {
        const int col_k = jac.cols[k];
        const double val_k = jac.values[k] * scales[col_k];
        for (int l = jac.rows[row]; l < jac.rows[row+1]; ++l)
        {
          const int col_l = jac.cols[l];
          const double val = val_k * jac.values[l] * scales[col_l];
          if (col_k < nb_params && col_l < nb_params)
          {
            H(col_k, col_l) += val;
          }
          else if (col_l >= nb_params)
          {
            const int pose_id = (col_l - nb_params) / 6;
            if (col_k < nb_params)
            {
              v_H_cross[pose_id](col_k, (col_l - nb_params) % 6) += val;
            }
            else
            {
              v_H_poses[pose_id]((col_k - nb_params) % 6, (col_l - nb_params) % 6) += val;
            }
          }
        }
      }
    }

    // Marginalize the poses
    for (size_t i = 0ul; i < v_poses.size(); ++i)
    {
      const Eigen::LLT<Matrix6> llt(v_H_poses[i]);
      if (llt.info() != Eigen::Success)
      {
        return false;
      }
      H -= v_H_cross[i] * llt.solve(v_H_cross[i].transpose());
    }

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(H);
    if (solver.info() != Eigen::Success || !(solver.eigenvalues().minCoeff() > 1e-12))
    {
      return false;
    }

    const Eigen::VectorXd param_scales = scales.head(nb_params);
    m_cov = param_scales.asDiagonal() * solver.eigenvectors() * solver.eigenvalues().cwiseInverse().asDiagonal()
            * solver.eigenvectors().transpose() * param_scales.asDiagonal();
    return true;
  }

  // Covariance of one of the requested parameters, in its tangent space for a pose
  Eigen::MatrixXd
  getBlock(const double* _pparam, const int _size) const
  {
    const int offset = m_map_offsets.at(_pparam);
    return m_cov.block(offset, offset, _size, _size);
  }

  std::vector<double>
  getBlock(const std::vector<double>& _param, const double _scale) const
  {
    const Eigen::MatrixXd cov = _scale * getBlock(_param.data(), static_cast<int>(_param.size()));
    return std::vector<double>(cov.data(), cov.data() + cov.size());
  }

private:
  static int
  getTangentSize(const ceres::Problem& _problem, const double* _pblock)
  {
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 1
    return _problem.ParameterBlockTangentSize(_pblock);
#else
    return _problem.ParameterBlockLocalSize(_pblock);
#endif
  }

  std::map<const double*, int> m_map_offsets;
  Eigen::MatrixXd m_cov;
};

// Transformation that is the closest to the other ones, robust to the image pairs that do not match.
// The depth of the target is used to compare the translations to the rotations.
Sophus::SE3d
getMedianTransformation(const std::vector<Sophus::SE3d>& _v_T, const double _depth)
{
  // Enough to be robust, and the time is quadratic
  const size_t step = _v_T.size() / 300ul + 1ul;

  Sophus::SE3d best_T = _v_T[0];
  double best_dist = std::numeric_limits<double>::max();
  for (size_t i = 0ul; i < _v_T.size(); i += step)
  {
    std::vector<double> v_dist;
    for (size_t j = 0ul; j < _v_T.size(); j += step)
    {
      const Sophus::SE3d diff = _v_T[i] * _v_T[j].inverse();
      v_dist.push_back(diff.so3().log().norm() + (_v_T[i].translation() - _v_T[j].translation()).norm() / _depth);
    }
    std::nth_element(v_dist.begin(), v_dist.begin() + v_dist.size() / 2, v_dist.end());
    if (v_dist[v_dist.size() / 2] < best_dist)
    {
      best_dist = v_dist[v_dist.size() / 2];
      best_T = _v_T[i];
    }
  }
  return best_T;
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
  const double noise_var = computeNoiseVariance(_v_err, _summary.num_effective_parameters_reduced);

  const std::vector<const double*> v_params = {_focal_param.data(), _pp_param.data(), _dist_param.data()};

  // Ceres assumes residuals with unit variance (i.e. a corner noise of 1 px),
  // so scale the covariance with the noise variance estimated from the residuals
  ParamsCovariance covariance;

  if (!(noise_var > 0.) || !covariance.compute(_problem, v_params))
  {
    std::cout << "\nCovariance Estimation Failed!\n";
    std::cout << "The Jacobian is most likely rank deficient!\n\n";
    return;
  }

  std::cout << "\nEstimated corner noise (std) : " << std::sqrt(noise_var) << " px\n";

  m_pcamera->m_pcalib_params->setFocalStd(covariance.getBlock(_focal_param, noise_var));
  m_pcamera->m_pcalib_params->setPPStd(covariance.getBlock(_pp_param, noise_var));
  m_pcamera->m_pdist_params->setDistParamsStd(covariance.getBlock(_dist_param, noise_var));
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
  std::map<std::string, std::vector<CalibFrame*>> map_views;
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

  const std::vector<size_t> v_nb_links = initRegistration(_v_cameras, map_views);

  if (std::count_if(_v_cameras.begin(), _v_cameras.end(), [](const Camera& _cam) { return _cam.m_is_registered; }) < 2)
  {
    return;
  }

  std::cout << "\n\n=========================================\n";
  std::cout << "     Ceres based Multi-Camera Calibration";
  std::cout << "\n=========================================\n";

  // The initial transformations are only approximate, so only the images that are clearly not synchronized are
  // split at first
  optimizeRig(_v_cameras, map_views, kMaxIniPairErr);
  optimizeRig(_v_cameras, map_views, CalibFrame::kMaxMedErr);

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

    if (i > 0)
    {
      std::cout << "\nCam0 to Cam" << i << " 3x4 transformation:\n";
      std::cout << cam.m_T_cam0_2_cam.matrix3x4() << "\n";
      std::cout << "\n Translation std : " << cam.m_trans_std.transpose();
      std::cout << "\n Rotation std (degrees) : " << cam.m_rot_std_deg.transpose() << "\n\n";

      checkRegistration(_v_cameras, i, map_views, v_nb_links[i]);
    }
  }
}

std::vector<size_t>
EZCalibrator::initRegistration(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views) const
{
  const size_t nb_cams = _v_cameras.size();

  // Transformations from cam i to cam j given by each of their common images
  std::vector<std::vector<std::vector<Sophus::SE3d>>> v_T(nb_cams, std::vector<std::vector<Sophus::SE3d>>(nb_cams));
  std::vector<double> v_depths;
  for (const auto& views : _map_views)
  {
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      for (size_t j = 0ul; j < nb_cams; ++j)
      {
        if (i != j && views.second[i] != nullptr && views.second[j] != nullptr)
        {
          v_T[i][j].push_back(views.second[j]->m_T_world_2_cam * views.second[i]->m_T_world_2_cam.inverse());
          v_depths.push_back((views.second[i]->m_T_world_2_cam * m_pcalib_detector->getTargetCoords()[0]).norm());
        }
      }
    }
  }

  // Number of image pairs of the weakest link between cam0 and each camera
  std::vector<size_t> v_nb_links(nb_cams, 0ul);
  v_nb_links[0] = std::numeric_limits<size_t>::max();

  _v_cameras[0].m_is_registered = true;
  _v_cameras[0].m_T_cam0_2_cam = Sophus::SE3d();

  double depth = 1.;
  if (!v_depths.empty())
  {
    std::nth_element(v_depths.begin(), v_depths.begin() + v_depths.size() / 2, v_depths.end());
    depth = v_depths[v_depths.size() / 2];
  }

  // Link the cameras one by one to the ones that are already registered, starting with the strongest links
  while (true)
  {
    size_t best_i = 0ul, best_j = 0ul, nb_best = 0ul;
    for (size_t i = 0ul; i < nb_cams; ++i)
    {
      for (size_t j = 0ul; j < nb_cams; ++j)
      {
        if (_v_cameras[i].m_is_registered && !_v_cameras[j].m_is_registered && v_T[i][j].size() > nb_best)
        {
          best_i = i;
          best_j = j;
          nb_best = v_T[i][j].size();
        }
      }
    }

    if (nb_best == 0ul)
    {
      break;
    }

    std::cout << "\nMulti-Camera Calib -- cam" << best_j << " linked to cam" << best_i << " by " << nb_best << " image pairs\n";

    _v_cameras[best_j].m_T_cam0_2_cam = getMedianTransformation(v_T[best_i][best_j], depth) * _v_cameras[best_i].m_T_cam0_2_cam;
    _v_cameras[best_j].m_is_registered = true;
    v_nb_links[best_j] = std::min(v_nb_links[best_i], nb_best);
  }

  for (size_t i = 1ul; i < nb_cams; ++i)
  {
    if (_v_cameras[i].m_is_calibrated && !_v_cameras[i].m_is_registered)
    {
      _v_cameras[i].addWarning("No usable image pair between cam" + std::to_string(i) + " and cam0, or a camera linked to it: "
                               "its transformation is not estimated (images taken simultaneously must have the same name)");
    }
  }

  return v_nb_links;
}

void
EZCalibrator::optimizeRig(std::vector<Camera>& _v_cameras, const ViewsMap& _map_views, const double _max_pair_err) const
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
      if (_v_cameras[i].m_is_registered && views.second[i] != nullptr)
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
          if (view.first == ref_view.first
              || computePairError(_v_cameras[view.first], *view.second, pose.m_T_world_2_cam0) <= _max_pair_err)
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
    if (!cam.m_is_registered)
    {
      continue;
    }

    v_focal_param[i] = cam.m_pcalib_params->getFocal();
    v_pp_param[i] = cam.m_pcalib_params->getPrincipalPoint();
    v_dist_param[i] = cam.m_pdist_params->getDistParameters();
    v_opt_Tcic0[i] = cam.m_T_cam0_2_cam;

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
    _v_cameras[0].addWarning("The joint optimization of the cameras failed: the results are likely inaccurate!");
    return;
  }

  // Noise of the corners, without the outliers
  std::vector<double> v_err;
  for (const auto& pose : v_poses)
  {
    for (const auto& view : pose.m_v_views)
    {
      // The focal and the other parameters are updated below
      auto& cam = _v_cameras[view.first];
      cam.m_pcalib_params->resetParameters(v_focal_param[view.first], v_pp_param[view.first]);
      cam.m_pdist_params->resetParameters(v_dist_param[view.first]);
      cam.m_T_cam0_2_cam = v_opt_Tcic0[view.first];

      CalibFrame frame = *view.second;
      frame.m_T_world_2_cam = cam.m_T_cam0_2_cam * pose.m_T_world_2_cam0;
      const std::vector<double> v_view_err = updateViewErrors(cam, v_tgt_coords, frame);
      v_err.insert(v_err.end(), v_view_err.begin(), v_view_err.end());
    }
  }

  // Each view keeps its own pose, so that its errors only depend on the calibration of its camera
  for (const auto& pose : v_poses)
  {
    for (const auto& view : pose.m_v_views)
    {
      refineViewPose(_v_cameras[view.first], *view.second);
    }
  }

  std::vector<const double*> v_params;
  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    if (_v_cameras[i].m_is_registered)
    {
      v_params.insert(v_params.end(), {v_focal_param[i].data(), v_pp_param[i].data(), v_dist_param[i].data()});
      if (i > 0ul && v_is_linked[i])
      {
        v_params.push_back(v_opt_Tcic0[i].data());
      }
    }
  }

  const double noise_var = computeNoiseVariance(v_err, summary.num_effective_parameters_reduced);

  ParamsCovariance covariance;
  if (!(noise_var > 0.) || !covariance.compute(problem, v_params))
  {
    std::cout << "\nCovariance Estimation Failed!\n";
    std::cout << "The Jacobian is most likely rank deficient!\n\n";
    return;
  }

  std::cout << "\nEstimated corner noise (std) : " << std::sqrt(noise_var) << " px\n";

  for (size_t i = 0ul; i < nb_cams; ++i)
  {
    auto& cam = _v_cameras[i];
    if (!cam.m_is_registered)
    {
      continue;
    }

    cam.m_pcalib_params->setFocalStd(covariance.getBlock(v_focal_param[i], noise_var));
    cam.m_pcalib_params->setPPStd(covariance.getBlock(v_pp_param[i], noise_var));
    cam.m_pdist_params->setDistParamsStd(covariance.getBlock(v_dist_param[i], noise_var));

    if (i > 0ul && v_is_linked[i])
    {
      const Eigen::Matrix<double,6,6> cov = noise_var * covariance.getBlock(v_opt_Tcic0[i].data(), 6);

      // The increments are applied on the left (translation first): they also rotate the translation
      Eigen::Matrix<double,3,6> J_trans;
      J_trans << Eigen::Matrix3d::Identity(), -Sophus::SO3d::hat(cam.m_T_cam0_2_cam.translation());

      cam.m_trans_std = (J_trans * cov * J_trans.transpose()).diagonal().cwiseSqrt();
      cam.m_rot_std_deg = cov.bottomRightCorner<3,3>().diagonal().cwiseSqrt() * 180. / M_PI;
    }
  }
}

// Error (median, in pixels) of a view when the target is placed with respect to cam0
double
EZCalibrator::computePairError(const Camera& _camera, const CalibFrame& _view, const Sophus::SE3d& _T_world_2_cam0) const
{
  CalibFrame frame = _view;
  frame.m_T_world_2_cam = _camera.m_T_cam0_2_cam * _T_world_2_cam0;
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

// Update the pose of a view and its errors, with a fixed calibration
void
EZCalibrator::refineViewPose(const Camera& _camera, CalibFrame& _view) const
{
  const std::vector<Eigen::Vector3d>& v_tgt_coords = m_pcalib_detector->getTargetCoords();

  std::vector<double> focal_param = _camera.m_pcalib_params->getFocal();
  std::vector<double> pp_param = _camera.m_pcalib_params->getPrincipalPoint();
  std::vector<double> dist_param = _camera.m_pdist_params->getDistParameters();

  ceres::Problem problem;
  auto *loss_function = new ceres::CauchyLoss(1.0);
  auto *local_param = new AutoDiffLocalLeftSE3();
  problem.AddParameterBlock(_view.m_T_world_2_cam.data(), 7, local_param);

  for (const size_t j : getInlierCorners(_camera, _view))
  {
    problem.AddResidualBlock(
                _camera.m_pdist_params->createCeresCostFunction(_view.m_v_corners_px[j].x, _view.m_v_corners_px[j].y, v_tgt_coords[j]),
                loss_function,
                focal_param.data(),
                pp_param.data(),
                dist_param.data(),
                _view.m_T_world_2_cam.data());
  }
  problem.SetParameterBlockConstant(focal_param.data());
  problem.SetParameterBlockConstant(pp_param.data());
  problem.SetParameterBlockConstant(dist_param.data());

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::LinearSolverType::DENSE_QR;
  options.logging_type = ceres::SILENT;

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  updateViewErrors(_camera, v_tgt_coords, _view);
}

void
EZCalibrator::checkRegistration(std::vector<Camera>& _v_cameras, const size_t _cam_id, const ViewsMap& _map_views, const size_t _nb_links) const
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

    // Place the target from the image of cam0 if possible, or from the one of another camera
    for (size_t i = 0ul; i < _v_cameras.size(); ++i)
    {
      if (i == _cam_id || !_v_cameras[i].m_is_registered || views.second[i] == nullptr)
      {
        continue;
      }

      CalibFrame frame = *pview;
      frame.m_T_world_2_cam = camera.m_T_cam0_2_cam * _v_cameras[i].m_T_cam0_2_cam.inverse() * views.second[i]->m_T_world_2_cam;

      const std::vector<double> v_err = updateViewErrors(camera, m_pcalib_detector->getTargetCoords(), frame);
      v_all_err.insert(v_all_err.end(), v_err.begin(), v_err.end());

      camera.m_v_pair_errors.push_back({frame.m_img_name, static_cast<int>(i), frame.med_err});
      if (!frame.isWellFitted())
      {
        v_bad_pairs.push_back(frame.m_img_name);
      }
      break;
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

  if (_nb_links < kMinPairs)
  {
    camera.addWarning("Only " + std::to_string(_nb_links) + " image pair(s) to link " + name
                      + " to cam0: its transformation is likely inaccurate!");
  }

  if (v_bad_pairs.empty())
  {
    return;
  }

  std::ostringstream warning;
  if (camera.m_pairs_med_err > CalibFrame::kMaxMedErr)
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
