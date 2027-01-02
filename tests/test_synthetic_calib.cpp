// Calibrates cameras from rendered chessboard images and compares the results to the ground truth.

#include "ezcalibrator.hpp"

#include <algorithm>
#include <cstdlib>
#include <experimental/filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <set>
#include <sstream>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

namespace fs = std::experimental::filesystem;

static int nb_failures = 0;

static void
check(const bool _ok, const std::string& _what)
{
  std::cerr << (_ok ? "[ OK ] " : "[FAIL] ") << _what << "\n";
  nb_failures += !_ok;
}

static void
checkNear(const double _val, const double _ref, const double _tol, const std::string& _what)
{
  check(std::abs(_val - _ref) <= _tol, _what + ": " + std::to_string(_val) + " (expected " + std::to_string(_ref) + " +/- " + std::to_string(_tol) + ")");
}

static void
checkThrows(const std::function<void()>& _f, const std::string& _what)
{
  bool thrown = false;
  try
  {
    _f();
  }
  catch (const std::runtime_error&)
  {
    thrown = true;
  }
  check(thrown, _what);
}

// Chessboard seen by the tests: 7 x 12 squares of 5 cm
static const int    kRows = 7, kCols = 12;
static const double kSquare = 0.05;

struct TrueCam
{
  cv::Size            size;
  double              f, cx, cy;
  std::vector<double> dist; // k1, k2, p1, p2 or k1, k2, k3, k4 for the fisheye
  bool                fisheye;
};

// Viewing ray (z = 1) of every subpixel, computed with OpenCV to be independent from EZCalib's models
static std::vector<cv::Point2d>
computeRays(const TrueCam& _cam, const int kSub = 2)
{
  std::vector<cv::Point2d> v_px, v_rays;
  for (int v = 0; v < _cam.size.height * kSub; ++v)
    for (int u = 0; u < _cam.size.width * kSub; ++u)
      v_px.emplace_back((u + 0.5) / kSub - 0.5, (v + 0.5) / kSub - 0.5);

  const cv::Matx33d K(_cam.f, 0., _cam.cx, 0., _cam.f, _cam.cy, 0., 0., 1.);
  if (_cam.fisheye)
    cv::fisheye::undistortPoints(v_px, v_rays, K, _cam.dist);
  else
    cv::undistortPoints(v_px, v_rays, K, _cam.dist, cv::noArray(), cv::noArray(), cv::TermCriteria(cv::TermCriteria::COUNT, 30, 0.));
  return v_rays;
}

// Gray level of the chessboard at the given position (in meters)
static float
chessboardColor(const double _x, const double _y)
{
  const double x = _x / kSquare, y = _y / kSquare;
  if (x > 0. && y > 0. && x < kCols && y < kRows)
    return (static_cast<int>(x) + static_cast<int>(y)) % 2 ? 235.f : 20.f;
  if (x > -1. && y > -1. && x < kCols + 1 && y < kRows + 1)
    return 235.f;
  return 130.f;
}

static cv::Mat
render(const TrueCam& _cam, const std::vector<cv::Point2d>& _v_rays, const Sophus::SE3d& _T_board_2_cam, cv::RNG& _rng,
       const std::function<float(double, double)>& _color = chessboardColor, const int kSub = 2)
{
  const Eigen::Matrix3d R = _T_board_2_cam.rotationMatrix();
  const Eigen::Vector3d t = _T_board_2_cam.translation();

  cv::Mat big(_cam.size * kSub, CV_32F);
  for (int i = 0; i < big.rows * big.cols; ++i)
  {
    const Eigen::Vector3d ray(_v_rays[i].x, _v_rays[i].y, 1.);
    const Eigen::Vector3d pt = R.transpose() * (ray * (R.col(2).dot(t) / R.col(2).dot(ray)) - t);

    big.at<float>(i) = _color(pt[0], pt[1]);
  }

  cv::Mat img, noise(_cam.size, CV_32F);
  cv::resize(big, img, _cam.size, 0., 0., cv::INTER_AREA);
  cv::GaussianBlur(img, img, cv::Size(), 0.7);
  _rng.fill(noise, cv::RNG::NORMAL, 0., 2.);
  img += noise;
  img.convertTo(img, CV_8U);
  return img;
}

static std::vector<Sophus::SE3d>
makePoses(const int _nb, const double _min_z, const double _max_z, const double _spread)
{
  std::mt19937                           gen(1);
  std::uniform_real_distribution<double> uni(-1., 1.);
  std::vector<Sophus::SE3d>              v_poses;
  for (int i = 0; i < _nb; ++i)
  {
    const double       rx = 0.6 * uni(gen), ry = 0.6 * uni(gen), rz = 0.25 * uni(gen);
    const double       z = 0.5 * (_min_z + _max_z) + 0.5 * (_max_z - _min_z) * uni(gen);
    const double       x = _spread * z * uni(gen), y = 0.6 * _spread * z * uni(gen);
    const Sophus::SO3d R = Sophus::SO3d::rotX(rx) * Sophus::SO3d::rotY(ry) * Sophus::SO3d::rotZ(rz);
    v_poses.emplace_back(R, Eigen::Vector3d(x, y, z) - R * Eigen::Vector3d(0.5 * kCols * kSquare, 0.5 * kRows * kSquare, 0.));
  }
  return v_poses;
}

static std::string
imgName(const int _i)
{
  return cv::format("im%03d.png", _i);
}

static void
renderAll(const TrueCam& _cam, const Sophus::SE3d& _T_cam0_2_cam, const std::vector<Sophus::SE3d>& _v_poses, const fs::path& _dir)
{
  fs::create_directories(_dir);
  cv::RNG    rng(7);
  const auto v_rays = computeRays(_cam);
  for (size_t i = 0; i < _v_poses.size(); ++i)
    cv::imwrite((_dir / imgName(i)).string(), render(_cam, v_rays, _T_cam0_2_cam * _v_poses[i], rng));
}

static void
checkCamera(const Camera& _cam, const TrueCam& _ref, const double _tol, const std::string& _name)
{
  const auto& K = *_cam.m_pcalib_params;
  checkNear(K.m_fx, _ref.f, _tol, _name + " focal");
  checkNear(K.m_cx, _ref.cx, 2. * _tol, _name + " cx");
  checkNear(K.m_cy, _ref.cy, 2. * _tol, _name + " cy");

  // The corner noise is well below 0.1 px: the std must reflect it
  check(K.m_fx_std > 0. && K.m_fx_std < 0.5, _name + " focal std: " + std::to_string(K.m_fx_std));

  const auto v_std = _cam.m_pdist_params->getDistParamsStd();
  check(v_std.size() == _ref.dist.size(), _name + " has one std per distortion coef");
  check(*std::min_element(v_std.begin(), v_std.end()) > 0., _name + " distortion std are set");

  // Compare the projections rather than the coefs, which are correlated
  double max_err = 0.;
  for (double x = -0.6; x <= 0.6; x += 0.1)
  {
    std::vector<cv::Point2d> v_ref;
    const cv::Matx33d        K_ref(_ref.f, 0., _ref.cx, 0., _ref.f, _ref.cy, 0., 0., 1.);
    const cv::Vec3d          zero(0., 0., 0.);
    const double             y = 0.5 * x;
    if (_ref.fisheye)
      cv::fisheye::projectPoints(std::vector<cv::Point3d>{{x, y, 1.}}, v_ref, zero, zero, K_ref, _ref.dist);
    else
      cv::projectPoints(std::vector<cv::Point3d>{{x, y, 1.}}, zero, zero, K_ref, _ref.dist, v_ref);
    const Eigen::Vector2d px = K.projCamToImage(_cam.m_pdist_params->distortCamPoint(x, y));
    max_err = std::max(max_err, (px - Eigen::Vector2d(v_ref[0].x, v_ref[0].y)).norm());
  }
  checkNear(max_err, 0., 2. * _tol, _name + " max projection error (px)");
}

static void
testModels()
{
  RadTan4DistParam      radtan(-0.28, 0.07, 0.0005, -0.0003, true);
  const KB4DistParam    kb(-0.02, 0.004, -0.002, 0.0003, true);
  const Eigen::Vector2d pt(0.7, 0.2);
  check((radtan.undistortCamPoint(radtan.distortCamPoint(pt)) - pt).norm() < 1e-9, "radtan4 undistortion inverts the distortion");
  check((kb.undistortCamPoint(kb.distortCamPoint(pt)) - pt).norm() < 1e-9, "kannalabrandt undistortion inverts the distortion");
  check(kb.distortCamPoint(0., 0.).norm() == 0., "kannalabrandt is defined at the image center");
  check(kb.undistortCamPoint(0., 0.).norm() < 1e-12, "kannalabrandt undistortion is defined at the image center");

  // Cost function at the image center: residuals and jacobians must be finite
  std::unique_ptr<ceres::CostFunction> cost(kb.createCeresCostFunction(320., 240., Eigen::Vector3d(0., 0., 1.)));
  const double        f = 300., pp[2] = {320., 240.}, dist[4] = {0., 0., 0., 0.};
  const Sophus::SE3d  T;
  const double*       params[4] = {&f, pp, dist, T.data()};
  double              res[2], jf[2], jpp[4], jd[8], jT[14];
  double*             jacs[4] = {jf, jpp, jd, jT};
  cost->Evaluate(params, res, jacs);
  bool finite = std::isfinite(res[0]) && std::isfinite(res[1]);
  for (const double j : jT)
    finite &= std::isfinite(j);
  check(finite, "kannalabrandt cost function is finite at the image center");

  const IntrinsicsParam small(640., 480., 500., 320., 240.), large(1280., 960., 500., 640., 480.);
  check(!small.isPointInImage(1000.f, 700.f) && large.isPointInImage(1000.f, 700.f), "each camera uses its own image size");
}

static void
testStereo(const fs::path& _dir, const std::string& _config)
{
  const TrueCam      cam0{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const TrueCam      cam1{{1000, 640}, 550., 494., 325., {-0.27, 0.065, -0.0004, 0.0002}, false};
  const Sophus::SE3d T_cam0_2_cam1(Sophus::SO3d::exp(Eigen::Vector3d(-0.017, 0.052, 0.009)), Eigen::Vector3d(-0.12, 0.002, 0.004));

  const auto v_poses = makePoses(20, 0.5, 0.9, 0.25);
  renderAll(cam0, Sophus::SE3d(), v_poses, _dir / "cam0");
  renderAll(cam1, T_cam0_2_cam1, v_poses, _dir / "cam1");

  // A view that is missing in cam1, and a sequence that ends with two images without target
  fs::remove(_dir / "cam1" / imgName(1));
  for (const int i : {90, 91})
    cv::imwrite((_dir / "cam0" / imgName(i)).string(), cv::Mat(cam0.size, CV_8U, cv::Scalar(130)));

  std::vector<Camera> v_cams;
  v_cams.emplace_back((_dir / "cam0").string(), true, "radtan4", 70.);
  v_cams.emplace_back((_dir / "cam1").string(), true, "radtan4", 70.);

  EZCalibrator calibrator(_config);
  for (auto& cam : v_cams)
    calibrator.runCalibration(&cam);
  calibrator.runMultiCameraCalib(v_cams);

  checkCamera(v_cams[0], cam0, 0.6, "cam0");
  checkCamera(v_cams[1], cam1, 0.6, "cam1");

  for (const auto& cam : v_cams)
  {
    std::set<std::string> names;
    for (const auto& frame : cam.m_v_calib_frames)
      names.insert(frame.m_img_name);
    check(names.size() == cam.m_v_calib_frames.size() && names.size() >= 15ul, "every view is used once (" + std::to_string(names.size()) + " views)");
  }

  const Sophus::SE3d err = v_cams[1].m_T_cam0_2_cam * T_cam0_2_cam1.inverse();
  checkNear(err.translation().norm() * 1000., 0., 1., "stereo translation error (mm)");
  checkNear(err.so3().log().norm() * 180. / M_PI, 0., 0.1, "stereo rotation error (deg)");

  // With several cameras, no image is skipped
  Camera all_images_cam((_dir / "cam0").string(), true, "radtan4", 70.);
  for (const int i : {0, 1, 3, 4, 5, 6, 7})
    cv::imwrite((_dir / "cam0" / imgName(i)).string(), cv::Mat(cam0.size, CV_8U, cv::Scalar(130)));
  const auto nb_views = v_cams[0].m_v_calib_frames.size();
  calibrator.runCalibration(&all_images_cam, false);
  const auto& v_frames = all_images_cam.m_v_calib_frames;
  check(v_frames.size() == nb_views - 7 && v_frames[0].m_img_name == imgName(2) && v_frames[1].m_img_name == imgName(8),
        "the images that follow the ones without target are used");
}

static void
testFisheye(const fs::path& _dir, const std::string& _config)
{
  const TrueCam cam{{800, 800}, 270., 404., 395., {-0.02, 0.004, -0.002, 0.0003}, true};
  renderAll(cam, Sophus::SE3d(), makePoses(20, 0.25, 0.45, 0.5), _dir / "fisheye");

  Camera       ezcam((_dir / "fisheye").string(), true, "kannalabrandt", 110.);
  EZCalibrator calibrator(_config);
  calibrator.runCalibration(&ezcam);
  checkCamera(ezcam, cam, 0.5, "fisheye");
}

// Corners of the views projected with OpenCV, with a noise of 0.05 px
static std::vector<std::vector<cv::Point2f>>
makeCorners(const TrueCam& _cam, const std::vector<Sophus::SE3d>& _v_poses)
{
  std::mt19937                     gen(3);
  std::normal_distribution<double> noise(0., 0.05);

  const cv::Matx33d                     K(_cam.f, 0., _cam.cx, 0., _cam.f, _cam.cy, 0., 0., 1.);
  const cv::Vec3d                       zero(0., 0., 0.);
  std::vector<std::vector<cv::Point2f>> v_corners;
  for (const auto& T : _v_poses)
  {
    std::vector<cv::Point3d> v_pts;
    std::vector<cv::Point2d> v_px;
    for (int r = 1; r < kRows; ++r)
      for (int c = 1; c < kCols; ++c)
      {
        const Eigen::Vector3d pt = T * Eigen::Vector3d(c * kSquare, r * kSquare, 0.);
        v_pts.emplace_back(pt[0], pt[1], pt[2]);
      }
    if (_cam.fisheye)
      cv::fisheye::projectPoints(v_pts, v_px, zero, zero, K, _cam.dist);
    else
      cv::projectPoints(v_pts, zero, zero, K, _cam.dist, v_px);

    v_corners.emplace_back();
    for (const auto& px : v_px)
      v_corners.back().emplace_back(px.x + noise(gen), px.y + noise(gen));
  }
  return v_corners;
}

static Camera
makeCamera(const fs::path& _dir, const TrueCam& _ref, EZCalibrator& _calibrator, const std::vector<std::vector<cv::Point2f>>& _v_corners,
           const double _prior_fov = 70.)
{
  Camera cam(_dir.string(), true, _ref.fisheye ? "kannalabrandt" : "radtan4", _prior_fov);
  cam.setupInitialCalibration(_ref.size);
  for (size_t i = 0; i < _v_corners.size(); ++i)
    check(_calibrator.addView(cam, _v_corners[i], imgName(i)), "initial pose found for " + imgName(i));
  return cam;
}

// Calibrate the camera and check the content of the log
static void
calibrateAndCheckLog(EZCalibrator& _calibrator, Camera& _cam, const std::vector<std::string>& _v_expected_logs, const std::string& _name)
{
  std::ostringstream log;
  std::streambuf*    p_cout_buf = std::cout.rdbuf(log.rdbuf());
  try
  {
    _calibrator.calibrateViews(&_cam);
  }
  catch (...)
  {
    std::cout.rdbuf(p_cout_buf);
    throw;
  }
  std::cout.rdbuf(p_cout_buf);
  std::cout << log.str();
  for (const auto& expected_log : _v_expected_logs)
    check(log.str().find(expected_log) != std::string::npos, _name + ": log contains \"" + expected_log + "\"");
}

// Three cameras: checks their errors and the warnings when something is wrong
static void
testMultiCamera(const fs::path& _dir, const std::string& _config)
{
  const TrueCam cam0{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const TrueCam cam1{{1000, 640}, 550., 494., 325., {-0.27, 0.065, -0.0004, 0.0002}, false};

  const std::vector<TrueCam>      v_refs = {cam0, cam1, cam0};
  const std::vector<Sophus::SE3d> v_T_cam0_2_cam
      = {Sophus::SE3d(),
         Sophus::SE3d(Sophus::SO3d::exp(Eigen::Vector3d(-0.017, 0.052, 0.009)), Eigen::Vector3d(-0.12, 0.002, 0.004)),
         // Upside down
         Sophus::SE3d(Sophus::SO3d::rotZ(M_PI) * Sophus::SO3d::exp(Eigen::Vector3d(0.01, -0.06, 0.02)), Eigen::Vector3d(-0.1, 0.01, 0.))};

  EZCalibrator        calibrator(_config);
  const auto          v_poses = makePoses(15, 0.5, 0.9, 0.2);
  std::vector<Camera> v_cams;
  for (size_t i = 0; i < v_refs.size(); ++i)
  {
    std::vector<Sophus::SE3d> v_cam_poses;
    for (const auto& T : v_poses)
      v_cam_poses.push_back(v_T_cam0_2_cam[i] * T);
    v_cams.push_back(makeCamera(_dir, v_refs[i], calibrator, makeCorners(v_refs[i], v_cam_poses)));
    calibrator.calibrateViews(&v_cams.back());
  }

  const auto run = [&] {
    for (auto& cam : v_cams)
      cam.m_v_warnings.clear();
    calibrator.runMultiCameraCalib(v_cams);
  };
  const auto check_good = [&](const size_t _i, const std::string& _name) {
    const Camera&      cam = v_cams[_i];
    const Sophus::SE3d err = cam.m_T_cam0_2_cam * v_T_cam0_2_cam[_i].inverse();
    const std::string  name = _name + ": cam" + std::to_string(_i);
    check(cam.m_is_registered && cam.m_v_warnings.empty(), name + " is registered without warning");
    checkNear(err.translation().norm() * 1000., 0., 1., name + " translation error (mm)");
    checkNear(err.so3().log().norm() * 180. / M_PI, 0., 0.1, name + " rotation error (deg)");

    // The errors must be consistent with the uncertainties
    const Eigen::Vector3d trans_err = cam.m_T_cam0_2_cam.translation() - v_T_cam0_2_cam[_i].translation();
    const Eigen::Vector3d rot_err   = err.so3().log() * 180. / M_PI;
    check(cam.m_trans_std.minCoeff() > 0. && cam.m_trans_std.maxCoeff() < 1e-3 && trans_err.cwiseQuotient(cam.m_trans_std).cwiseAbs().maxCoeff() < 4.,
          name + " translation error / std: " + std::to_string(trans_err.cwiseQuotient(cam.m_trans_std).cwiseAbs().maxCoeff()));
    check(cam.m_rot_std_deg.minCoeff() > 0. && cam.m_rot_std_deg.maxCoeff() < 0.1 && rot_err.cwiseQuotient(cam.m_rot_std_deg).cwiseAbs().maxCoeff() < 4.,
          name + " rotation error / std: " + std::to_string(rot_err.cwiseQuotient(cam.m_rot_std_deg).cwiseAbs().maxCoeff()));
    check(cam.m_v_pair_errors.size() == 15 && cam.m_pairs_med_err > 0. && cam.m_pairs_med_err < 0.15 && cam.m_pairs_rmse_err < 0.2,
          name + " median error of the pairs (px): " + std::to_string(cam.m_pairs_med_err));
  };
  const auto check_warning = [&](const size_t _i, const std::string& _text, const std::string& _name) {
    const auto& v_warnings = v_cams[_i].m_v_warnings;
    check(v_warnings.size() == 1 && v_warnings[0].find(_text) != std::string::npos,
          _name + ": cam" + std::to_string(_i) + " has the warning \"" + _text + "\"");
  };
  const auto rename = [&](const std::function<std::string(int)>& _name) {
    for (size_t i = 0; i < v_poses.size(); ++i)
      v_cams[2].m_v_calib_frames[i].m_img_name = _name(static_cast<int>(i));
  };

  run();
  check_good(1, "3 cameras");
  check_good(2, "3 cameras");

  rename([](const int _i) { return imgName(_i + 1); });
  run();
  check_good(1, "images not synchronized");
  check_warning(2, "is most likely wrong", "images not synchronized");
  check(!v_cams[2].hasTransformationStd(), "images not synchronized: no uncertainty is given");

  rename([](const int _i) { return imgName(_i == 4 ? 5 : _i == 5 ? 4 : _i); });
  run();
  check_good(1, "two images swapped");
  check_warning(2, "2 out of 15 image pairs of cam2 do not match the other ones: im004.png im005.png.", "two images swapped");

  rename([](const int _i) { return _i == 7 ? imgName(_i) : "other_" + imgName(_i); });
  run();
  check_good(1, "single pair");
  check_warning(2, "Only 1 matching image pair(s)", "single pair");

  check(!v_cams[2].hasTransformationStd(), "single pair: no uncertainty is given");

  rename([](const int _i) { return "other_" + imgName(_i); });
  run();
  check_good(1, "no common image");
  check(!v_cams[2].m_is_registered, "no common image: cam2 is not registered");
  check_warning(2, "No usable image pair", "no common image");

  // cam2 never sees the target at the same time as cam0, but it does with cam1
  rename(imgName);
  for (int i = 0; i < 15; ++i)
  {
    if (i >= 8)
      v_cams[0].m_v_calib_frames[i].m_img_name += "_other";
    else
      v_cams[2].m_v_calib_frames[i].m_img_name += "_other";
  }
  run();
  const Sophus::SE3d chain_err = v_cams[2].m_T_cam0_2_cam * v_T_cam0_2_cam[2].inverse();
  check(v_cams[2].m_is_registered && v_cams[2].m_v_warnings.empty(), "no common image with cam0: cam2 is registered through cam1");
  checkNear(chain_err.translation().norm() * 1000., 0., 1.5, "no common image with cam0: cam2 translation error (mm)");
  checkNear(chain_err.so3().log().norm() * 180. / M_PI, 0., 0.15, "no common image with cam0: cam2 rotation error (deg)");
  check(v_cams[2].m_v_pair_errors.size() == 7 && v_cams[2].m_v_pair_errors[0].ref_cam == 1 && v_cams[2].m_pairs_med_err < 0.15,
        "no common image with cam0: the image pairs of cam2 are with cam1");
  for (int i = 0; i < 15; ++i)
    for (const int cam : {0, 2})
      v_cams[cam].m_v_calib_frames[i].m_img_name = imgName(i);

  v_cams[1].m_is_calibrated = false;
  run();
  check(!v_cams[1].m_is_registered, "cam1 not calibrated: it is not registered");
  check_good(2, "cam1 not calibrated");

  v_cams[0].m_is_calibrated = false;
  run();
  check(!v_cams[1].m_is_registered && !v_cams[2].m_is_registered, "cam0 not calibrated: no camera is registered");
  check_warning(0, "cam0 is not calibrated", "cam0 not calibrated");

  check(!ChessboardCalibDetector(7, 12, 0.05, false).isSymmetric() && ChessboardCalibDetector(7, 11, 0.05, false).isSymmetric(),
        "the chessboards that look the same upside down are detected");
}

// Cameras that do not match, which must not degrade the other ones nor their own calibration
static void
testUnsynchronizedCameras(const fs::path& _dir, const std::string& _config)
{
  const TrueCam cam0{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const TrueCam cam1{{1000, 640}, 550., 494., 325., {-0.27, 0.065, -0.0004, 0.0002}, false};

  const Sophus::SE3d T_cam0_2_cam1(Sophus::SO3d::exp(Eigen::Vector3d(-0.017, 0.052, 0.009)), Eigen::Vector3d(-0.12, 0.002, 0.004));
  const Sophus::SE3d T_cam0_2_cam2(Sophus::SO3d::exp(Eigen::Vector3d(0.02, 0.1, -0.01)), Eigen::Vector3d(-0.24, 0., 0.01));

  EZCalibrator calibrator(_config);

  const auto make_cam = [&](const TrueCam& _ref, const Sophus::SE3d& _T, std::vector<Sophus::SE3d> _v_poses) {
    for (auto& T : _v_poses)
      T = _T * T;
    Camera cam = makeCamera(_dir, _ref, calibrator, makeCorners(_ref, _v_poses));
    calibrator.calibrateViews(&cam);
    return cam;
  };
  const auto trans_err = [](const Camera& _cam, const Sophus::SE3d& _T) { return (_cam.m_T_cam0_2_cam * _T.inverse()).translation().norm() * 1000.; };

  // The target moves between the images of the two cameras
  const auto v_poses = makePoses(15, 0.5, 0.9, 0.2);
  for (const double motion : {0.001, 0.003, 0.01})
  {
    const std::string name = "target moved by " + std::to_string(static_cast<int>(1000. * motion)) + " mm";

    std::mt19937                     gen(5);
    std::normal_distribution<double> normal(0., 1.);
    auto                             v_moved_poses = v_poses;
    for (auto& T : v_moved_poses)
      T.translation() += motion * Eigen::Vector3d(normal(gen), normal(gen), normal(gen)).normalized();

    std::vector<Camera> v_cams;
    v_cams.push_back(make_cam(cam0, Sophus::SE3d(), v_poses));
    v_cams.push_back(make_cam(cam1, T_cam0_2_cam1, v_moved_poses));
    const double f0 = v_cams[0].m_pcalib_params->m_fx, f1 = v_cams[1].m_pcalib_params->m_fx;
    const auto   v_dist_std = v_cams[1].m_pdist_params->getDistParamsStd();

    calibrator.runMultiCameraCalib(v_cams);
    check(v_cams[1].m_is_registered && !v_cams[1].m_v_warnings.empty() && !v_cams[1].hasTransformationStd(), name + ": there is a warning and no uncertainty");
    check(v_cams[0].m_pcalib_params->m_fx == f0 && v_cams[1].m_pcalib_params->m_fx == f1, name + ": the intrinsics are unchanged");
    double max_diff = 0.;
    for (size_t i = 0; i < v_dist_std.size(); ++i)
      max_diff = std::max(max_diff, std::abs(v_cams[1].m_pdist_params->getDistParamsStd()[i] / v_dist_std[i] - 1.));
    check(max_diff < 1e-9, name + ": the distortion std are unchanged");
    checkNear(trans_err(v_cams[1], T_cam0_2_cam1), 0., 3000. * motion, name + ": translation error (mm)");
  }

  // Fixed intrinsics: only the transformation is optimized, and the cameras that do not match are still detected
  {
    const std::string fixed_config = (_dir / "fixed_intrinsics.yaml").string();
    fs::copy_file(_config, fixed_config, fs::copy_options::overwrite_existing);
    std::ofstream(fixed_config, std::ios::app) << "refine_intrinsics: 0\n";
    EZCalibrator fixed_calibrator(fixed_config);

    std::vector<Camera> v_cams;
    v_cams.push_back(make_cam(cam0, Sophus::SE3d(), v_poses));
    v_cams.push_back(make_cam(cam1, T_cam0_2_cam1, v_poses));
    const auto get_params = [&] {
      std::vector<double> v_params;
      for (const auto& cam : v_cams)
        for (const auto& v : {cam.m_pcalib_params->getParameters(), cam.m_pcalib_params->getParametersStd(), cam.m_pdist_params->getDistParameters(),
                              cam.m_pdist_params->getDistParamsStd()})
          v_params.insert(v_params.end(), v.begin(), v.end());
      return v_params;
    };
    const auto v_ini_params = get_params();
    fixed_calibrator.runMultiCameraCalib(v_cams);
    check(get_params() == v_ini_params, "fixed intrinsics: the intrinsics, the distortion and their std are unchanged");
    checkNear(trans_err(v_cams[1], T_cam0_2_cam1), 0., 1., "fixed intrinsics: translation error (mm)");
    check(v_cams[1].m_v_warnings.empty() && !v_cams[1].hasTransformationStd(), "fixed intrinsics: no warning and no uncertainty");

    calibrator.runMultiCameraCalib(v_cams);
    check(get_params() != v_ini_params && v_cams[1].hasTransformationStd(), "refined intrinsics by default");

    for (auto& frame : v_cams[1].m_v_calib_frames)
      frame.m_img_name = imgName(std::stoi(frame.m_img_name.substr(2, 3)) + 1);
    fixed_calibrator.runMultiCameraCalib(v_cams);
    check(!v_cams[1].m_v_warnings.empty(), "fixed intrinsics: warning if the images are not synchronized");
  }

  // cam1 is not synchronized, but has more image pairs with cam2 than cam0
  {
    auto v_other_poses = v_poses;
    std::rotate(v_other_poses.begin(), v_other_poses.begin() + 1, v_other_poses.end());

    std::vector<Camera> v_cams;
    v_cams.push_back(make_cam(cam0, Sophus::SE3d(), std::vector<Sophus::SE3d>(v_poses.begin(), v_poses.begin() + 12)));
    v_cams.push_back(make_cam(cam1, T_cam0_2_cam1, v_other_poses));
    v_cams.push_back(make_cam(cam0, T_cam0_2_cam2, v_poses));
    calibrator.runMultiCameraCalib(v_cams);
    checkNear(trans_err(v_cams[2], T_cam0_2_cam2), 0., 1., "bad cam1: cam2 translation error (mm)");
    check(v_cams[2].hasTransformationStd(), "bad cam1: cam2 has an uncertainty");
    check(!v_cams[1].m_v_warnings.empty() && v_cams[1].m_v_warnings[0].find("most likely wrong") != std::string::npos && !v_cams[1].hasTransformationStd(),
          "bad cam1: it has a warning and no uncertainty");
  }

  // The few views of cam1 almost face it, so its calibration alone is not accurate. The cameras are synchronized: the
  // joint optimization must fix it.
  for (const int seed : {1, 4})
  {
    std::mt19937                     gen(seed);
    std::normal_distribution<double> normal(0., 1.);
    auto                             v_frontal_poses = makePoses(15, 0.5, 0.9, 0.2);
    for (int i = 0; i < 5; ++i)
    {
      const auto R = Sophus::SO3d::exp(Eigen::Vector3d(0.04 * normal(gen), 0.04 * normal(gen), 0.1 * normal(gen)));
      const Eigen::Vector3d t(0.05 * normal(gen), 0.03 * normal(gen), 0.7 + 0.1 * normal(gen));
      v_frontal_poses[i] = Sophus::SE3d(R, t - R * Eigen::Vector3d(0.5 * kCols * kSquare, 0.5 * kRows * kSquare, 0.));
    }

    std::vector<Camera> v_cams;
    v_cams.push_back(make_cam(cam0, Sophus::SE3d(), v_frontal_poses));
    v_cams.push_back(make_cam(cam1, T_cam0_2_cam1, std::vector<Sophus::SE3d>(v_frontal_poses.begin(), v_frontal_poses.begin() + 5)));
    const double ini_err = std::abs(v_cams[1].m_pcalib_params->m_fx - cam1.f);
    calibrator.runMultiCameraCalib(v_cams);
    const std::string name = "frontal views " + std::to_string(seed);
    checkNear(v_cams[1].m_pcalib_params->m_fx, cam1.f, 2., name + ": focal, off by " + std::to_string(ini_err) + " px with cam1 alone");
    checkNear(trans_err(v_cams[1], T_cam0_2_cam1), 0., 2., name + ": translation error (mm)");
    check(v_cams[1].m_v_warnings.empty() && v_cams[1].hasTransformationStd(), name + ": no warning");
  }
}

// Each outlier is {view, corner}
static void
testOutliers(const fs::path& _dir, const std::string& _config, const std::vector<std::pair<int, int>>& _v_outliers, const std::string& _name)
{
  const TrueCam ref{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  EZCalibrator  calibrator(_config);

  auto   v_corners = makeCorners(ref, makePoses(15, 0.5, 0.9, 0.25));
  Camera clean_cam = makeCamera(_dir, ref, calibrator, v_corners);
  calibrator.calibrateViews(&clean_cam);

  std::vector<int> v_nb_outliers(v_corners.size(), 0);
  for (const auto& outlier : _v_outliers)
  {
    v_corners[outlier.first][outlier.second] += cv::Point2f(24.f, -18.f);
    ++v_nb_outliers[outlier.first];
  }
  Camera cam = makeCamera(_dir, ref, calibrator, v_corners);
  const size_t nb_corners = v_corners.size() * v_corners[0].size();
  calibrateAndCheckLog(calibrator, cam,
                       {"Final Obs used: " + std::to_string(nb_corners - _v_outliers.size()) + " out of " + std::to_string(nb_corners) + " corners, 15 out of 15 views"},
                       _name);

  for (size_t i = 0; i < v_corners.size(); ++i)
  {
    const auto& frame = cam.m_v_calib_frames[i];
    check(frame.isWellFitted(), _name + ": " + frame.m_img_name + " is kept (median " + std::to_string(frame.med_err) + " px)");
    check(frame.nb_outliers == v_nb_outliers[i], _name + ": " + frame.m_img_name + " has " + std::to_string(frame.nb_outliers) + " outlier(s)");
    if (v_nb_outliers[i] > 0)
      check(frame.rmse_err > 1., _name + ": " + frame.m_img_name + " would be rejected from its RMSE (" + std::to_string(frame.rmse_err) + " px)");
  }

  checkCamera(cam, ref, 0.4, _name);

  const auto &K = *cam.m_pcalib_params, &K_clean = *clean_cam.m_pcalib_params;
  checkNear(K.m_fx, K_clean.m_fx, 0.1, _name + ": focal close to the one without outlier");
  checkNear(K.m_fx_std / K_clean.m_fx_std, 1., 0.1, _name + ": focal std ratio with / without outlier");
}

// Angle (in degrees) between the initial orientation of the target and the one fitted with the true calibration
static double
initialPoseError(const CalibFrame& _frame, const TrueCam& _ref)
{
  std::vector<cv::Point3d> v_pts;
  std::vector<cv::Point2d> v_px;
  for (int r = 1; r < kRows; ++r)
    for (int c = 1; c < kCols; ++c)
      v_pts.emplace_back(c * kSquare, r * kSquare, 0.);
  for (const auto& px : _frame.m_v_corners_px)
    v_px.emplace_back(px.x, px.y);

  const cv::Matx33d K(_ref.f, 0., _ref.cx, 0., _ref.f, _ref.cy, 0., 0., 1.);
  cv::Vec3d         rvec, tvec;
  cv::solvePnP(v_pts, v_px, K, _ref.dist, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
  const Sophus::SO3d R = Sophus::SO3d::exp(Eigen::Vector3d(rvec[0], rvec[1], rvec[2]));
  return (_frame.m_T_world_2_cam.so3() * R.inverse()).log().norm() * 180. / M_PI;
}

static void
testPoseRecovery(const fs::path& _dir, const std::string& _config)
{
  const TrueCam ref{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  EZCalibrator  calibrator(_config);

  Camera cam = makeCamera(_dir, ref, calibrator, makeCorners(ref, makePoses(15, 0.5, 0.9, 0.25)));

  for (const auto& frame : cam.m_v_calib_frames)
  {
    // The initial poses use an approximate camera model, so they are only expected to be roughly right
    const double err = initialPoseError(frame, ref);
    check(err < 15., "pose recovery: initial pose of " + frame.m_img_name + " is off by " + std::to_string(err) + " deg");
  }

  // A pose that is much too far: the optimization can not converge from it, it has to be recomputed
  cam.m_v_calib_frames[4].m_T_world_2_cam.translation().z() += 20.;

  // Corners that do not match the target
  auto& v_px = cam.m_v_calib_frames[9].m_v_corners_px;
  std::shuffle(v_px.begin(), v_px.end(), std::mt19937(5));

  calibrateAndCheckLog(calibrator, cam, {"Pose recomputed for view: im004.png", "Final Obs used: 924 out of 990 corners, 14 out of 15 views"}, "pose recovery");

  for (const auto& frame : cam.m_v_calib_frames)
  {
    if (frame.m_img_name == imgName(9))
      check(!frame.isWellFitted(), "view with wrong corners is rejected");
    else
      check(frame.rmse_err < 0.2, "pose recovery: " + frame.m_img_name + " is well fitted (RMSE " + std::to_string(frame.rmse_err) + " px)");
  }
  checkCamera(cam, ref, 0.4, "pose recovery");
}

// The initial focal is estimated from the views: prior_fov can be very wrong, and no view must be lost with a fisheye
static void
testWrongPriorFov(const fs::path& _dir, const std::string& _config)
{
  const TrueCam radtan{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const TrueCam fisheye{{800, 800}, 270., 404., 395., {-0.02, 0.004, -0.002, 0.0003}, true};

  for (const auto& ref : {radtan, fisheye})
  {
    const auto   v_corners = makeCorners(ref, ref.fisheye ? makePoses(15, 0.25, 0.45, 0.5) : makePoses(15, 0.5, 0.9, 0.25));
    EZCalibrator calibrator(_config);

    for (const double prior_fov : {40., 110., 150.})
    {
      const std::string name = std::string(ref.fisheye ? "fisheye" : "radtan4") + " with prior_fov " + std::to_string(static_cast<int>(prior_fov));

      Camera cam = makeCamera(_dir, ref, calibrator, v_corners, prior_fov);
      calibrateAndCheckLog(calibrator, cam, {"estimated from 15 out of 15 views", "15 out of 15 views\n"}, name);
      checkCamera(cam, ref, 0.4, name);
    }
  }
}

// AprilGrid seen by the tests: 4 x 5 tags of 6 cm
static const int    kTagRows = 4, kTagCols = 5;
static const double kTagSize = 0.06, kTagSpace = 0.25, kTagGap = kTagSize * kTagSpace;

// The origin is the bottom-left corner of tag 0 and y goes down, as in the target coordinates of EZCalib
static float
aprilgridColor(const double _x, const double _y)
{
  const double pitch = kTagSize + kTagGap;
  const double x = _x + kTagGap, y = kTagGap - _y; // from the bottom-left corner of the grid, y goes up
  const double width = kTagCols * pitch + kTagGap, height = kTagRows * pitch + kTagGap;
  if (x < 0. || y < 0. || x >= width || y >= height)
    return x > -kTagSize && y > -kTagSize && x < width + kTagSize && y < height + kTagSize ? 235.f : 130.f;

  const int    c = static_cast<int>(x / pitch), r = static_cast<int>(y / pitch);
  const double u = x - c * pitch - kTagGap, v = y - r * pitch - kTagGap;
  if (u < 0. && v < 0.)
    return 20.f; // black squares between the tags
  if (u < 0. || v < 0.)
    return 235.f;

  const int bit_x = static_cast<int>(u / kTagSize * 10.) - 2, bit_y = 7 - static_cast<int>(v / kTagSize * 10.);
  if (bit_x < 0 || bit_x > 5 || bit_y < 0 || bit_y > 5)
    return 20.f;
  const unsigned long long code = AprilTags::tagCodes36h11.codes[r * kTagCols + c];
  return (code >> (35 - 6 * bit_y - bit_x)) & 1ull ? 235.f : 20.f;
}

// Small tags: the fixed refinement window includes other details of the grid, the adaptive one must not
static void
testSmallTags(const fs::path& _dir)
{
  const TrueCam     ref{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const cv::Matx33d K(ref.f, 0., ref.cx, 0., ref.f, ref.cy, 0., 0., 1.);
  const cv::Vec3d   zero(0., 0., 0.);

  // Same poses as the chessboard, which has a similar size, but further
  const Sophus::SE3d board_offset(Sophus::SO3d(), Eigen::Vector3d(0.12, 0.28, 0.));
  const auto         v_poses = makePoses(8, 1.0, 1.3, 0.3);

  fs::create_directories(_dir / "aprilgrid");
  cv::RNG    rng(7);
  const auto v_rays = computeRays(ref, 3);
  for (size_t i = 0; i < v_poses.size(); ++i)
    cv::imwrite((_dir / "aprilgrid" / imgName(i)).string(), render(ref, v_rays, v_poses[i] * board_offset, rng, aprilgridColor, 3));

  for (const std::string option : {"", "adaptive_subpix_window: 0\n", "adaptive_subpix_window: 1\n"})
  {
    const std::string config = (_dir / "aprilgrid.yaml").string();
    std::ofstream(config) << "%YAML 1.0\n---\ntarget_type: \"aprilgrid\"\ntarget_nb_rows: " << kTagRows << "\ntarget_nb_cols: " << kTagCols
                          << "\ntag_size: " << kTagSize << "\ntag_space: " << kTagSpace << "\ndebug: 0\n" << option;

    EZCalibrator calibrator(config);
    Camera       cam((_dir / "aprilgrid").string(), true, "radtan4", 80.);
    calibrator.runCalibration(&cam);

    // Compare the detected corners to their true position
    int nb_corners = 0, nb_bad_corners = 0;
    for (const auto& frame : cam.m_v_calib_frames)
    {
      const Sophus::SE3d       T = v_poses[std::stoi(frame.m_img_name.substr(2, 3))] * board_offset;
      std::vector<cv::Point3d> v_pts;
      std::vector<cv::Point2d> v_px;
      for (int r = 0; r < kTagRows; ++r)
        for (int c = 0; c < kTagCols; ++c)
          for (const auto& corner : {cv::Point2d(0., 0.), cv::Point2d(1., 0.), cv::Point2d(1., -1.), cv::Point2d(0., -1.)})
          {
            const double          pitch = kTagSize + kTagGap;
            const Eigen::Vector3d pt = T * Eigen::Vector3d(c * pitch + corner.x * kTagSize, -r * pitch + corner.y * kTagSize, 0.);
            v_pts.emplace_back(pt[0], pt[1], pt[2]);
          }
      cv::projectPoints(v_pts, zero, zero, K, ref.dist, v_px);
      for (size_t i = 0; i < v_px.size(); ++i)
      {
        const cv::Point2f& px = frame.m_v_corners_px[i];
        if (px.x < 0.f)
          continue; // tag not detected
        ++nb_corners;
        nb_bad_corners += cv::norm(cv::Point2d(px.x, px.y) - v_px[i]) > 0.5;
      }
    }

    const double      bad_ratio = nb_corners > 0 ? static_cast<double>(nb_bad_corners) / nb_corners : 1.;
    const bool        adaptive = option.find(": 0") == std::string::npos;
    const std::string name = std::string("small tags, ") + (option.empty() ? "default" : adaptive ? "adaptive" : "fixed") + " window: ";
    check(nb_corners > 400, name + std::to_string(nb_corners) + " corners detected");
    check(adaptive ? bad_ratio < 0.02 : bad_ratio > 0.2, name + std::to_string(100. * bad_ratio) + "% of the corners are off by more than 0.5 px");
  }

  const std::string config = (_dir / "aprilgrid.yaml").string();
  std::ofstream(config, std::ios::app) << "subpix_window_ratio: 0.\n";
  checkThrows([&] { EZCalibrator calibrator(config); }, "subpix_window_ratio rejected: 0");
}

// Image taken while the target moves, by _length px on average
static cv::Mat
renderMotion(const TrueCam& _cam, const std::vector<cv::Point2d>& _v_rays, const Sophus::SE3d& _T, const Eigen::Vector3d& _center, const double _length,
             std::mt19937& _gen, cv::RNG& _rng, const std::function<float(double, double)>& _color)
{
  std::normal_distribution<double> normal(0., 1.);
  Eigen::Matrix<double, 6, 1>      motion;
  for (int i = 0; i < 6; ++i)
    motion[i] = (i < 3 ? 0.1 : 0.25) * normal(_gen);

  // Around the center of the target
  const Sophus::SE3d T_center(Sophus::SO3d(), _T * _center);
  const auto         move = [&](const double _time) { return T_center * Sophus::SE3d::exp(_time * motion) * T_center.inverse() * _T; };

  const auto project = [&](const double _time) {
    std::vector<cv::Point3d> v_pts;
    std::vector<cv::Point2d> v_px;
    for (const double x : {0., 1., 2.})
      for (const double y : {0., 1., 2.})
      {
        const Eigen::Vector3d pt = move(_time) * Eigen::Vector3d(x * _center[0], y * _center[1], 0.);
        v_pts.emplace_back(pt[0], pt[1], pt[2]);
      }
    const cv::Vec3d zero(0., 0., 0.);
    cv::projectPoints(v_pts, zero, zero, cv::Matx33d(_cam.f, 0., _cam.cx, 0., _cam.f, _cam.cy, 0., 0., 1.), _cam.dist, v_px);
    return v_px;
  };
  const auto v_start = project(-0.005), v_end = project(0.005);
  double     speed = 0.;
  for (size_t i = 0; i < v_start.size(); ++i)
    speed += cv::norm(v_end[i] - v_start[i]) / (0.01 * v_start.size());

  const int nb = std::max(1, static_cast<int>(std::ceil(1.5 * _length)));
  cv::Mat   sum(_cam.size, CV_32F, cv::Scalar(0.));
  for (int i = 0; i < nb; ++i)
  {
    cv::Mat img;
    render(_cam, _v_rays, move(_length / speed * ((i + 0.5) / nb - 0.5)), _rng, _color).convertTo(img, CV_32F);
    sum += img;
  }

  // The average has less noise than a single image
  cv::Mat noise(_cam.size, CV_32F), img;
  _rng.fill(noise, cv::RNG::NORMAL, 0., 2. * std::sqrt(1. - 1. / nb));
  cv::Mat(sum / nb + noise).convertTo(img, CV_8U);
  return img;
}

// The images taken while the target moves quickly must be rejected, and the other ones must not
static void
testBlurryImages(const fs::path& _dir, const std::string& _config)
{
  const TrueCam ref{{800, 500}, 440., 408., 244., {-0.28, 0.07, 0.0005, -0.0003}, false};
  const auto    v_rays = computeRays(ref);
  const auto    v_poses = makePoses(14, 0.5, 0.8, 0.2);

  const std::string april_config = (_dir / "blur_aprilgrid.yaml").string();
  std::ofstream(april_config) << "%YAML 1.0\n---\ntarget_type: \"aprilgrid\"\ntarget_nb_rows: " << kTagRows << "\ntarget_nb_cols: " << kTagCols
                              << "\ntag_size: " << kTagSize << "\ntag_space: " << kTagSpace << "\ndebug: 0\n";

  // Runs the calibration, with its log
  const auto calibrate = [&](const std::string& _base_config, const std::string& _option, const fs::path& _images, std::string& _log) {
    const std::string config = (_dir / "blur.yaml").string();
    fs::copy_file(_base_config, config, fs::copy_options::overwrite_existing);
    std::ofstream(config, std::ios::app) << _option;

    std::ostringstream log;
    std::streambuf*    p_cout_buf = std::cout.rdbuf(log.rdbuf());
    Camera             cam(_images.string(), true, "radtan4", 70.);
    try
    {
      EZCalibrator(config).runCalibration(&cam, false);
    }
    catch (...)
    {
      std::cout.rdbuf(p_cout_buf);
      throw;
    }
    std::cout.rdbuf(p_cout_buf);
    _log = log.str();
    return cam;
  };

  for (const bool is_april : {false, true})
  {
    const std::string     name = is_april ? "blurry aprilgrid" : "blurry chessboard", base_config = is_april ? april_config : _config;
    const fs::path        images = _dir / (is_april ? "blur_aprilgrid" : "blur_chessboard");
    const Sophus::SE3d    offset(Sophus::SO3d(), is_april ? Eigen::Vector3d(0.12, 0.28, 0.) : Eigen::Vector3d(0., 0., 0.));
    const Eigen::Vector3d center = is_april ? Eigen::Vector3d(0.18, -0.08, 0.) : Eigen::Vector3d(0.5 * kCols * kSquare, 0.5 * kRows * kSquare, 0.);

    fs::create_directories(images);
    std::mt19937        gen(3);
    cv::RNG             rng(7);
    std::vector<double> v_lengths;
    for (size_t i = 0; i < v_poses.size(); ++i)
    {
      v_lengths.push_back(i % 3 == 2 ? 6. : i % 3 == 1 ? 1.5 : 0.);
      const cv::Mat img = renderMotion(ref, v_rays, v_poses[i] * offset, center, v_lengths.back(), gen, rng,
                                       is_april ? aprilgridColor : chessboardColor);
      cv::imwrite((images / imgName(i)).string(), img);
    }

    std::string  log;
    const Camera all_cam = calibrate(base_config, "", images, log);
    check(log.find("lurry: ") == std::string::npos && all_cam.m_v_calib_frames[0].m_edge_spread < 0., name + ": not measured by default");
    check(all_cam.m_v_calib_frames.size() >= 13, name + ": the target is detected in " + std::to_string(all_cam.m_v_calib_frames.size()) + " images");

    const Camera measured_cam = calibrate(base_config, "max_blur: 100\n", images, log);
    // Blurs given by the log. The motion is not uniform over the target, so they are only known approximately.
    double mean_err = 0.;
    for (const auto& frame : measured_cam.m_v_calib_frames)
    {
      const std::string prefix = "\nBlur: " + frame.m_img_name + " (";
      const size_t      pos = log.find(prefix);
      const double      blur = pos == std::string::npos ? 1e3 : std::atof(log.c_str() + pos + prefix.size());
      mean_err += std::abs(blur - v_lengths[std::stoi(frame.m_img_name.substr(2, 3))]) / measured_cam.m_v_calib_frames.size();
    }
    checkNear(mean_err, 0., 1., name + ": mean error of the measured blur (px)");
    check(measured_cam.m_v_calib_frames.size() == all_cam.m_v_calib_frames.size(), name + ": all the images are kept with a high max_blur");

    const Camera sharp_cam = calibrate(base_config, "max_blur: 3.5\n", images, log);
    size_t       nb_blurry = 0;
    for (const auto& frame : sharp_cam.m_v_calib_frames)
      nb_blurry += v_lengths[std::stoi(frame.m_img_name.substr(2, 3))] > 3.5;
    check(nb_blurry == 0 && sharp_cam.m_v_calib_frames.size() == 10 && sharp_cam.m_v_warnings.empty(), name + ": only the blurry images are rejected");
    check(log.find("Too blurry: im002.png (") != std::string::npos && log.find("\nBlur: im000.png (") != std::string::npos, name + ": the log gives the blur");
    checkCamera(sharp_cam, ref, is_april ? 1. : 0.6, name);

    // Only 2 sharp images: some of the blurry ones are needed
    for (size_t i = 0; i < v_poses.size(); ++i)
      if (v_lengths[i] < 3.5 && i > 1)
        fs::remove(images / imgName(i));
    const Camera few_cam = calibrate(base_config, "max_blur: 3.5\n", images, log);
    check(few_cam.m_v_calib_frames.size() == 5 && few_cam.m_v_calib_frames[0].m_img_name == imgName(0) && few_cam.m_v_calib_frames[1].m_img_name == imgName(1),
          name + ": enough images are kept, starting with the sharp ones");
    check(!few_cam.m_v_warnings.empty() && few_cam.m_v_warnings.back().find("Only 2 images with a blur below 3.5 px") == 0, name + ": warning if there are not enough sharp images");
  }

  std::string log;
  checkThrows([&] { calibrate(_config, "max_blur: -1\n", _dir / "blur_chessboard", log); }, "max_blur rejected: -1");
}

static void
testBadInputs(const fs::path& _dir, const std::string& _config)
{
  fs::create_directories(_dir / "empty");
  fs::create_directories(_dir / "no_target");
  for (int i = 0; i < 4; ++i)
    cv::imwrite((_dir / "no_target" / imgName(i)).string(), cv::Mat(480, 640, CV_8U, cv::Scalar(130)));

  EZCalibrator calibrator(_config);
  for (const std::string name : {"empty", "no_target"})
  {
    Camera cam((_dir / name).string(), true, "radtan4", 70.);
    checkThrows([&] { calibrator.runCalibration(&cam); }, "folder rejected: " + name);
  }
  for (const double fov : {0., 180., 190.})
    checkThrows([&] { Camera((_dir / "empty").string(), true, "kannalabrandt", fov); }, "prior_fov rejected: " + std::to_string(fov));
}

int
main()
{
  char tmpl[] = "/tmp/ezcalib_test_XXXXXX";
  if (mkdtemp(tmpl) == nullptr)
  {
    std::cerr << "Failed to create a temporary folder\n";
    return 1;
  }
  const fs::path    dir(tmpl);
  const std::string config = (dir / "config.yaml").string();
  std::ofstream(config) << "%YAML 1.0\n---\ntarget_type: \"chessboard\"\ntarget_nb_rows: " << kRows << "\ntarget_nb_cols: " << kCols
                        << "\nsquare_size: " << kSquare << "\ndebug: 0\n";

  try
  {
    testModels();
    testBadInputs(dir, config);
    testOutliers(dir, config, {{5, 30}}, "one outlier in one view");
    testOutliers(dir, config, {{3, 0}, {3, 40}, {8, 12}, {8, 65}}, "two outliers in two views");
    testPoseRecovery(dir, config);
    testWrongPriorFov(dir, config);
    testSmallTags(dir);
    testBlurryImages(dir, config);
    testStereo(dir, config);
    testMultiCamera(dir, config);
    testUnsynchronizedCameras(dir, config);
    testFisheye(dir, config);
  }
  catch (const std::exception& e)
  {
    check(false, std::string("unexpected exception: ") + e.what());
  }

  fs::remove_all(dir);
  std::cerr << "\n" << nb_failures << " failure(s)\n";
  return nb_failures == 0 ? 0 : 1;
}
