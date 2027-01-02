// Runs the same calibration from the GUI and directly with the CLI, and checks that the results are the same.
// With an argument, screenshots of the GUI are saved to this folder.

#include <QApplication>
#include <QComboBox>
#include <QEventLoop>
#include <QFile>
#include <QProcess>
#include <QRegularExpression>
#include <QTabWidget>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "calib_config.hpp"
#include "calib_report.hpp"
#include "config_panel.hpp"
#include "main_window.hpp"

static int nb_failures = 0;

static void
check(const bool _ok, const std::string& _what)
{
  std::cerr << (_ok ? "[ OK ] " : "[FAIL] ") << _what << "\n";
  nb_failures += !_ok;
}

static QByteArray
readFile(const QString& _path)
{
  QFile file(_path);
  return file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray();
}

// Checks that two calibration files have the same text, and the same numbers up to _tol.
// The last digits can change between two runs of the CLI itself, as the sums computed by
// the threads of Ceres depend on the order in which they finish.
static bool
sameCalibration(const QString& _a, const QString& _b, const double _tol)
{
  static const QRegularExpression kNumber("-?\\d+\\.\\d+");

  QString text_a = _a, text_b = _b;
  if (_a.isEmpty() || text_a.replace(kNumber, "#") != text_b.replace(kNumber, "#"))
  {
    return false;
  }

  auto it_a = kNumber.globalMatch(_a), it_b = kNumber.globalMatch(_b);
  int  nb_numbers = 0;
  for (; it_a.hasNext() && it_b.hasNext(); ++nb_numbers)
  {
    if (!(std::abs(it_a.next().captured().toDouble() - it_b.next().captured().toDouble()) <= _tol))
    {
      return false;
    }
  }
  return nb_numbers > 0 && !it_a.hasNext() && !it_b.hasNext();
}

// Chessboard of 7 x 12 squares of 5 cm
static const int    kRows = 7, kCols = 12;
static const double kSquare = 0.05;

static const std::vector<double> kDist = {-0.25, 0.06, 0.0004, -0.0003};  // k1, k2, p1, p2

// Chessboards seen by a distorted camera at _baseline on the right of the first one
static void
renderImages(const QString& _dir, const cv::Size& _size, const double _focal, const double _baseline)
{
  const int kPx = 60;  // Size of a square on the board image
  cv::Mat   board((kRows + 2) * kPx, (kCols + 2) * kPx, CV_8U, cv::Scalar(235));
  for (int r = 0; r < kRows; ++r)
    for (int c = 0; c < kCols; ++c)
      if ((r + c) % 2 == 0)
        board(cv::Rect((c + 1) * kPx, (r + 1) * kPx, kPx, kPx)).setTo(20);

  const cv::Matx33d K(_focal, 0., 0.5 * _size.width + 5., 0., _focal, 0.5 * _size.height - 4., 0., 0., 1.);

  // Undistorted position of each pixel, in a larger pinhole image
  const cv::Size           big(2 * _size.width, 2 * _size.height);
  const cv::Matx33d        K_big(_focal, 0., _size.width, 0., _focal, _size.height, 0., 0., 1.);
  std::vector<cv::Point2f> v_px, v_undist;
  for (int v = 0; v < _size.height; ++v)
    for (int u = 0; u < _size.width; ++u)
      v_px.emplace_back(u, v);
  cv::undistortPoints(v_px, v_undist, K, kDist, cv::noArray(), K_big);
  const cv::Mat map(_size, CV_32FC2, v_undist.data());

  cv::RNG rng(1), noise_rng(2);
  for (int i = 0; i < 14; ++i)
  {
    const cv::Vec3d rvec(rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-0.2, 0.2));
    const double    z = rng.uniform(0.6, 0.9), x = rng.uniform(-0.2, 0.2) * z, y = rng.uniform(-0.12, 0.12) * z;
    cv::Matx33d     R;
    cv::Rodrigues(rvec, R);
    const cv::Vec3d t
        = cv::Vec3d(x - _baseline, y, z) - R * cv::Vec3d(0.5 * kCols * kSquare, 0.5 * kRows * kSquare, 0.);

    const double      s = kSquare / kPx;
    const cv::Matx33d board_2_plane(s, 0., (0.5 - kPx) * s, 0., s, (0.5 - kPx) * s, 0., 0., 1.);
    const cv::Matx33d plane_2_cam(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1), t[1], R(2, 0), R(2, 1), t[2]);

    cv::Mat pinhole, img, noise(_size, CV_16S);
    cv::warpPerspective(
        board, pinhole, K_big * plane_2_cam * board_2_plane, big, cv::INTER_AREA, cv::BORDER_CONSTANT, cv::Scalar(130));
    cv::remap(pinhole, img, map, cv::noArray(), cv::INTER_LINEAR);
    cv::GaussianBlur(img, img, cv::Size(), 0.8);
    noise_rng.fill(noise, cv::RNG::NORMAL, 0., 2.);
    cv::add(img, noise, img, cv::noArray(), CV_8U);

    // No target in two consecutive images: the next one must not be skipped, as it would lose an image pair
    if (i == 4 || i == 5)
      img.setTo(130);
    cv::imwrite(QString("%1/im%2.png").arg(_dir).arg(i, 3, 10, QChar('0')).toStdString(), img);
  }
}

static bool
waitForCalibration(MainWindow& _window)
{
  bool       success = false;
  QEventLoop loop;
  QObject::connect(&_window, &MainWindow::calibrationFinished, &loop, [&](const bool _success) {
    success = _success;
    loop.quit();
  });
  QTimer::singleShot(120000, &loop, &QEventLoop::quit);
  loop.exec();
  return success;
}

static void
testConfig(const QString& _dir)
{
  CalibConfig config;
  config.v_cameras.resize(2);
  config.v_cameras[0].images_folder = "/some \"quoted\" \\ folder/left é";
  config.v_cameras[1]               = {"/right: #1", false, "kannalabrandt", 123.456789012345678};
  config.target_type                = "aprilgrid";
  config.tag_size                   = 0.1 / 3.;
  config.tag_space                  = 1.;
  config.target_nb_rows             = 6;
  config.target_nb_cols             = 8;
  config.debug                      = true;

  for (const size_t nb_cams : {2, 1})
  {
    config.v_cameras.resize(nb_cams);
    config.save(_dir + "/config_test.yaml");
    const CalibConfig loaded = CalibConfig::load(_dir + "/config_test.yaml");

    bool same = loaded.v_cameras.size() == nb_cams && loaded.target_type == config.target_type
                && loaded.tag_size == config.tag_size && loaded.tag_space == config.tag_space
                && loaded.target_nb_rows == config.target_nb_rows && loaded.target_nb_cols == config.target_nb_cols
                && loaded.debug == config.debug;
    for (size_t i = 0; same && i < nb_cams; ++i)
    {
      const auto &a = loaded.v_cameras[i], &b = config.v_cameras[i];
      same = a.images_folder == b.images_folder && a.use_mono_focal == b.use_mono_focal && a.dist_model == b.dist_model
             && a.prior_fov == b.prior_fov;
    }
    check(same, "the config is unchanged by saving and loading it, with " + std::to_string(nb_cams) + " camera(s)");
  }
}

// The optional settings must be kept as they are, including when they are not set
static void
testOptionalSettings(const QString& _dir)
{
  CalibConfig config;
  config.target_type = "aprilgrid";

  ConfigPanel panel;
  for (const std::optional<bool>& adaptive :
       {std::optional<bool>(true), std::optional<bool>(false), std::optional<bool>()})
  {
    for (const std::optional<double>& ratio : {std::optional<double>(1. / 3.), std::optional<double>()})
    {
      config.adaptive_subpix_window = adaptive;
      config.subpix_window_ratio    = ratio;
      config.save(_dir + "/options_in.yaml");

      panel.setConfig(CalibConfig::load(_dir + "/options_in.yaml"));
      panel.config().save(_dir + "/options_out.yaml");

      const CalibConfig out     = CalibConfig::load(_dir + "/options_out.yaml");
      const QByteArray  content = readFile(_dir + "/options_out.yaml");
      check(out.adaptive_subpix_window == adaptive && out.subpix_window_ratio == ratio
                && content.contains("\nadaptive_subpix_window:") == adaptive.has_value()
                && content.contains("\nsubpix_window_ratio:") == ratio.has_value(),
            "the corner window options are kept by the GUI");
    }
  }
}

static void
testRefineIntrinsics(const QString& _dir)
{
  CalibConfig config;
  config.v_cameras.resize(2);

  ConfigPanel panel;
  const auto* combo = panel.findChild<QComboBox*>("refine_intrinsics");
  for (const std::optional<bool>& refine : {std::optional<bool>(true), std::optional<bool>(false), std::optional<bool>()})
  {
    config.refine_intrinsics = refine;
    config.save(_dir + "/refine_in.yaml");
    panel.setConfig(CalibConfig::load(_dir + "/refine_in.yaml"));
    panel.config().save(_dir + "/refine_out.yaml");
    check(CalibConfig::load(_dir + "/refine_out.yaml").refine_intrinsics == refine
              && readFile(_dir + "/refine_out.yaml").contains("\nrefine_intrinsics:") == refine.has_value(),
          "the option to refine the intrinsics is kept by the GUI");
  }
  const bool is_shown = combo->isVisibleTo(&panel);
  config.v_cameras.resize(1);
  panel.setConfig(config);
  check(is_shown && !combo->isVisibleTo(&panel), "the option to refine the intrinsics is only shown with several cameras");
}

static void
testMaxBlur(const QString& _dir)
{
  CalibConfig config;
  ConfigPanel panel;
  for (const std::optional<double>& blur : {std::optional<double>(3.5), std::optional<double>(0.), std::optional<double>()})
  {
    config.max_blur = blur;
    config.save(_dir + "/blur_in.yaml");
    panel.setConfig(CalibConfig::load(_dir + "/blur_in.yaml"));
    panel.config().save(_dir + "/blur_out.yaml");
    check(CalibConfig::load(_dir + "/blur_out.yaml").max_blur == blur && readFile(_dir + "/blur_out.yaml").contains("\nmax_blur:") == blur.has_value(),
          "the maximum blur is kept by the GUI");
  }
}

static void
testCalibration(const QString& _dir, const QString& _screenshots)
{
  QDir(_dir).mkdir("left");
  QDir(_dir).mkdir("right");
  renderImages(_dir + "/left", {800, 600}, 560., 0.);
  renderImages(_dir + "/right", {960, 720}, 670., 0.1);

  // Config written by hand, as a user of the CLI would
  QFile file(_dir + "/cli_config.yaml");
  if (!file.open(QIODevice::WriteOnly))
    throw std::runtime_error("failed to write the config");
  file.write(("%YAML 1.0\n---\ninput_images_folder:\n  - " + _dir + "/left\n  - " + _dir + "/right\n"
              + "use_mono_focal:\n  - 1\n  - 0\ndist_model:\n  - radtan4\n  - radtan5\nprior_fov:\n  - 70.0\n  - 75.0\n"
              + "target_type: \"chessboard\"\ntarget_nb_rows: 7\ntarget_nb_cols: 12\nsquare_size: 0.05\ndebug: 0\n")
                 .toUtf8());
  file.close();

  // Without --report, to also check that the report does not change the results
  QProcess cli;
  cli.start(CalibRunner::executablePath(), {_dir + "/cli_config.yaml", _dir + "/cli_calib.yaml"});

  MainWindow window;
  window.show();
  window.openConfig(_dir + "/cli_config.yaml");
  window.setOutputPath(_dir + "/gui_calib.yaml");
  const QString error = window.startCalibration();
  check(error.isEmpty(), "the calibration starts from the GUI " + error.toStdString());
  check(waitForCalibration(window), "the calibration succeeds from the GUI");
  if (cli.state() != QProcess::NotRunning)
    cli.waitForFinished(120000);
  check(cli.state() == QProcess::NotRunning && cli.exitStatus() == QProcess::NormalExit && cli.exitCode() == 0,
        "the calibration succeeds from the CLI");

  const QString cli_calib = readFile(_dir + "/cli_calib.yaml"), gui_calib = readFile(_dir + "/gui_calib.yaml");
  check(sameCalibration(cli_calib, gui_calib, 1e-6), "the CLI and the GUI give the same calibration");
  check(!sameCalibration("fx: 1.00001", "fx: 1.00002", 1e-6) && !sameCalibration("fx: 1.0", "fy: 1.0", 1e-6)
            && sameCalibration("fx: 1.000000001", "fx: 1.000000002", 1e-6),
        "different calibrations are detected");

  // The errors of the report must be the ones of the calibration
  const CalibReport report = readCalibReport((_dir + "/gui_calib_report.json").toStdString());
  check(report.v_cameras.size() == 2, "there are two cameras in the report");
  for (const auto& cam : report.v_cameras)
  {
    bool same = cam.v_views.size() >= 10;
    for (const auto& view : cam.v_views)
    {
      double sum_sq = 0.;
      for (size_t i = 0; i < view.v_obs.size(); ++i)
      {
        const cv::Point2d err = view.v_proj[i] - view.v_obs[i];
        sum_sq += err.dot(err);
      }
      same &= view.well_fitted && view.v_obs.size() == (kRows - 1) * (kCols - 1)
              && std::abs(std::sqrt(sum_sq / view.v_obs.size()) - view.rmse_err) < 1e-9;
    }
    check(same, "the corners of the report have the RMSE given by the calibration");

    // Farthest image corner from the true principal point, undistorted with the true parameters
    const double             focal = cam.img_size.width == 800 ? 560. : 670.;
    std::vector<cv::Point2d> v_pt
        = {{(0.5 * cam.img_size.width + 5.) / focal, (0.5 * cam.img_size.height + 3.) / focal}};
    v_pt[0] = -v_pt[0];
    cv::undistortPoints(v_pt, v_pt, cv::Matx33d::eye(), kDist);
    const double ref_angle = std::atan(cv::norm(v_pt[0])) * 180. / M_PI, angle = CameraModel(cam).maxAngle();
    check(std::abs(angle - ref_angle) < 0.5,
          "angle of the image corners: " + std::to_string(angle) + " (expected " + std::to_string(ref_angle) + ")");
  }

  // The undistorted image must be the one of OpenCV
  const auto&       cam = report.v_cameras[0];
  const auto&       v_K = cam.v_intrinsics;
  const cv::Matx33d K(v_K[0], 0., v_K[2], 0., v_K[1], v_K[3], 0., 0., 1.);
  const cv::Mat     img = cv::imread((_dir + "/left/im000.png").toStdString());
  for (const double scale : {1., 0.7})
  {
    const cv::Matx33d new_K(scale * v_K[0], 0., v_K[2], 0., scale * v_K[1], v_K[3], 0., 0., 1.);
    cv::Mat           ref;
    cv::undistort(img, ref, K, cam.v_dist, new_K);
    const double diff
        = cv::norm(ref, CameraModel(cam).undistort(img, scale), cv::NORM_L1) / static_cast<double>(img.total() * 3);
    check(diff < 0.5,
          "undistorted image, with a focal scale of " + std::to_string(scale) + ": mean difference with OpenCV of "
              + std::to_string(diff));
  }

  const auto* table  = window.findChild<QTableWidget*>();
  const auto  status = [&](const int _row) { return table->item(_row, 1)->text(); };
  check(table->rowCount() == 14 && status(0) == "Good" && status(4) == "No target found"
            && status(5) == "No target found" && status(6) == "Good" && status(7) == "Good",
        "the GUI shows which images are used");

  auto* tabs = window.findChild<QTabWidget*>();
  for (int i = 0; i < tabs->count(); ++i)
  {
    tabs->setCurrentIndex(i);
    const QPixmap pixmap = window.grab();
    if (!_screenshots.isEmpty())
      check(pixmap.save(QString("%1/tab%2.png").arg(_screenshots).arg(i)), "screenshot " + std::to_string(i));
  }

  // Export of the undistorted images
  QDir(_dir).mkdir("undistorted");
  window.exportUndistorted(_dir + "/undistorted");
  const cv::Mat exported = cv::imread((_dir + "/undistorted/im000.png").toStdString());
  check(listImages(_dir + "/undistorted").size() == 14
            && cv::norm(exported, CameraModel(cam).undistort(img, 1.), cv::NORM_INF) == 0.
            && cv::FileStorage((_dir + "/undistorted/undistorted_calib.yaml").toStdString(),
                               cv::FileStorage::READ)["intrisics_parameters"]
                       .size()
                   == 4,
        "the undistorted images are exported");
  bool rejected = false;
  try
  {
    window.exportUndistorted(_dir + "/left");
  }
  catch (const std::runtime_error&)
  {
    rejected = true;
  }
  check(rejected, "the original images can not be replaced by the undistorted ones");

  // A failure of the CLI must be reported, without results
  QDir(_dir).mkdir("empty");
  cv::imwrite((_dir + "/empty/im000.png").toStdString(), cv::Mat(480, 640, CV_8U, cv::Scalar(130)));
  CalibConfig config = CalibConfig::load(_dir + "/cli_config.yaml");

  // With several cameras, the results of the other ones are kept
  config.v_cameras.insert(config.v_cameras.begin() + 1, config.v_cameras[0]);
  config.v_cameras[1].images_folder = _dir + "/empty";
  config.save(_dir + "/partial_config.yaml");
  window.openConfig(_dir + "/partial_config.yaml");
  window.setOutputPath(_dir + "/partial_calib.yaml");
  check(window.startCalibration().isEmpty() && waitForCalibration(window), "a calibration with a bad camera gives the other ones");
  const QString     partial_calib  = readFile(_dir + "/partial_calib.yaml");
  const CalibReport partial_report = readCalibReport((_dir + "/partial_calib_report.json").toStdString());
  check(partial_calib.contains("\ncam0:") && !partial_calib.contains("\ncam1:") && partial_calib.contains("\ncam2:")
            && partial_calib.contains("#WARNING! Not calibrated!")
            && cv::FileStorage((_dir + "/partial_calib.yaml").toStdString(), cv::FileStorage::READ)["cam2"]["T_cam0_2_cam"].size() == 12,
        "only the calibrated cameras are written");
  check(partial_report.v_cameras.size() == 2 && partial_report.v_cameras[1].id == 2 && partial_report.v_warnings.size() == 1
            && partial_report.v_cameras[1].v_pairs.size() >= 10 && partial_report.v_cameras[1].pairs_med_err > 0.
            && partial_report.v_cameras[1].pairs_med_err < 0.3 && partial_report.v_cameras[1].v_pairs[0].ref_cam == 0
            && partial_report.v_cameras[1].v_trans_std.size() == 3 && partial_report.v_cameras[1].v_rot_std_deg.size() == 3,
        "the report has the warning and the errors of the image pairs");
  auto* cam_list = window.findChild<QComboBox*>("cameras");
  cam_list->setCurrentIndex(1);
  check(cam_list->currentText().startsWith("Camera 2") && status(1) == "Good" && status(4) == "No target found",
        "the GUI shows the right images for the camera that follows the bad one");
  if (!_screenshots.isEmpty())
  {
    for (int i = 0; i < tabs->count(); ++i)
      if (tabs->tabText(i).contains("aram"))
        tabs->setCurrentIndex(i);
    window.grab().save(_screenshots + "/partial.png");
  }

  // One image of the second camera is blurred by a motion of 9 px along x
  const std::string blurry_path = (_dir + "/right/im007.png").toStdString();
  cv::Mat           blurry      = cv::imread(blurry_path, cv::IMREAD_GRAYSCALE);
  cv::blur(blurry, blurry, cv::Size(9, 1));
  cv::imwrite(blurry_path, blurry);
  config.v_cameras.erase(config.v_cameras.begin() + 1);
  config.max_blur = 3.5;
  config.save(_dir + "/blurry_config.yaml");
  window.openConfig(_dir + "/blurry_config.yaml");
  window.setOutputPath(_dir + "/blurry_calib.yaml");
  check(window.startCalibration().isEmpty() && waitForCalibration(window), "the calibration succeeds with a blurry image");
  cam_list->setCurrentIndex(0);
  const QString cam0_status = status(7);
  cam_list->setCurrentIndex(1);
  check(cam0_status == "Good" && status(7) == "Too blurry" && status(6) == "Good" && status(4) == "No target found",
        "the GUI shows the blurry image, which is only rejected for its camera");
  if (!_screenshots.isEmpty())
    window.grab().save(_screenshots + "/blurry.png");

  config.v_cameras.resize(1);
  config.v_cameras[0].images_folder = _dir + "/empty";
  config.save(_dir + "/bad_config.yaml");
  window.openConfig(_dir + "/bad_config.yaml");
  check(window.startCalibration().isEmpty() && !waitForCalibration(window), "a calibration without target fails");
  check(table->rowCount() == 1 && status(0).isEmpty(), "the previous results are not shown after a failure");
}

int
main(int argc, char* argv[])
{
  QApplication        app(argc, argv);
  const QTemporaryDir dir;
  try
  {
    testConfig(dir.path());
    testOptionalSettings(dir.path());
    testRefineIntrinsics(dir.path());
    testMaxBlur(dir.path());
    testCalibration(dir.path(), argc > 1 ? argv[1] : "");
  }
  catch (const std::exception& e)
  {
    check(false, std::string("unexpected exception: ") + e.what());
  }
  std::cerr << "\n" << nb_failures << " failure(s)\n";
  return nb_failures == 0 ? 0 : 1;
}
