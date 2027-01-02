#include <Eigen/Core>
#include <algorithm>
#include <experimental/filesystem>
#include <fstream>
#include <opencv2/core/eigen.hpp>

#include "calib_report.hpp"
#include "ezcalibrator.hpp"
namespace fs = std::experimental::filesystem;

void
setupCameras(const std::string& _config_file_path, std::vector<Camera>& _v_cameras)
{
  const cv::FileStorage fsSettings(_config_file_path, cv::FileStorage::READ);

  if (!fsSettings.isOpened())
  {
    std::cerr << "Failed to open settings file...";
    exit(-1);
  }

  const cv::FileNode node_input_images = fsSettings["input_images_folder"];

  if (node_input_images.isSeq())
  {
    const size_t nb_cams = node_input_images.size();

    const cv::FileNode node_mono_focal  = fsSettings["use_mono_focal"];
    const cv::FileNode node_dist_models = fsSettings["dist_model"];
    const cv::FileNode node_prior_fovs  = fsSettings["prior_fov"];

    if (node_mono_focal.size() != nb_cams)
    {
      std::cerr << "\nError!\n";
      std::cerr << "\nConfig file must have as many mono focals info as provided input image folders!\n";
      exit(-1);
    }
    else if (node_dist_models.size() != nb_cams)
    {
      std::cerr << "\nError!\n";
      std::cerr << "\nConfig file must have as many dist models as provided input image folders!\n";
      exit(-1);
    }
    else if (node_prior_fovs.size() != nb_cams)
    {
      std::cerr << "\nError!\n";
      std::cerr << "\nConfig file must have as many prior fovs as provided input image folders!\n";
      exit(-1);
    }

    _v_cameras.reserve(nb_cams);

    for (size_t i = 0; i < nb_cams; ++i)
    {
      _v_cameras.emplace_back(node_input_images[i].string(),
                              int(node_mono_focal[i]),
                              node_dist_models[i].string(),
                              node_prior_fovs[i].real());
    }
  }
  else
  {
    _v_cameras.emplace_back(_config_file_path);
  }

  cv::waitKey(2000);
}

void
writeCamerasCalib(const std::vector<Camera>& _v_cameras, const std::string& _out_cam_path = "cam_calib.yaml")
{
  fs::path out_cam_path(_out_cam_path);

  if (!out_cam_path.has_extension())
  {
    out_cam_path += ".yaml";
  }
  else if (out_cam_path.extension() != ".yaml")
  {
    out_cam_path.replace_extension("yaml");

    std::cout << "\n\nProvided cam path was not a yaml file: " << _out_cam_path;
    std::cout << "\nSwitching to new cam path: " << out_cam_path;
  }

  if (fs::exists(out_cam_path))
  {
    fs::remove(out_cam_path);
  }

  std::ofstream cam_calib_file(out_cam_path);

  if (!cam_calib_file.is_open())
  {
    std::cerr << "Failed to create " << out_cam_path << " calib file...";
    exit(-1);
  }

  cam_calib_file << std::fixed << std::setprecision(9);

  cam_calib_file << "%YAML:1.0\n";
  cam_calib_file << "---\n\n";

  cam_calib_file << "#Camera Calibration Parameters\n\n";
  for (size_t i = 0; i < _v_cameras.size(); ++i)
  {
    const auto& cam = _v_cameras[i];

    cam_calib_file << "\n#Camera #" + std::to_string(i) + "\n";

    for (const auto& warning : cam.m_v_warnings)
    {
      cam_calib_file << "#WARNING! " << warning << "\n";
    }
    if (!cam.m_is_calibrated)
    {
      continue;
    }

    cam_calib_file << "cam" + std::to_string(i) << ":\n";

    cam_calib_file << "  input_images_folder: " << cam.m_input_images_path << "\n";
    cam_calib_file << "  use_mono_focal: " << static_cast<int>(cam.m_use_mono_focal) << "\n";
    cam_calib_file << "  dist_model: " << cam.m_dist_model << "\n";

    cam_calib_file << "  image_size: [" << static_cast<int>(cam.m_pcalib_params->m_img_width) << ", "
                   << static_cast<int>(cam.m_pcalib_params->m_img_height) << "]\n";

    const auto vcalib_params = cam.m_pcalib_params->getParameters();
    cam_calib_file << "  intrisics_parameters: [";
    for (size_t j = 0; j < vcalib_params.size(); ++j)
    {
      if (j < vcalib_params.size() - 1)
        cam_calib_file << vcalib_params[j] << ", ";
      else
        cam_calib_file << vcalib_params[j] << "]\n";
    }

    const auto vcalib_params_std = cam.m_pcalib_params->getParametersStd();
    cam_calib_file << "                         # +/- [";
    for (size_t j = 0; j < vcalib_params_std.size(); ++j)
    {
      if (j < vcalib_params_std.size() - 1)
        cam_calib_file << vcalib_params_std[j] << ", ";
      else
        cam_calib_file << vcalib_params_std[j] << "]\n";
    }

    const auto vdist_coefs = cam.m_pdist_params->getDistParameters();
    cam_calib_file << "  distortion_coefs: [";
    for (size_t j = 0; j < vdist_coefs.size(); ++j)
    {
      if (j < vdist_coefs.size() - 1)
        cam_calib_file << vdist_coefs[j] << ", ";
      else
        cam_calib_file << vdist_coefs[j] << "]\n";
    }

    const auto vdist_coefs_std = cam.m_pdist_params->getDistParamsStd();
    cam_calib_file << "                         # +/- [";
    for (size_t j = 0; j < vdist_coefs_std.size(); ++j)
    {
      if (j < vdist_coefs_std.size() - 1)
        cam_calib_file << vdist_coefs_std[j] << ", ";
      else
        cam_calib_file << vdist_coefs_std[j] << "]\n";
    }

    if (i > 0 && cam.m_is_registered)
    {
      const Eigen::Matrix<double, 3, 4> T_cam0_2_cam = cam.m_T_cam0_2_cam.matrix3x4();

      cam_calib_file << "  #Transformation from cam0 frame to cam #" + std::to_string(i) + " frame.\n";
      if (!cam.hasTransformationStd())
        cam_calib_file << "  #Uncertainty not available.\n";
      else
        cam_calib_file << "  #Translation +/- [" << cam.m_trans_std[0] << ", " << cam.m_trans_std[1] << ", " << cam.m_trans_std[2]
                       << "], rotation (degrees) +/- [" << cam.m_rot_std_deg[0] << ", " << cam.m_rot_std_deg[1] << ", " << cam.m_rot_std_deg[2] << "]\n";
      cam_calib_file << "  #Median error of its " << cam.m_v_pair_errors.size() << " image pairs: " << cam.m_pairs_med_err << " px.\n";
      cam_calib_file << "  T_cam0_2_cam: [";
      for (int r = 0; r < 3; ++r)
      {
        if (r > 0)
          cam_calib_file << "                ";
        for (int c = 0; c < 4; ++c)
        {
          if (r == 2 && c == 3)
            cam_calib_file << T_cam0_2_cam(r, c) << "]\n";
          else
            cam_calib_file << T_cam0_2_cam(r, c) << ", ";
        }
        cam_calib_file << "\n";
      }
    }
  }

  std::cout << "\nCameras Calibration Results written to: " << out_cam_path << "!\n\n";
}

int
runApp(int argc, char* argv[])
{
  std::cout << "\n===============================================\n";
  std::cout << "\tEZCalib - Multi-Camera Calibration";
  std::cout << "\n===============================================\n";

  std::cout << "\n_cpp_version: " << __cplusplus << "\n";

  std::vector<std::string> v_args;
  std::string              report_path;
  bool                     valid_args = true;
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg != "--report")
      v_args.push_back(arg);
    else if (i + 1 < argc)
      report_path = argv[++i];
    else
      valid_args = false;
  }

  if (v_args.empty() || !valid_args)
  {
    std::cout << "\nUsage: ./ezcalib calib_config_path (optionnal: out_calib_file_path) (optionnal: --report out_report_path.json)\n";
    exit(-1);
  }

  if (!report_path.empty())
  {
    // The program reading the report (e.g. the GUI) might follow the progress through a pipe
    std::cout << std::unitbuf;
  }

  // Setup Calib Problem
  const std::string calib_config_path = v_args[0];

  EZCalibrator ezmono_calibrator(calib_config_path);

  std::vector<Camera> v_cameras;
  setupCameras(calib_config_path, v_cameras);

  for (size_t i = 0; i < v_cameras.size(); ++i)
  {
    std::cout << "\nCalibrating camera #" << i << "\n";

    if (v_cameras.size() == 1)
    {
      ezmono_calibrator.runCalibration(&v_cameras[i]);
      continue;
    }

    // A camera that fails must not prevent from getting the results of the other ones
    try
    {
      ezmono_calibrator.runCalibration(&v_cameras[i], false);
    }
    catch (const std::exception& e)
    {
      v_cameras[i].addWarning(std::string("Not calibrated! ") + e.what());
    }
  }

  if (std::none_of(v_cameras.begin(), v_cameras.end(), [](const Camera& _cam) { return _cam.m_is_calibrated; }))
  {
    throw std::runtime_error("None of the cameras could be calibrated");
  }

  if (v_cameras.size() > 1)
  {
    ezmono_calibrator.runMultiCameraCalib(v_cameras);
  }

  if (v_args.size() > 1)
    writeCamerasCalib(v_cameras, v_args[1]);
  else
    writeCamerasCalib(v_cameras);

  if (!report_path.empty())
  {
    writeCalibReport(makeCalibReport(v_cameras, ezmono_calibrator.getTargetCoords()), report_path);
  }

  // Repeated here, as they can be far above in the log
  bool is_complete = true;
  for (size_t i = 0; i < v_cameras.size(); ++i)
  {
    for (const auto& warning : v_cameras[i].m_v_warnings)
    {
      std::cout << "WARNING! Camera #" << i << ": " << warning << "\n";
    }
    is_complete &= v_cameras[i].m_is_calibrated && (v_cameras.size() == 1 || v_cameras[i].m_is_registered);
  }

  return is_complete ? 0 : kIncompleteExitCode;
}

int
main(int argc, char* argv[])
{
  try
  {
    return runApp(argc, argv);
  }
  catch (const std::exception& e)
  {
    std::cerr << "\nERROR! " << e.what() << "\n";
    return 1;
  }
}
