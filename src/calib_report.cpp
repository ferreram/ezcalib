#include "calib_report.hpp"

#include <stdexcept>

CalibReport
makeCalibReport(const std::vector<Camera>& _v_cameras, const std::vector<Eigen::Vector3d>& _v_tgt_coords)
{
  CalibReport report;

  for (size_t id = 0; id < _v_cameras.size(); ++id)
  {
    const auto& cam = _v_cameras[id];

    for (const auto& warning : cam.m_v_warnings)
    {
      report.v_warnings.push_back("Camera " + std::to_string(id) + ": " + warning);
    }
    if (!cam.m_is_calibrated)
    {
      continue;
    }

    const auto& intrinsics = *cam.m_pcalib_params;

    CameraReport cam_report;
    cam_report.id                = static_cast<int>(id);
    cam_report.input_images_path = cam.m_input_images_path;
    cam_report.dist_model        = cam.m_dist_model;
    cam_report.use_mono_focal    = cam.m_use_mono_focal;
    cam_report.img_size = cv::Size(static_cast<int>(intrinsics.m_img_width), static_cast<int>(intrinsics.m_img_height));
    cam_report.v_intrinsics     = intrinsics.getParameters();
    cam_report.v_intrinsics_std = intrinsics.getParametersStd();
    cam_report.v_dist           = cam.m_pdist_params->getDistParameters();
    cam_report.v_dist_std       = cam.m_pdist_params->getDistParamsStd();

    if (id == 0 || cam.m_is_registered)
    {
      const Eigen::Matrix<double, 3, 4> T_cam0_2_cam = cam.m_T_cam0_2_cam.matrix3x4();
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c)
          cam_report.v_T_cam0_2_cam.push_back(T_cam0_2_cam(r, c));
    }
    if (cam.m_is_registered && cam.m_trans_std.minCoeff() > 0.)
    {
      cam_report.v_trans_std.assign(cam.m_trans_std.data(), cam.m_trans_std.data() + 3);
      cam_report.v_rot_std_deg.assign(cam.m_rot_std_deg.data(), cam.m_rot_std_deg.data() + 3);
    }
    cam_report.v_pairs        = cam.m_v_pair_errors;
    cam_report.pairs_med_err  = cam.m_pairs_med_err;
    cam_report.pairs_rmse_err = cam.m_pairs_rmse_err;

    for (const auto& frame : cam.m_v_calib_frames)
    {
      ViewReport view;
      view.img_name    = frame.m_img_name;
      view.med_err     = frame.med_err;
      view.rmse_err    = frame.rmse_err;
      view.nb_outliers = frame.nb_outliers;
      view.well_fitted = frame.isWellFitted();

      for (size_t i = 0; i < _v_tgt_coords.size(); ++i)
      {
        const cv::Point2f& corner = frame.m_v_corners_px[i];
        if (!intrinsics.isPointInImage(corner.x, corner.y))
        {
          continue;
        }

        const Eigen::Vector2d proj
            = intrinsics.projCamToImage(cam.m_pdist_params->distortCamPoint(frame.m_T_world_2_cam * _v_tgt_coords[i]));

        view.v_ids.push_back(static_cast<int>(i));
        view.v_obs.emplace_back(corner.x, corner.y);
        view.v_proj.emplace_back(proj[0], proj[1]);
      }

      cam_report.v_views.push_back(std::move(view));
    }

    report.v_cameras.push_back(std::move(cam_report));
  }

  return report;
}

void
writeCalibReport(const CalibReport& _report, const std::string& _path)
{
  cv::FileStorage file(_path, cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
  if (!file.isOpened())
  {
    throw std::runtime_error("Failed to create the report file: " + _path);
  }

  file << "ezcalib_report_version" << CalibReport::kVersion;
  file << "warnings" << _report.v_warnings;
  file << "cameras" << "[";
  for (const auto& cam : _report.v_cameras)
  {
    file << "{";
    file << "id" << cam.id;
    file << "input_images_folder" << cam.input_images_path;
    file << "dist_model" << cam.dist_model;
    file << "use_mono_focal" << static_cast<int>(cam.use_mono_focal);
    file << "image_size" << cam.img_size;
    file << "intrinsics" << cam.v_intrinsics;
    file << "intrinsics_std" << cam.v_intrinsics_std;
    file << "distortion" << cam.v_dist;
    file << "distortion_std" << cam.v_dist_std;
    file << "T_cam0_2_cam" << cam.v_T_cam0_2_cam;
    file << "translation_std" << cam.v_trans_std;
    file << "rotation_std_deg" << cam.v_rot_std_deg;
    file << "pairs_median_error" << cam.pairs_med_err;
    file << "pairs_rmse" << cam.pairs_rmse_err;
    file << "pairs" << "[";
    for (const auto& pair : cam.v_pairs)
    {
      file << "{" << "image" << pair.img_name << "reference_camera" << pair.ref_cam << "median_error" << pair.med_err << "}";
    }
    file << "]";
    file << "views" << "[";
    for (const auto& view : cam.v_views)
    {
      file << "{";
      file << "image" << view.img_name;
      file << "median_error" << view.med_err;
      file << "rmse" << view.rmse_err;
      file << "nb_outliers" << view.nb_outliers;
      file << "well_fitted" << static_cast<int>(view.well_fitted);
      file << "corner_ids" << view.v_ids;
      file << "corners" << view.v_obs;
      file << "reprojections" << view.v_proj;
      file << "}";
    }
    file << "]" << "}";
  }
  file << "]";
  file.release();
}

CalibReport
readCalibReport(const std::string& _path)
{
  CalibReport report;

  try
  {
    const cv::FileStorage file(_path, cv::FileStorage::READ);
    if (!file.isOpened())
    {
      throw std::runtime_error("the file can not be opened");
    }
    if (static_cast<int>(file["ezcalib_report_version"]) != CalibReport::kVersion)
    {
      throw std::runtime_error("this is not an EZCalib report, or it comes from another version");
    }

    // The reports written by the previous versions do not have the warnings, the ids and the pairs
    file["warnings"] >> report.v_warnings;

    for (const auto& cam_node : file["cameras"])
    {
      CameraReport cam;
      cam_node["translation_std"] >> cam.v_trans_std;
      cam_node["rotation_std_deg"] >> cam.v_rot_std_deg;
      cam.id                = cam_node["id"].empty() ? static_cast<int>(report.v_cameras.size()) : static_cast<int>(cam_node["id"]);
      cam.input_images_path = cam_node["input_images_folder"].string();
      cam.dist_model        = cam_node["dist_model"].string();
      cam.use_mono_focal    = static_cast<int>(cam_node["use_mono_focal"]) != 0;
      cam_node["image_size"] >> cam.img_size;
      cam_node["intrinsics"] >> cam.v_intrinsics;
      cam_node["intrinsics_std"] >> cam.v_intrinsics_std;
      cam_node["distortion"] >> cam.v_dist;
      cam_node["distortion_std"] >> cam.v_dist_std;
      cam_node["T_cam0_2_cam"] >> cam.v_T_cam0_2_cam;

      if (cam.v_trans_std.size() != cam.v_rot_std_deg.size() || (!cam.v_trans_std.empty() && cam.v_trans_std.size() != 3))
      {
        throw std::runtime_error("incomplete uncertainties of the transformation");
      }
      if (cam.v_intrinsics.size() != 4 || cam.v_intrinsics_std.size() != 4 || cam.v_dist.empty()
          || cam.v_dist_std.size() != cam.v_dist.size() || (cam.v_T_cam0_2_cam.size() != 12 && !cam.v_T_cam0_2_cam.empty()) || cam.img_size.area() <= 0)
      {
        throw std::runtime_error("incomplete camera parameters");
      }

      for (const auto& pair_node : cam_node["pairs"])
      {
        cam.v_pairs.push_back({pair_node["image"].string(), static_cast<int>(pair_node["reference_camera"]), pair_node["median_error"].real()});
      }
      if (!cam.v_pairs.empty())
      {
        cam.pairs_med_err  = cam_node["pairs_median_error"].real();
        cam.pairs_rmse_err = cam_node["pairs_rmse"].real();
      }

      for (const auto& view_node : cam_node["views"])
      {
        ViewReport view;
        view.img_name    = view_node["image"].string();
        view.med_err     = view_node["median_error"].real();
        view.rmse_err    = view_node["rmse"].real();
        view.nb_outliers = static_cast<int>(view_node["nb_outliers"]);
        view.well_fitted = static_cast<int>(view_node["well_fitted"]) != 0;
        view_node["corner_ids"] >> view.v_ids;
        view_node["corners"] >> view.v_obs;
        view_node["reprojections"] >> view.v_proj;

        if (view.v_ids.size() != view.v_obs.size() || view.v_proj.size() != view.v_obs.size())
        {
          throw std::runtime_error("incomplete view: " + view.img_name);
        }
        cam.v_views.push_back(std::move(view));
      }
      report.v_cameras.push_back(std::move(cam));
    }

    if (report.v_cameras.empty())
    {
      throw std::runtime_error("no camera in the report");
    }
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("Failed to read the report " + _path + ": " + e.what());
  }

  return report;
}
