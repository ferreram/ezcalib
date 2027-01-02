#include "camera_model.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace
{

Camera
makeCamera(const CameraReport& _report)
{
  // Checked here because Camera exits the program on unknown models
  const std::vector<std::pair<std::string, size_t>> kModels
      = {{"rad1", 1}, {"rad2", 2}, {"rad3", 3}, {"radtan4", 4}, {"radtan5", 5}, {"radtan8", 8}, {"kannalabrandt", 4}};
  if (std::find(kModels.begin(), kModels.end(), std::make_pair(_report.dist_model, _report.v_dist.size()))
      == kModels.end())
  {
    throw std::runtime_error("Unexpected distortion model in the report: " + _report.dist_model);
  }

  // The folder and the prior are only used by the calibration
  Camera cam(".", _report.use_mono_focal, _report.dist_model, 90.);

  const auto& v_K     = _report.v_intrinsics;
  cam.m_pcalib_params = std::make_unique<IntrinsicsParam>(
      _report.img_size.width, _report.img_size.height, v_K[0], v_K[1], v_K[2], v_K[3]);
  cam.m_pdist_params->resetParameters(_report.v_dist);
  return cam;
}

}  // namespace

CameraModel::CameraModel(const CameraReport& _report)
    : m_cam(makeCamera(_report))
    , m_img_size(_report.img_size)
{
}

double
CameraModel::angleToAxis(const cv::Point2d& _px) const
{
  const Eigen::Vector2d dist_pt = m_cam.m_pcalib_params->projImageToCam(_px.x, _px.y).head<2>();
  const Eigen::Vector2d pt      = m_cam.m_pdist_params->undistortCamPoint(dist_pt);
  if (!((m_cam.m_pdist_params->distortCamPoint(pt) - dist_pt).norm() < 1e-6))
  {
    return -1.;
  }
  return std::atan(pt.norm()) * 180. / M_PI;
}

double
CameraModel::maxAngle() const
{
  const double w = m_img_size.width - 1., h = m_img_size.height - 1.;
  double       angle = -1.;
  for (const auto& px : {cv::Point2d(0., 0.), cv::Point2d(w, 0.), cv::Point2d(0., h), cv::Point2d(w, h)})
  {
    angle = std::max(angle, angleToAxis(px));
  }
  return angle;
}

cv::Mat
CameraModel::undistort(const cv::Mat& _img, const double _focal_scale) const
{
  if (_focal_scale != m_map_scale)
  {
    const auto&  K  = *m_cam.m_pcalib_params;
    const double fx = K.m_fx * _focal_scale, fy = K.m_fy * _focal_scale;

    // The polynomial models fold back far from the center, where they would show the image a second time:
    // find the radius up to which the distorted radius increases
    const double max_radius   = std::hypot(std::max(K.m_cx, m_img_size.width - K.m_cx) / fx,
                                         std::max(K.m_cy, m_img_size.height - K.m_cy) / fy);
    const int    kNbSteps     = 1000;
    double       valid_radius = 0., prev_dist_radius = 0.;
    for (int i = 1; i <= kNbSteps; ++i)
    {
      const double radius      = max_radius * i / kNbSteps;
      const double dist_radius = m_cam.m_pdist_params->distortCamPoint(radius, 0.).norm();
      if (!(dist_radius > prev_dist_radius))
      {
        break;
      }
      valid_radius     = radius;
      prev_dist_radius = dist_radius;
    }

    m_map.create(m_img_size, CV_32FC2);
    for (int v = 0; v < m_map.rows; ++v)
    {
      for (int u = 0; u < m_map.cols; ++u)
      {
        const Eigen::Vector2d pt((u - K.m_cx) / fx, (v - K.m_cy) / fy);
        cv::Vec2f&            src = m_map.at<cv::Vec2f>(v, u);
        if (pt.norm() > valid_radius)
        {
          src = cv::Vec2f(-10.f, -10.f);
          continue;
        }
        const Eigen::Vector2d px = K.projCamToImage(m_cam.m_pdist_params->distortCamPoint(pt));
        src                      = cv::Vec2f(static_cast<float>(px[0]), static_cast<float>(px[1]));
      }
    }
    m_map_scale = _focal_scale;
  }

  cv::Mat undistorted;
  cv::remap(_img, undistorted, m_map, cv::noArray(), cv::INTER_LINEAR, cv::BORDER_CONSTANT);
  return undistorted;
}
