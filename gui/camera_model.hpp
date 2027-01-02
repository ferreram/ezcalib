#pragma once

#include <memory>
#include <opencv2/core.hpp>
#include <vector>

#include "calib_report.hpp"

// Camera rebuilt from a calibration report, with the same models as the calibration
class CameraModel
{
public:
  // Throws std::runtime_error if the distortion model is unknown
  explicit CameraModel(const CameraReport& _report);

  // Angle in degrees between the viewing ray of a pixel and the optical axis,
  // or a negative value if the distortion can not be inverted at this pixel
  double angleToAxis(const cv::Point2d& _px) const;

  // Largest angle over the image corners (negative if none of them can be undistorted)
  double maxAngle() const;

  // Image seen by a pinhole camera without distortion, whose focal is scaled
  // (a lower scale shows a larger part of the field of view)
  cv::Mat undistort(const cv::Mat& _img, double _focal_scale) const;

private:
  Camera   m_cam;
  cv::Size m_img_size;

  mutable double  m_map_scale = -1.;
  mutable cv::Mat m_map;
};
