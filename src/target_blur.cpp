#include "target_blur.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace
{

// Maximum distance (in pixels) to the edges at which the image is read
constexpr double kMaxHalfLength = 15.;
constexpr double kMinHalfLength = 2.;

constexpr double kMinEdgeLength = 4.;

// Distance (in pixels) between the samples across an edge
constexpr double kStep = 0.25;

// Minimum difference of gray level between the two sides of an edge
constexpr double kMinContrast = 20.;

double
getMedian(std::vector<double>& _v_val)
{
  std::nth_element(_v_val.begin(), _v_val.begin() + _v_val.size() / 2, _v_val.end());
  return _v_val[_v_val.size() / 2];
}

// Gray level with a bilinear interpolation. Negative outside of the image.
double
getGrayLevel(const cv::Mat& _img, const cv::Point2d& _px)
{
  const int x = static_cast<int>(std::floor(_px.x)), y = static_cast<int>(std::floor(_px.y));
  if (x < 0 || y < 0 || x + 1 >= _img.cols || y + 1 >= _img.rows)
  {
    return -1.;
  }
  const double dx = _px.x - x, dy = _px.y - y;
  return (1. - dy) * ((1. - dx) * _img.at<uchar>(y, x) + dx * _img.at<uchar>(y, x + 1))
         + dy * ((1. - dx) * _img.at<uchar>(y + 1, x) + dx * _img.at<uchar>(y + 1, x + 1));
}

// Spread of the edge that crosses the middle of the profile. Negative if it can not be measured.
double
measureProfileSpread(std::vector<double> _v_profile, const double _step)
{
  const int nb = static_cast<int>(_v_profile.size());

  // Gray levels averaged over about 1 px, only to find the ones of each side of the edge
  std::vector<double> v_smoothed(nb);
  for (int i = 0; i < nb; ++i)
  {
    const int first = std::max(0, i - 2), last = std::min(nb - 1, i + 2);
    v_smoothed[i] = std::accumulate(_v_profile.begin() + first, _v_profile.begin() + last + 1, 0.) / (last - first + 1);
  }

  if (v_smoothed[nb / 4] > v_smoothed[3 * nb / 4])
  {
    std::reverse(_v_profile.begin(), _v_profile.end());
    std::reverse(v_smoothed.begin(), v_smoothed.end());
  }

  // With a strong blur, the next edges change the gray levels at the ends of the profile: stop where it is the darkest
  // and the brightest
  const auto darkest = std::min_element(v_smoothed.begin(), v_smoothed.begin() + nb / 2 + 1);
  const auto brightest = std::max_element(v_smoothed.begin() + nb / 2, v_smoothed.end());
  const double contrast = *brightest - *darkest;
  if (contrast < kMinContrast)
  {
    return -1.;
  }

  // For an edge with a Gaussian blur, the integral of p * (1 - p) is sigma / sqrt(pi), where p goes from 0 to 1 across
  // the edge. It does not depend on the position of the edge, and it is not very sensitive to the noise.
  double integral = 0.;
  for (auto i = darkest - v_smoothed.begin(); i <= brightest - v_smoothed.begin(); ++i)
  {
    const double p = (_v_profile[i] - *darkest) / contrast;
    integral += p * (1. - p) * _step;
  }
  return std::max(0., integral * std::sqrt(CV_PI));
}

} // namespace

double
measureEdgeSpread(const cv::Mat& _gray_img, const std::vector<cv::Point2f>& _v_corners_px, const std::vector<TargetEdge>& _v_edges)
{
  CV_Assert(_gray_img.type() == CV_8U);

  std::vector<double> v_spreads[2];

  for (const auto& edge : _v_edges)
  {
    const cv::Point2d start = _v_corners_px[edge.start], end = _v_corners_px[edge.end], side = _v_corners_px[edge.side];
    if (start.x < 0. || end.x < 0. || side.x < 0.)
    {
      continue;
    }

    const cv::Point2d line = end - start;
    const double length = cv::norm(line);
    if (length < kMinEdgeLength)
    {
      continue;
    }

    // Stay away from the next edges
    const double side_dist = std::abs(line.cross(side - start)) / length;
    const double half_length = std::min(kMaxHalfLength, edge.clear_ratio * side_dist);
    if (half_length < kMinHalfLength)
    {
      continue;
    }

    const cv::Point2d normal(-line.y / length, line.x / length);
    const int nb_steps = static_cast<int>(std::ceil(2. * half_length / kStep));
    const double step = 2. * half_length / nb_steps;

    std::vector<double> v_profile_spreads;
    for (const double pos : {0.3, 0.4, 0.5, 0.6, 0.7})
    {
      std::vector<double> v_profile;
      v_profile.reserve(nb_steps + 1);
      for (int i = 0; i <= nb_steps; ++i)
      {
        v_profile.push_back(getGrayLevel(_gray_img, start + pos * line + (i * step - half_length) * normal));
      }
      if (*std::min_element(v_profile.begin(), v_profile.end()) < 0.)
      {
        continue;
      }

      const double spread = measureProfileSpread(v_profile, step);
      if (spread >= 0.)
      {
        v_profile_spreads.push_back(spread);
      }
    }

    if (v_profile_spreads.size() >= 3ul)
    {
      v_spreads[edge.direction].push_back(getMedian(v_profile_spreads));
    }
  }

  if (v_spreads[0].empty() || v_spreads[1].empty())
  {
    return -1.;
  }

  // A motion along the edges of one direction only blurs the ones of the other direction
  const double spread0 = getMedian(v_spreads[0]), spread1 = getMedian(v_spreads[1]);
  return std::sqrt(0.5 * (spread0 * spread0 + spread1 * spread1));
}

double
computeMotionBlur(const double _spread, const double _ref_spread)
{
  // The variance of a linear motion is length^2 / 12, and it is shared between the two directions of the edges
  return std::sqrt(24. * std::max(0., _spread * _spread - _ref_spread * _ref_spread));
}
