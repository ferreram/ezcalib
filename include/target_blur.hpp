#pragma once

#include <vector>

#include <opencv2/core.hpp>

// Straight edge of the target between two of its corners, with a dark and a bright side
struct TargetEdge
{
  int start = 0, end = 0; // Corners (ids in the target coordinates)
  int side = 0;           // Neighbor of the start corner, along the edges of the other direction
  int direction = 0;      // 0 or 1, as the edges of the target have two directions
  double clear_ratio = 0.; // Distance to the closest other edge on each side, relative to the distance of the side corner
};

// Spread (standard deviation, in pixels) of the edges of the target in the image: it includes the blur of the lens, of
// the focus and of the motion. Unlike the usual scores on the whole image (e.g. the variance of its Laplacian), it does
// not depend on the background, the contrast, or the size of the target. Corners with negative coordinates are ignored.
// Returns a negative value if it can not be measured.
double measureEdgeSpread(const cv::Mat& _gray_img, const std::vector<cv::Point2f>& _v_corners_px, const std::vector<TargetEdge>& _v_edges);

// Length (in pixels) of the linear motion that increases the spread of the edges from _ref_spread to _spread
double computeMotionBlur(const double _spread, const double _ref_spread);
