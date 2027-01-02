#pragma once

#include "base_detector.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include <apriltags/TagDetector.h>
#include <apriltags/Tag36h11.h>

class AprilTagCalibDetector : public CalibDetector
{
public:
  AprilTagCalibDetector(const int _nb_rows, 
                        const int _nb_cols,
                        const double _tag_size,
                        const double _tag_space,
                        const bool _debug_display,
                        const bool _adaptive_subpix_window = true,
                        const double _subpix_window_ratio = kDefaultSubpixWindowRatio)
    : CalibDetector(_debug_display)
    , m_detector(AprilTags::tagCodes36h11)
    , m_nb_rows(_nb_rows)
    , m_nb_cols(_nb_cols)
    , m_nb_tags(_nb_rows*_nb_cols)
    , m_tag_size(_tag_size)
    , m_tag_space(_tag_space)
    , m_adaptive_subpix_window(_adaptive_subpix_window)
    , m_subpix_window_ratio(_subpix_window_ratio)
  {
    assert(m_nb_rows > 0 && m_nb_cols > 0);
    assert(m_tag_size > 0. && m_tag_space > 0.);

    if (!(m_subpix_window_ratio > 0. && m_subpix_window_ratio <= 1.))
    {
      throw std::runtime_error("subpix_window_ratio must be in ]0, 1], but is: " + std::to_string(m_subpix_window_ratio));
    }

    setupCalibTarget();
  }

  bool 
  detectTarget(const cv::Mat& _img, std::vector<cv::Point2f>& _v_corners_pts)
  {
    const std::vector<AprilTags::TagDetection> vdet = m_detector.extractTags(_img);

    std::vector<cv::Point2f> vcorners(4*m_nb_tags, cv::Point2f(-1.f,-1.f));

    for (const auto& det : vdet)
    {
      // Filter non existing tags
      if (det.id >= m_nb_tags)
      {
        continue;
      }

      std::vector<cv::Point2f> vraw_corners;
      vraw_corners.reserve(4ul);
      for (size_t i=0ul; i < 4ul; ++i)
      {
        vraw_corners.push_back(cv::Point2f(det.p[i].first,det.p[i].second));
      }

      static const cv::TermCriteria TERM_CRIT(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, 0.05);

      for (size_t i=0ul; i < 4ul; ++i)
      {
        const int half_window = m_adaptive_subpix_window ? computeHalfWindow(vraw_corners, i) : kMaxHalfWindow;

        std::vector<cv::Point2f> vcorner(1, vraw_corners[i]);
        cv::cornerSubPix(_img, vcorner, cv::Size(half_window,half_window), cv::Size(-1,-1), TERM_CRIT);

        vcorners[det.id*4ul+i] = vcorner[0];
      }
    }

    static const size_t success_threshold = (m_nb_tags / 2) - 1;

    if (m_debug_display)
    {
      debugDisplay(_img, vdet, vdet.size() > success_threshold);
    }

    _v_corners_pts.swap(vcorners);

    return vdet.size() > success_threshold;
  }

  const std::vector<Eigen::Vector3d>& 
  getTargetCoords() const
  {
    return m_vtgt_coords;
  }

  // Outer edges of the tags
  std::vector<TargetEdge>
  getTargetEdges() const
  {
    // Stay within the black border of the tag and the space between the tags
    const double clear_ratio = 0.8 * std::min(kTagBorder, m_tag_space);

    std::vector<TargetEdge> v_edges;
    v_edges.reserve(4*m_nb_tags);
    for (int tag = 0; tag < m_nb_tags; ++tag)
    {
      for (int i = 0; i < 4; ++i)
      {
        v_edges.push_back({4*tag + i, 4*tag + (i+1) % 4, 4*tag + (i+3) % 4, i % 2, clear_ratio});
      }
    }
    return v_edges;
  }

  void
  displayInfo() const
  {
    std::cout << "\n====================================\n";
    std::cout << "\tProvided Calibration Target:\n";
    std::cout << "\n- Target type: AprilGrid";
    std::cout << "\n- Number of rows: " << m_nb_rows;
    std::cout << "\n- Number of cols: " << m_nb_cols;
    std::cout << "\n- Size of a tag: " << m_tag_size << " m";
    std::cout << "\n- Space ratio between tags: " << m_tag_space << " (i.e. spacing of: " << m_tag_size * m_tag_space << " m)";
    if (m_adaptive_subpix_window)
      std::cout << "\n- Corner refinement window: adaptive (ratio: " << m_subpix_window_ratio << ")\n";
    else
      std::cout << "\n- Corner refinement window: fixed\n";
    std::cout << "\n====================================\n";
  }

  // Default ratio between the half-size of the adaptive window and the distance to the closest detail of the grid.
  // Above 0.7, the window includes other details of the grid and the corners get shifted.
  static constexpr double kDefaultSubpixWindowRatio = 0.6;

private:
  // Half-size (in pixels) of the corner refinement window
  static constexpr int kMinHalfWindow = 2;
  static constexpr int kMaxHalfWindow = 5;

  // Width of the black border of the tags, relative to the tag size (2 bits out of 10)
  static constexpr double kTagBorder = 0.2;

  // Largest window around the corner that stays away from the code of the tag and from the next corners
  int
  computeHalfWindow(const std::vector<cv::Point2f>& _v_tag_corners, const size_t _id) const
  {
    const cv::Point2d edge1 = _v_tag_corners[(_id+1ul) % 4ul] - _v_tag_corners[_id];
    const cv::Point2d edge2 = _v_tag_corners[(_id+3ul) % 4ul] - _v_tag_corners[_id];

    // Width of the tag at this corner. It is smaller than its edges if the tag is skewed
    const double max_edge = std::max(cv::norm(edge1), cv::norm(edge2));
    const double tag_width = max_edge > 0. ? std::abs(edge1.cross(edge2)) / max_edge : 0.;

    const double detail_dist = std::min(kTagBorder, m_tag_space) * tag_width;
    const int half_window = static_cast<int>(std::lround(m_subpix_window_ratio * detail_dist));

    return std::max(kMinHalfWindow, std::min(kMaxHalfWindow, half_window));
  }

  void 
  setupCalibTarget()
  {
    m_vtgt_coords.reserve(4*m_nb_tags);

    const double tag_spacing = m_tag_size * m_tag_space;
    const double tags_offset = m_tag_size + tag_spacing;

    // Following the corners ordering of AprilTag Lib 
    // (start at bottom-left and then go counter clock-wise till top-left)
    const Eigen::Vector3d corner1(0., 0., 1.);
    const Eigen::Vector3d corner2(m_tag_size, 0., 1.);
    const Eigen::Vector3d corner3(m_tag_size, -m_tag_size, 1.);
    const Eigen::Vector3d corner4(0., -m_tag_size, 1.);

    for (int r = 0; r < m_nb_rows; ++r)
    {
      for (int c = 0; c < m_nb_cols; ++c)
      {
        const Eigen::Vector3d corners_offset(c*tags_offset,-r*tags_offset,0.);
        m_vtgt_coords.push_back(corner1 + corners_offset);
        m_vtgt_coords.push_back(corner2 + corners_offset);
        m_vtgt_coords.push_back(corner3 + corners_offset);
        m_vtgt_coords.push_back(corner4 + corners_offset);
      }
    }
  }

  void 
  debugDisplay(const cv::Mat &_img, 
                    const std::vector<AprilTags::TagDetection> &_vdet, 
                    const bool _success) const
  {
    cv::Mat img_2_draw;
    if (_img.channels() > 1)
    {
      img_2_draw = _img;
    }
    else
    {
      cv::cvtColor(_img, img_2_draw, cv::COLOR_GRAY2BGR);
    }
    
    if (!_success)
    {
      cv::putText(img_2_draw, 
                  "Fail to detect enough tags!", 
                  cv::Point2f(50.f,50.f), 
                  cv::FONT_HERSHEY_SIMPLEX, 
                  1, 
                  cv::Scalar(0,0,255), 
                  3); 
    }
    
    for (const auto& det : _vdet)
    {
      cv::putText(img_2_draw, 
                  std::to_string(det.id), 
                  cv::Point2f(det.cxy.first,det.cxy.second), 
                  cv::FONT_HERSHEY_SIMPLEX, 
                  1, 
                  cv::Scalar(0,0,255), 
                  3);
      
      static std::vector<cv::Scalar> vcols;
      if (vcols.empty())
      {
        vcols.push_back(cv::Scalar(255,0,0));
        vcols.push_back(cv::Scalar(0,255,0));
        vcols.push_back(cv::Scalar(0,0,255));
        vcols.push_back(cv::Scalar(128,32,255));
      }

      for (size_t i=0ul; i < 4ul; ++i)
      {
        cv::circle(img_2_draw, cv::Point2f(det.p[i].first,det.p[i].second), 5, vcols[i], -1);
      }
    }

    cv::imshow(m_debug_win_name, img_2_draw);
    cv::waitKey(500);
  }

  AprilTags::TagDetector m_detector;

  int m_nb_rows = 0;
  int m_nb_cols = 0;
  int m_nb_tags = 0;

  const double m_tag_size = 0.; // Size of a tag
  const double m_tag_space = 0.; // Ratio of space between two tags (tag_space = tag_size / space_size)

  const bool m_adaptive_subpix_window = true;
  const double m_subpix_window_ratio = kDefaultSubpixWindowRatio;

  std::vector<Eigen::Vector3d> m_vtgt_coords;
};