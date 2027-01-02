#pragma once

#include <memory>
#include <vector>

#include <ceres/ceres.h>

#include <sophus/se3.hpp>

/*
    Reprojection error in a camera of a rig, where the pose of the target is T_cam0_2_cam * T_world_2_cam0.

    Wraps the cost function of a single camera, whose parameters are: focal, principal point, distortion, T_world_2_cam.
    The parameters are: focal, principal point, distortion, T_cam0_2_cam, T_world_2_cam0.
*/
class RigReprojCost : public ceres::CostFunction
{
public:
  // Takes the ownership of the cost function
  explicit RigReprojCost(ceres::CostFunction* _pcam_cost)
    : m_pcam_cost(_pcam_cost)
    , m_compose_cost(new ComposePoses_Kernel())
  {
    set_num_residuals(m_pcam_cost->num_residuals());
    *mutable_parameter_block_sizes() = m_pcam_cost->parameter_block_sizes();
    mutable_parameter_block_sizes()->push_back(7);
  }

  bool Evaluate(double const* const* _params, double* _res, double** _jacs) const override
  {
    const double* poses[2] = {_params[3], _params[4]};
    double T_world_2_cam[7];

    if (_jacs == nullptr || (_jacs[3] == nullptr && _jacs[4] == nullptr))
    {
      m_compose_cost.Evaluate(poses, T_world_2_cam, nullptr);
      const double* params[4] = {_params[0], _params[1], _params[2], T_world_2_cam};
      double* jacs[4] = {nullptr, nullptr, nullptr, nullptr};
      if (_jacs != nullptr)
      {
        std::copy(_jacs, _jacs + 3, jacs);
      }
      return m_pcam_cost->Evaluate(params, _res, _jacs != nullptr ? jacs : nullptr);
    }

    using Matrix7 = Eigen::Matrix<double,7,7,Eigen::RowMajor>;
    using Matrix27 = Eigen::Matrix<double,2,7,Eigen::RowMajor>;

    Matrix7 d_T_cam0_2_cam, d_T_world_2_cam0;
    double* compose_jacs[2] = {d_T_cam0_2_cam.data(), d_T_world_2_cam0.data()};
    m_compose_cost.Evaluate(poses, T_world_2_cam, compose_jacs);

    Matrix27 d_res;
    const double* params[4] = {_params[0], _params[1], _params[2], T_world_2_cam};
    double* jacs[4] = {_jacs[0], _jacs[1], _jacs[2], d_res.data()};
    if (!m_pcam_cost->Evaluate(params, _res, jacs))
    {
      return false;
    }

    if (_jacs[3] != nullptr)
    {
      Eigen::Map<Matrix27> jac(_jacs[3]);
      jac.noalias() = d_res * d_T_cam0_2_cam;
    }
    if (_jacs[4] != nullptr)
    {
      Eigen::Map<Matrix27> jac(_jacs[4]);
      jac.noalias() = d_res * d_T_world_2_cam0;
    }
    return true;
  }

private:
  struct ComposePoses_Kernel
  {
    template <typename T>
    bool operator()(const T* const _T_1, const T* const _T_2, T* _T_res) const
    {
      Eigen::Map<const Sophus::SE3<T>> T_1(_T_1), T_2(_T_2);
      Eigen::Map<Sophus::SE3<T>> T_res(_T_res);
      T_res = T_1 * T_2;
      return true;
    }
  };

  std::unique_ptr<ceres::CostFunction> m_pcam_cost;
  ceres::AutoDiffCostFunction<ComposePoses_Kernel, 7, 7, 7> m_compose_cost;
};
