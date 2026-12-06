#include "rotation_init.hpp"

#include <ceres/ceres.h>
#include <ceres/dynamic_numeric_diff_cost_function.h>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace spr_calib {
namespace {

Eigen::Quaterniond rotationExp(const Eigen::Vector3d& angle) {
  const double norm = angle.norm();
  if (norm < 1e-12) {
    return Eigen::Quaterniond(1.0, angle.x() * 0.5, angle.y() * 0.5,
                              angle.z() * 0.5).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(norm, angle / norm));
}

Eigen::Vector3d rotationLog(Eigen::Quaterniond q) {
  q.normalize();
  if (q.w() < 0.0) q.coeffs() *= -1.0;
  const double norm = q.vec().norm();
  if (norm < 1e-12) return 2.0 * q.vec();
  return (2.0 * std::atan2(norm, q.w()) / norm) * q.vec();
}

// Integrate body angular rates: the result maps I(t1) into I(t0).
Eigen::Quaterniond integrateGyro(const JointData& data, double t0, double t1,
                                const Eigen::Vector3d& bias) {
  if (t1 <= t0) throw std::runtime_error("Non-positive IMU integration interval");
  const int steps = std::max(1, static_cast<int>(std::ceil((t1 - t0) / 0.005)));
  const double dt = (t1 - t0) / steps;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  for (int k = 0; k < steps; ++k) {
    const double start = t0 + k * dt;
    const Eigen::Vector3d w =
      0.5 * (interpolateImu(data, start).angular_velocity +
             interpolateImu(data, start + dt).angular_velocity) - bias;
    q = (q * rotationExp(w * dt)).normalized();
  }
  return q;
}

struct RotationPair {
  double t0;
  double t1;
  Eigen::Quaterniond camera_delta;
};

// Quaternion matrices below use [w,x,y,z], independently of Eigen storage.
Eigen::Matrix4d leftQuaternion(const Eigen::Quaterniond& q) {
  Eigen::Matrix4d m;
  m << q.w(), -q.x(), -q.y(), -q.z(),
       q.x(), q.w(), -q.z(), q.y(),
       q.y(), q.z(), q.w(), -q.x(),
       q.z(), -q.y(), q.x(), q.w();
  return m;
}

Eigen::Matrix4d rightQuaternion(const Eigen::Quaterniond& q) {
  Eigen::Matrix4d m;
  m << q.w(), -q.x(), -q.y(), -q.z(),
       q.x(), q.w(), q.z(), -q.y(),
       q.y(), -q.z(), q.w(), q.x(),
       q.z(), q.y(), -q.x(), q.w();
  return m;
}

Eigen::Quaterniond solveRotation(const JointData& data,
                                 const std::vector<RotationPair>& pairs,
                                 double offset) {
  Eigen::Matrix4d normal = Eigen::Matrix4d::Zero();
  for (const auto& pair : pairs) {
    auto a = integrateGyro(data, pair.t0 + offset, pair.t1 + offset,
                           Eigen::Vector3d::Zero());
    auto b = pair.camera_delta;
    if (a.w() < 0.0) a.coeffs() *= -1.0;
    if (b.w() < 0.0) b.coeffs() *= -1.0;
    const Eigen::Matrix4d error = leftQuaternion(a) - rightQuaternion(b);
    normal += error.transpose() * error;
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigen(normal);
  if (eigen.info() != Eigen::Success) {
    throw std::runtime_error("Rotation initialization eigensolver failed");
  }
  const Eigen::Vector4d q = eigen.eigenvectors().col(0);
  return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
}

struct RotationResidual {
  const JointData* data;
  RotationPair pair;

  bool operator()(double const* const* parameters, double* residuals) const {
    try {
      const Eigen::Quaterniond q =
        Eigen::Map<const Eigen::Quaterniond>(parameters[0]).normalized();
      const Eigen::Vector3d bias = Eigen::Map<const Eigen::Vector3d>(parameters[1]);
      const double offset = parameters[2][0];
      const Eigen::Quaterniond a = integrateGyro(*data, pair.t0 + offset,
                                                pair.t1 + offset, bias);
      Eigen::Map<Eigen::Vector3d> result(residuals);
      result = rotationLog(a.conjugate() * q * pair.camera_delta * q.conjugate());
      return result.allFinite();
    } catch (const std::exception&) {
      return false;
    }
  }
};

}  // namespace

RotationInitialization initializeRotation(const JointData& data,
                                          double max_time_offset_s) {
  if (!std::isfinite(max_time_offset_s) || max_time_offset_s <= 0.0 ||
      data.observations.size() < 8 || data.imu.size() < 3) {
    throw std::runtime_error("Rotation initialization requires >=8 frames, IMU, and positive time bound");
  }
  std::vector<RotationPair> pairs;
  Eigen::Matrix3d excitation = Eigen::Matrix3d::Zero();
  double total_rotation = 0.0;
  // Bounded sampling keeps the initial offset search independent of bag length.
  const std::size_t stride = std::max<std::size_t>(1, data.observations.size() / 120);
  for (std::size_t i = 0; i + 1 < data.observations.size(); i += stride) {
    const auto& first = data.observations[i];
    // Sampling fewer starts must not lengthen integration intervals on long bags.
    std::size_t next = i + 1;
    while (next + 1 < data.observations.size() &&
           data.observations[next].t - first.t < 0.1) ++next;
    const auto& second = data.observations[next];
    if (first.t - max_time_offset_s <= data.imu.front().t + 1e-4 ||
        second.t + max_time_offset_s >= data.imu.back().t - 1e-4 ||
        second.t - first.t > 0.5 || second.t - first.t < 0.01) continue;
    RotationPair pair{first.t, second.t,
      (first.q_W_C.conjugate() * second.q_W_C).normalized()};
    const Eigen::Vector3d angle = rotationLog(pair.camera_delta);
    excitation += angle * angle.transpose();
    total_rotation += angle.norm();
    pairs.push_back(pair);
  }
  if (pairs.size() < 6) {
    throw std::runtime_error("Too few image/IMU intervals with complete time-offset margin");
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(excitation);
  const auto values = eigen.eigenvalues();
  const double ratio = values[2] > 1e-12 ? values[1] / values[2] : 0.0;
  if (total_rotation < 0.5 || ratio < 0.02) {
    throw std::runtime_error("Insufficient multi-axis rotation: rotate the rigid camera/IMU around different axes");
  }

  RotationInitialization result;
  result.excitation_ratio = ratio;
  double best_cost = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= 40; ++k) {
    const double offset = -max_time_offset_s + 2.0 * max_time_offset_s * k / 40.0;
    const Eigen::Quaterniond q = solveRotation(data, pairs, offset);
    double cost = 0.0;
    for (const auto& pair : pairs) {
      const auto a = integrateGyro(data, pair.t0 + offset, pair.t1 + offset,
                                   Eigen::Vector3d::Zero());
      cost += rotationLog(a.conjugate() * q * pair.camera_delta * q.conjugate()).squaredNorm();
    }
    if (cost < best_cost) {
      best_cost = cost;
      result.q_I_C = q;
      result.time_offset_s = offset;
    }
  }

  ceres::Problem problem;
  for (const auto& pair : pairs) {
    auto* cost = new ceres::DynamicNumericDiffCostFunction<RotationResidual, ceres::CENTRAL>(
      new RotationResidual{&data, pair});
    cost->AddParameterBlock(4);
    cost->AddParameterBlock(3);
    cost->AddParameterBlock(1);
    cost->SetNumResiduals(3);
    problem.AddResidualBlock(cost, new ceres::HuberLoss(0.03),
      std::vector<double*>{result.q_I_C.coeffs().data(), result.gyro_bias.data(),
                            &result.time_offset_s});
  }
  problem.SetManifold(result.q_I_C.coeffs().data(), new ceres::EigenQuaternionManifold);
  problem.SetParameterLowerBound(&result.time_offset_s, 0, -max_time_offset_s);
  problem.SetParameterUpperBound(&result.time_offset_s, 0, max_time_offset_s);
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  options.max_num_iterations = 60;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable() || !result.gyro_bias.allFinite()) {
    throw std::runtime_error("Rotation/time initialization failed: " + summary.BriefReport());
  }
  double sum = 0.0;
  for (const auto& pair : pairs) {
    const auto a = integrateGyro(data, pair.t0 + result.time_offset_s,
                                pair.t1 + result.time_offset_s, result.gyro_bias);
    sum += rotationLog(a.conjugate() * result.q_I_C * pair.camera_delta *
                        result.q_I_C.conjugate()).squaredNorm();
  }
  result.rotation_rms_rad = std::sqrt(sum / pairs.size());
  return result;
}

}  // namespace spr_calib
