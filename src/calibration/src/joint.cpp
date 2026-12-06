#include "joint_optimizer.hpp"

#include <ceres/ceres.h>
#include <ceres/covariance.h>
#include <ceres/dynamic_numeric_diff_cost_function.h>
#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace spr_calib {
namespace {

constexpr double kGravity = 9.80665;

Eigen::Quaterniond rotationExp(const Eigen::Vector3d& angle) {
  const double norm = angle.norm();
  if (norm < 1e-12) {
    return Eigen::Quaterniond(1.0, 0.5 * angle.x(), 0.5 * angle.y(),
                              0.5 * angle.z()).normalized();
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

struct State {
  Eigen::Quaterniond q_W_I = Eigen::Quaterniond::Identity();
  Eigen::Vector3d p_W_I = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_W_I = Eigen::Vector3d::Zero();
};

// Integration uses specific force, not gravity-compensated acceleration.
// Each sample is in FLU; q_W_I maps its body components into checkerboard W.
State integrate(const JointData& data, State state, double t0, double t1,
                const Eigen::Vector3d& gyro_bias, const Eigen::Vector3d& accel_bias,
                const Eigen::Vector3d& gravity, double max_step) {
  if (t1 <= t0 || t0 < data.imu.front().t || t1 > data.imu.back().t) {
    throw std::runtime_error("IMU interval outside measured support; extrapolation is forbidden");
  }
  const int count = std::max(1, static_cast<int>(std::ceil((t1 - t0) / max_step)));
  const double dt = (t1 - t0) / count;
  for (int k = 0; k < count; ++k) {
    const double start = t0 + k * dt;
    const auto first = interpolateImu(data, start);
    const auto second = interpolateImu(data, start + dt);
    const Eigen::Vector3d omega =
      0.5 * (first.angular_velocity + second.angular_velocity) - gyro_bias;
    const Eigen::Quaterniond next_q =
      (state.q_W_I * rotationExp(omega * dt)).normalized();
    const Eigen::Vector3d acceleration =
      0.5 * (state.q_W_I * (first.specific_force - accel_bias) +
             next_q * (second.specific_force - accel_bias)) + gravity;
    state.p_W_I += state.v_W_I * dt + 0.5 * acceleration * dt * dt;
    state.v_W_I += acceleration * dt;
    state.q_W_I = next_q;
  }
  return state;
}

std::vector<std::size_t> usableObservations(const JointData& data, double margin) {
  std::vector<std::size_t> indices;
  if (data.imu.size() < 3) throw std::runtime_error("Insufficient IMU data");
  for (std::size_t i = 0; i < data.observations.size(); ++i) {
    const double t = data.observations[i].t;
    if (t - margin > data.imu.front().t + 1e-4 &&
        t + margin < data.imu.back().t - 1e-4) indices.push_back(i);
  }
  if (indices.size() < 8) {
    throw std::runtime_error("Need >=8 checkerboard observations inside measured IMU support");
  }
  return indices;
}

std::vector<State> visualStates(const JointData& data,
                                const std::vector<std::size_t>& indices,
                                const JointParameters& parameters) {
  std::vector<State> states(indices.size());
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const auto& observation = data.observations[indices[i]];
    states[i].q_W_I = (observation.q_W_C * parameters.q_I_C.conjugate()).normalized();
    states[i].p_W_I = observation.p_W_C - states[i].q_W_I * parameters.p_I_C;
  }
  for (std::size_t i = 0; i < states.size(); ++i) {
    const std::size_t a = i == 0 ? 0 : i - 1;
    const std::size_t b = i + 1 == states.size() ? i : i + 1;
    const double dt = data.observations[indices[b]].t - data.observations[indices[a]].t;
    if (dt <= 0.0) throw std::runtime_error("Visual timestamps must be strictly increasing");
    states[i].v_W_I = (states[b].p_W_I - states[a].p_W_I) / dt;
  }
  return states;
}

// The fixed board defines W, removing the global position and attitude gauge.
// T_W_C = T_W_I * T_I_C; project W points into C0, then apply T_C1_C0.
std::vector<double> reprojectionResiduals(const JointData& data,
                                         const BoardObservation& observation,
                                         const State& state,
                                         const JointParameters& parameters) {
  const auto object_points = makeObjectPoints(data.stereo.board.cols,
    data.stereo.board.rows, data.stereo.board.square_m);
  const Eigen::Quaterniond q_W_C = (state.q_W_I * parameters.q_I_C).normalized();
  const Eigen::Vector3d p_W_C = state.p_W_I + state.q_W_I * parameters.p_I_C;
  std::vector<double> errors;
  errors.reserve(object_points.size() * 4);
  for (std::size_t camera = 0; camera < 2; ++camera) {
    const auto& model = data.stereo.cameras[camera];
    if (observation.corners[camera].size() != object_points.size()) {
      throw std::runtime_error("Checkerboard corner count does not match board configuration");
    }
    std::vector<cv::Point3d> camera_points;
    camera_points.reserve(object_points.size());
    for (const auto& point : object_points) {
      Eigen::Vector3d p = q_W_C.conjugate() *
        (Eigen::Vector3d(point.x, point.y, point.z) - p_W_C);
      if (camera == 1) p = data.stereo.T_c1_c0 * p;
      if (p.z() <= 1e-6 || !p.allFinite()) {
        throw std::runtime_error("A projected checkerboard point is behind the camera");
      }
      camera_points.emplace_back(p.x(), p.y(), p.z());
    }
    std::vector<cv::Point2d> pixels;
    cv::projectPoints(camera_points, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0),
                      model.K, model.distortion, pixels);
    for (std::size_t k = 0; k < pixels.size(); ++k) {
      errors.push_back(pixels[k].x - observation.corners[camera][k].x);
      errors.push_back(pixels[k].y - observation.corners[camera][k].y);
    }
  }
  return errors;
}

struct VisualResidual {
  const JointData* data;
  const BoardObservation* observation;
  double scale;

  bool operator()(double const* const* blocks, double* residuals) const {
    try {
      State state;
      state.q_W_I = Eigen::Map<const Eigen::Quaterniond>(blocks[0]).normalized();
      state.p_W_I = Eigen::Map<const Eigen::Vector3d>(blocks[1]);
      JointParameters parameters;
      parameters.q_I_C = Eigen::Map<const Eigen::Quaterniond>(blocks[2]).normalized();
      parameters.p_I_C = Eigen::Map<const Eigen::Vector3d>(blocks[3]);
      const auto errors = reprojectionResiduals(*data, *observation, state, parameters);
      for (std::size_t k = 0; k < errors.size(); ++k) residuals[k] = errors[k] / scale;
      return true;
    } catch (const std::exception&) {
      return false;
    }
  }
};

struct InertialResidual {
  const JointData* data;
  double t0;
  double t1;
  JointOptions options;

  bool operator()(double const* const* blocks, double* residuals) const {
    try {
      State first;
      first.q_W_I = Eigen::Map<const Eigen::Quaterniond>(blocks[0]).normalized();
      first.p_W_I = Eigen::Map<const Eigen::Vector3d>(blocks[1]);
      first.v_W_I = Eigen::Map<const Eigen::Vector3d>(blocks[2]);
      const Eigen::Quaterniond next_q =
        Eigen::Map<const Eigen::Quaterniond>(blocks[3]).normalized();
      const Eigen::Vector3d next_p = Eigen::Map<const Eigen::Vector3d>(blocks[4]);
      const Eigen::Vector3d next_v = Eigen::Map<const Eigen::Vector3d>(blocks[5]);
      const double offset = blocks[6][0];
      const State prediction = integrate(*data, first, t0 + offset, t1 + offset,
        Eigen::Map<const Eigen::Vector3d>(blocks[7]),
        Eigen::Map<const Eigen::Vector3d>(blocks[8]),
        Eigen::Map<const Eigen::Vector3d>(blocks[9]), options.max_integration_step_s);
      Eigen::Map<Eigen::Vector3d> rotation_error(residuals);
      Eigen::Map<Eigen::Vector3d> velocity_error(residuals + 3);
      Eigen::Map<Eigen::Vector3d> position_error(residuals + 6);
      rotation_error = rotationLog(prediction.q_W_I.conjugate() * next_q) /
        options.rotation_scale_rad;
      velocity_error = (next_v - prediction.v_W_I) / options.velocity_scale_m_s;
      position_error = (next_p - prediction.p_W_I) / options.position_scale_m;
      return rotation_error.allFinite() && velocity_error.allFinite() && position_error.allFinite();
    } catch (const std::exception&) {
      return false;
    }
  }
};

struct GravityMagnitudeResidual {
  template <typename T>
  bool operator()(const T* const gravity, T* residual) const {
    using std::sqrt;
    // Gravity magnitude is a physical constraint; its direction is estimated.
    residual[0] = (sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] +
                        gravity[2] * gravity[2]) - T(kGravity)) / T(0.01);
    return true;
  }
};

JointMetrics metrics(const JointData& data, const std::vector<std::size_t>& indices,
                     const std::vector<State>& states, const JointParameters& parameters,
                     double max_step) {
  JointMetrics result;
  double pixel_squared = 0.0;
  std::size_t point_count = 0;
  double gyro_squared = 0.0;
  double accel_squared = 0.0;
  double position_squared = 0.0;
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const auto errors = reprojectionResiduals(data, data.observations[indices[i]],
                                              states[i], parameters);
    for (const double error : errors) pixel_squared += error * error;
    point_count += errors.size() / 2;
    if (i == 0) continue;
    const double t0 = data.observations[indices[i - 1]].t + parameters.time_offset_s;
    const double t1 = data.observations[indices[i]].t + parameters.time_offset_s;
    const State prediction = integrate(data, states[i - 1], t0, t1,
      parameters.gyro_bias, parameters.accel_bias, parameters.gravity_W, max_step);
    const double dt = t1 - t0;
    gyro_squared += rotationLog(prediction.q_W_I.conjugate() * states[i].q_W_I).squaredNorm() /
      (dt * dt);
    accel_squared += (states[i].v_W_I - prediction.v_W_I).squaredNorm() / (dt * dt);
    position_squared += (states[i].p_W_I - prediction.p_W_I).squaredNorm();
    ++result.intervals;
  }
  result.reprojection_rms_px = std::sqrt(pixel_squared / point_count);
  if (result.intervals > 0) {
    result.gyro_rms_rad_s = std::sqrt(gyro_squared / result.intervals);
    result.accel_rms_m_s2 = std::sqrt(accel_squared / result.intervals);
    result.position_rms_m = std::sqrt(position_squared / result.intervals);
  }
  return result;
}

bool computeCovariance(ceres::Problem& problem, JointResult& result) {
  ceres::Covariance::Options options;
  options.algorithm_type = ceres::SPARSE_QR;
  ceres::Covariance covariance(options);
  const std::vector<const double*> blocks{
    result.parameters.q_I_C.coeffs().data(), result.parameters.p_I_C.data(),
    &result.parameters.time_offset_s};
  if (!covariance.Compute(blocks, &problem)) return false;
  Eigen::Matrix<double, 7, 7, Eigen::RowMajor> matrix;
  if (!covariance.GetCovarianceMatrixInTangentSpace(blocks, matrix.data()) ||
      !matrix.allFinite() || (matrix.diagonal().array() <= 0.0).any()) return false;
  // Ceres QuaternionManifold uses half-angle increments. Report physical radians.
  Eigen::Matrix<double, 7, 1> scale;
  scale << 2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 1.0;
  result.covariance = scale.asDiagonal() * matrix * scale.asDiagonal();
  return true;
}

void checkOptions(const JointOptions& options) {
  for (double value : {options.max_time_offset_s, options.max_integration_step_s,
       options.pixel_scale_px, options.rotation_scale_rad, options.velocity_scale_m_s,
       options.position_scale_m}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::runtime_error("All solver bounds, integration steps, and numerical scales must be positive");
    }
  }
  if (options.max_iterations <= 0) throw std::runtime_error("max_iterations must be positive");
}

}  // namespace

JointResult optimizeJoint(const JointData& data, const JointOptions& options) {
  checkOptions(options);
  const auto indices = usableObservations(data, options.max_time_offset_s);
  JointResult result;
  result.covariance.setConstant(std::numeric_limits<double>::quiet_NaN());
  result.initialization = initializeRotation(data, options.max_time_offset_s);
  auto& parameters = result.parameters;
  parameters.q_I_C = result.initialization.q_I_C;
  parameters.time_offset_s = result.initialization.time_offset_s;
  parameters.gyro_bias = result.initialization.gyro_bias;
  // Zero is only an initial translation guess. All three components are free.
  auto states = visualStates(data, indices, parameters);
  Eigen::Vector3d mean_force = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const double t = data.observations[indices[i]].t + parameters.time_offset_s;
    mean_force += states[i].q_W_I * interpolateImu(data, t).specific_force;
  }
  if (mean_force.norm() > 1e-6) parameters.gravity_W = -kGravity * mean_force.normalized();

  ceres::Problem problem;
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const auto& observation = data.observations[indices[i]];
    auto* visual = new ceres::DynamicNumericDiffCostFunction<VisualResidual, ceres::CENTRAL>(
      new VisualResidual{&data, &observation, options.pixel_scale_px});
    for (const int size : {4, 3, 4, 3}) visual->AddParameterBlock(size);
    visual->SetNumResiduals(static_cast<int>(observation.corners[0].size() * 4));
    // Keep per-frame residuals intact; no per-frame robust loss can hide a bad pose.
    problem.AddResidualBlock(visual, nullptr, std::vector<double*>{
      states[i].q_W_I.coeffs().data(), states[i].p_W_I.data(),
      parameters.q_I_C.coeffs().data(), parameters.p_I_C.data()});
    if (i == 0) continue;
    auto* inertial = new ceres::DynamicNumericDiffCostFunction<InertialResidual, ceres::CENTRAL>(
      new InertialResidual{&data, data.observations[indices[i - 1]].t, observation.t, options});
    for (const int size : {4, 3, 3, 4, 3, 3, 1, 3, 3, 3}) inertial->AddParameterBlock(size);
    inertial->SetNumResiduals(9);
    problem.AddResidualBlock(inertial, nullptr, std::vector<double*>{
      states[i - 1].q_W_I.coeffs().data(), states[i - 1].p_W_I.data(),
      states[i - 1].v_W_I.data(), states[i].q_W_I.coeffs().data(),
      states[i].p_W_I.data(), states[i].v_W_I.data(), &parameters.time_offset_s,
      parameters.gyro_bias.data(), parameters.accel_bias.data(), parameters.gravity_W.data()});
  }
  for (auto& state : states) {
    problem.SetManifold(state.q_W_I.coeffs().data(), new ceres::EigenQuaternionManifold);
  }
  problem.SetManifold(parameters.q_I_C.coeffs().data(), new ceres::EigenQuaternionManifold);
  problem.SetParameterLowerBound(&parameters.time_offset_s, 0, -options.max_time_offset_s);
  problem.SetParameterUpperBound(&parameters.time_offset_s, 0, options.max_time_offset_s);
  problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GravityMagnitudeResidual, 1, 3>(
    new GravityMagnitudeResidual), nullptr, parameters.gravity_W.data());

  ceres::Solver::Options solver;
  solver.max_num_iterations = options.max_iterations;
  solver.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  solver.minimizer_progress_to_stdout = options.verbose;
  solver.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  result.initial_cost = summary.initial_cost;
  result.final_cost = summary.final_cost;
  result.iterations = static_cast<int>(summary.iterations.size());
  result.usable = summary.IsSolutionUsable() && parameters.q_I_C.coeffs().allFinite() &&
    parameters.p_I_C.allFinite() && parameters.gyro_bias.allFinite() &&
    parameters.accel_bias.allFinite() && parameters.gravity_W.allFinite() &&
    std::isfinite(parameters.time_offset_s);
  result.message = summary.BriefReport();
  if (!result.usable) return result;

  result.metrics = metrics(data, indices, states, parameters, options.max_integration_step_s);
  const bool boundary = std::abs(parameters.time_offset_s) >= options.max_time_offset_s -
    std::max(1e-5, 0.001 * options.max_time_offset_s);
  const bool covariance_valid = computeCovariance(problem, result);
  result.observable = covariance_valid && !boundary && result.initialization.excitation_ratio >= 0.02;
  if (!covariance_valid) result.message += "; rank deficient or invalid local covariance";
  if (boundary) result.message += "; time offset reached search boundary: result is not accepted";
  if (!result.observable) result.message += "; acquire stronger multi-axis/translation excitation";
  return result;
}

JointMetrics evaluateJoint(const JointData& data, const JointParameters& parameters,
                           double max_integration_step_s) {
  if (!std::isfinite(max_integration_step_s) || max_integration_step_s <= 0.0 ||
      !parameters.q_I_C.coeffs().allFinite() ||
      std::abs(parameters.q_I_C.norm() - 1.0) > 1e-6 ||
      !parameters.p_I_C.allFinite() || !parameters.gyro_bias.allFinite() ||
      !parameters.accel_bias.allFinite() || !parameters.gravity_W.allFinite() ||
      !std::isfinite(parameters.time_offset_s)) {
    throw std::runtime_error("Invalid fixed calibration parameters or integration step");
  }
  const auto indices = usableObservations(data, std::abs(parameters.time_offset_s));
  // The held-out bag has its own checkerboard W. Its orientation may differ
  // from the training board frame, including a 180-degree corner-order choice.
  // Fit only that frame's gravity direction; extrinsics, time offset, biases,
  // and the independent PnP trajectory remain fixed.
  const auto states = visualStates(data, indices, parameters);
  Eigen::Vector3d gravity_sum = Eigen::Vector3d::Zero();
  double squared_duration_sum = 0.0;
  for (std::size_t i = 1; i < indices.size(); ++i) {
    const double t0 = data.observations[indices[i - 1]].t + parameters.time_offset_s;
    const double t1 = data.observations[indices[i]].t + parameters.time_offset_s;
    const State no_gravity_prediction = integrate(data, states[i - 1], t0, t1,
      parameters.gyro_bias, parameters.accel_bias, Eigen::Vector3d::Zero(),
      max_integration_step_s);
    const double dt = t1 - t0;
    // dv_visual - integral(R * (a - ba)) = g_W * dt.
    gravity_sum += dt * (states[i].v_W_I - no_gravity_prediction.v_W_I);
    squared_duration_sum += dt * dt;
  }
  const Eigen::Vector3d estimated_gravity = gravity_sum / squared_duration_sum;
  const double gravity_norm = parameters.gravity_W.norm();
  if (!estimated_gravity.allFinite() || estimated_gravity.norm() < 1e-6 ||
      !std::isfinite(gravity_norm) || gravity_norm < 1.0) {
    throw std::runtime_error("Cannot determine held-out checkerboard gravity direction");
  }
  JointParameters heldout_parameters = parameters;
  heldout_parameters.gravity_W = gravity_norm * estimated_gravity.normalized();
  // The reported closure metrics use this held-out gravity. Differenced visual
  // velocities and fitted gravity make them consistency checks, not VIO accuracy.
  return metrics(data, indices, states, heldout_parameters, max_integration_step_s);
}

}  // namespace spr_calib
