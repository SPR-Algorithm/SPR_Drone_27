#include "joint_io.hpp"

#include <filesystem>
#include <iostream>
#include <string>

namespace {

void usage() {
  std::cout << "Native rigid camera-IMU calibration with a fixed checkerboard and freely moving assembly.\n"
            << "Usage: joinit_calibrate --bag <rosbag2> --camchain <stereo.yaml> --output <new-dir>\n"
            << "Use camchain.yaml from stereo calibration at the recorded resolution and image mode.\n"
            << "  --raw-px4                    Read raw SensorCombined with DDS synchronization\n"
            << "  --imu-topic <topic>          Override the selected IMU topic (adapted default /spr/imu)\n"
            << "  --max-time-offset <seconds>  Residual DDS-mapped camera/IMU offset bound (default .05)\n"
            << "  --max-iterations <count>      Ceres iteration limit (default 60)\n"
            << "  --max-frames <count>          Limit visual observations (default 400)\n"
            << "  --min-frame-interval <s>      Visual sampling interval (default .05)\n"
            << "  --max-imu-gap <s>             Reject discontinuous IMU (default .1)\n"
            << "  --max-visual-gap <s>          Reject visual track gaps (default .25)\n"
            << "  --max-pnp-rms <px>            Input pose gate (default 5, not acceptance)\n"
            << "  --verbose                    Print solver progress\n";
  spr_calib::printRawPx4InputHelp(std::cout);
  std::cout << "A CANDIDATE produces report.yaml, camchain.yaml and openvins_imucam.yaml.\n"
            << "The OpenVINS camera chain includes the fitted extrinsics and residual time offset.\n"
            << "Supply IMU noise and estimator settings separately. Use validate_joint on a held-out bag.\n";
}

double number(const std::string& value, const std::string& option) {
  std::size_t used = 0;
  const double result = std::stod(value, &used);
  if (used != value.size() || !std::isfinite(result) || result <= 0) throw std::runtime_error("invalid " + option);
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  std::filesystem::path output;
  bool output_created = false;
  try {
    spr_calib::DataOptions data_options;
    spr_calib::JointOptions options;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      auto next = [&]() {
        if (++i >= argc) throw std::runtime_error("missing value for " + arg);
        return std::string(argv[i]);
      };
      if (arg == "--help" || arg == "-h") { usage(); return 0; }
      else if (arg == "--bag") data_options.bag = next();
      else if (arg == "--camchain") data_options.camchain = next();
      else if (arg == "--output") output = next();
      else if (arg == "--raw-px4") data_options.raw_px4 = true;
      else if (arg == "--imu-topic") data_options.imu_topic = next();
      else if (arg == "--max-time-offset") options.max_time_offset_s = number(next(), arg);
      else if (arg == "--max-iterations") {
        const double value = number(next(), arg);
        if (value != std::floor(value) || value > 10000) throw std::runtime_error("invalid iteration count");
        options.max_iterations = static_cast<int>(value);
      } else if (arg == "--max-frames") {
        const double value = number(next(), arg);
        if (value != std::floor(value) || value > 100000) throw std::runtime_error("invalid frame count");
        data_options.max_frames = static_cast<std::size_t>(value);
      } else if (arg == "--min-frame-interval") data_options.min_frame_interval_s = number(next(), arg);
      else if (arg == "--max-imu-gap") data_options.max_imu_gap_s = number(next(), arg);
      else if (arg == "--max-visual-gap") data_options.max_visual_gap_s = number(next(), arg);
      else if (arg == "--max-pnp-rms") data_options.max_pnp_rms_px = number(next(), arg);
      else if (arg == "--verbose") options.verbose = true;
      else throw std::runtime_error("unknown option: " + arg);
    }
    if (data_options.bag.empty() || data_options.camchain.empty() || output.empty()) {
      usage();
      throw std::runtime_error("--bag, --camchain and --output are required");
    }
    if (std::filesystem::exists(output)) throw std::runtime_error("output directory already exists");
    data_options.time_offset_margin_s = options.max_time_offset_s;
    if (data_options.raw_px4 && data_options.imu_topic == "/spr/imu") data_options.imu_topic = "/fmu/out/sensor_combined";
    std::filesystem::create_directories(output);
    output_created = true;
    const auto data = spr_calib::readJointData(data_options);
    const auto result = spr_calib::optimizeJoint(data, options);
    YAML::Node report;
    report["schema_version"] = 1;
    report["status"] = result.usable && result.observable ? "CANDIDATE" : "FAILED";
    report["solver"] = "native_ceres_visual_inertial";
    report["model"] = "fixed board; free 6DOF rigid camera-IMU motion; constant biases";
    report["data"] = spr_calib::dataYaml(data, data_options);
    report["parameters"] = spr_calib::parametersYaml(result.parameters);
    report["metrics"] = spr_calib::metricsYaml(result.metrics);
    report["usable"] = result.usable;
    report["observable"] = result.observable;
    report["message"] = result.message;
    report["iterations"] = result.iterations;
    report["initial_cost"] = result.initial_cost;
    report["final_cost"] = result.final_cost;
    report["max_time_offset_s"] = options.max_time_offset_s;
    report["initialization"]["rotation_rms_rad"] = result.initialization.rotation_rms_rad;
    report["initialization"]["excitation_ratio"] = result.initialization.excitation_ratio;
    report["initialization"]["time_offset_s"] = result.initialization.time_offset_s;
    auto weights = report["residual_scales"];
    weights["basis"] = "numerical weighting; not measured IMU noise";
    weights["pixel_px"] = options.pixel_scale_px;
    weights["rotation_rad"] = options.rotation_scale_rad;
    weights["velocity_m_s"] = options.velocity_scale_m_s;
    weights["position_m"] = options.position_scale_m;
    report["max_integration_step_s"] = options.max_integration_step_s;
    report["hardware_accuracy_verified"] = false;
    if (result.observable) {
      auto covariance = report["local_covariance_rotation_translation_time"];
      for (int row = 0; row < 7; ++row) {
        YAML::Node values;
        for (int col = 0; col < 7; ++col) values.push_back(result.covariance(row, col));
        covariance.push_back(values);
      }
      report["covariance_scope"] = "conditional on fixed intrinsics/board and residual scales; not repeatability";
      for (const char* label : {"rotation_imu_x_rad", "rotation_imu_y_rad", "rotation_imu_z_rad",
                                "translation_imu_x_m", "translation_imu_y_m", "translation_imu_z_m", "time_s"}) {
        report["covariance_parameter_order"].push_back(label);
      }
    } else report["local_covariance_rotation_translation_time"] = YAML::Null;
    if (!result.usable || !result.observable) {
      spr_calib::writeYaml(output / "report.yaml", report);
      std::cerr << "Joint solve failed: " << result.message << '\n';
      return 1;
    }
    // Check both representations before creating usable candidate artifacts.
    const auto chain = spr_calib::chainYaml(data.stereo, result.parameters);
    const auto openvins_chain = spr_calib::chainYaml(data.stereo, result.parameters, true);
    spr_calib::writeYaml(output / "camchain.yaml", chain);
    spr_calib::writeYaml(output / "openvins_imucam.yaml", openvins_chain, true);
    spr_calib::writeYaml(output / "report.yaml", report);
    std::cout << "CANDIDATE written to " << output << "\n"
              << "T_cam_imu maps FLU IMU to camera optical coordinates; translation is meters.\n"
              << "timeshift_cam_imu=" << result.parameters.time_offset_s << " s; independent validation required.\n";
    return 0;
  } catch (const std::exception& error) {
    if (output_created) {
      try {
        YAML::Node failure;
        failure["status"] = "FAILED";
        failure["error"] = error.what();
        spr_calib::writeYaml(output / "failure.yaml", failure);
      } catch (const std::exception&) {}
    }
    std::cerr << "joinit_calibrate: " << error.what() << '\n';
    return 1;
  }
}
