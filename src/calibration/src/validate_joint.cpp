#include "joint_io.hpp"

#include <filesystem>
#include <iostream>
#include <map>
#include <string>

namespace {

void usage() {
  std::cout << "Usage: validate_joint --bag <independent-rosbag2> --candidate <solve-dir> --output <new-dir>\n"
            << "  [--camchain <stereo.yaml>] [--raw-px4] [--imu-topic <topic>]\n"
            << "  [--max-frames <count>] [--max-imu-gap <s>] [--max-visual-gap <s>] [--max-pnp-rms <px>]\n"
            << "  Optional explicit acceptance limits:\n"
            << "  --max-reprojection-rms <px> --max-gyro-rms <rad/s>\n"
            << "  --max-accel-rms <m/s^2> --max-position-rms <m>\n";
  spr_calib::printRawPx4InputHelp(std::cout);
  std::cout << "Record a separate motion sequence with the same rigid mounting and camera model.\n"
            << "Keep the board fixed during each bag. Candidate extrinsics, time offset and biases stay fixed.\n"
            << "validation.yaml reports EVALUATED by default, or PASSED_EXPLICIT_LIMITS/FAILED with limits.\n";
}

double number(const std::string& value) {
  std::size_t used = 0;
  const double result = std::stod(value, &used);
  if (used != value.size() || !std::isfinite(result) || result <= 0) throw std::runtime_error("invalid positive number");
  return result;
}

void checkSameModel(const spr_calib::StereoModel& expected, const spr_calib::StereoModel& actual) {
  if (expected.board.cols != actual.board.cols || expected.board.rows != actual.board.rows ||
      std::abs(expected.board.square_m - actual.board.square_m) > 1e-12 ||
      (expected.T_c1_c0.matrix() - actual.T_c1_c0.matrix()).norm() > 1e-9) {
    throw std::runtime_error("validation board or stereo extrinsics differ from candidate");
  }
  for (int camera = 0; camera < 2; ++camera) {
    const auto& a = expected.cameras[camera];
    const auto& b = actual.cameras[camera];
    if (a.resolution != b.resolution || cv::norm(cv::Mat(a.K), cv::Mat(b.K)) > 1e-9 ||
        a.distortion.size() != b.distortion.size() || a.frame_id != b.frame_id) {
      throw std::runtime_error("validation camera model differs from candidate");
    }
    for (std::size_t i = 0; i < a.distortion.size(); ++i) {
      if (std::abs(a.distortion[i] - b.distortion[i]) > 1e-12) {
        throw std::runtime_error("validation distortion differs from candidate");
      }
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    spr_calib::DataOptions options;
    std::filesystem::path candidate, output;
    std::map<std::string, double> limits;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      auto next = [&]() {
        if (++i >= argc) throw std::runtime_error("missing value for " + arg);
        return std::string(argv[i]);
      };
      if (arg == "--help" || arg == "-h") { usage(); return 0; }
      else if (arg == "--bag") options.bag = next();
      else if (arg == "--candidate") candidate = next();
      else if (arg == "--camchain") options.camchain = next();
      else if (arg == "--output") output = next();
      else if (arg == "--raw-px4") options.raw_px4 = true;
      else if (arg == "--imu-topic") options.imu_topic = next();
      else if (arg == "--max-imu-gap") options.max_imu_gap_s = number(next());
      else if (arg == "--max-visual-gap") options.max_visual_gap_s = number(next());
      else if (arg == "--max-pnp-rms") options.max_pnp_rms_px = number(next());
      else if (arg == "--max-frames") {
        const double value = number(next());
        if (value != std::floor(value) || value > 100000) throw std::runtime_error("invalid frame count");
        options.max_frames = static_cast<std::size_t>(value);
      } else if (arg == "--max-reprojection-rms" || arg == "--max-gyro-rms" ||
                 arg == "--max-accel-rms" || arg == "--max-position-rms") limits[arg] = number(next());
      else throw std::runtime_error("unknown option: " + arg);
    }
    if (candidate.empty() || options.bag.empty() || output.empty()) {
      usage(); throw std::runtime_error("--bag, --candidate and --output are required");
    }
    if (std::filesystem::exists(output)) throw std::runtime_error("output directory already exists");
    const auto fit = YAML::LoadFile((candidate / "report.yaml").string());
    if (fit["status"].as<std::string>() != "CANDIDATE" || !fit["usable"].as<bool>() ||
        !fit["observable"].as<bool>() || std::filesystem::exists(candidate / "failure.yaml")) {
      throw std::runtime_error("candidate solve is failed or unobservable");
    }
    if (options.camchain.empty()) options.camchain = candidate / "camchain.yaml";
    checkSameModel(spr_calib::readStereoModel(candidate / "camchain.yaml"),
                   spr_calib::readStereoModel(options.camchain));
    if (options.raw_px4 && options.imu_topic == "/spr/imu") options.imu_topic = "/fmu/out/sensor_combined";
    const auto parameters = spr_calib::readParameters(fit);
    options.time_offset_margin_s = std::abs(parameters.time_offset_s);
    const auto training_bag = std::filesystem::weakly_canonical(fit["data"]["bag"].as<std::string>());
    if (std::filesystem::weakly_canonical(options.bag) == training_bag) throw std::runtime_error("validation must use an independent bag");
    const auto data = spr_calib::readJointData(options);
    if (data.imu_frame != fit["data"]["imu_frame"].as<std::string>()) {
      throw std::runtime_error("validation IMU frame differs from candidate");
    }
    const auto training_first = fit["data"]["first_image_stamp_ns"].as<int64_t>();
    const auto training_last = fit["data"]["last_image_stamp_ns"].as<int64_t>();
    if (data.observations.front().stamp_ns <= training_last &&
        data.observations.back().stamp_ns >= training_first) throw std::runtime_error("held-out image timestamps overlap training");
    const auto metrics = spr_calib::evaluateJoint(data, parameters, fit["max_integration_step_s"].as<double>());
    if (!std::isfinite(metrics.reprojection_rms_px) || !std::isfinite(metrics.gyro_rms_rad_s) ||
        !std::isfinite(metrics.accel_rms_m_s2) || !std::isfinite(metrics.position_rms_m) || metrics.intervals == 0) {
      throw std::runtime_error("validation produced no finite interval metrics");
    }
    bool accepted = true;
    const std::map<std::string, double> values{
      {"--max-reprojection-rms", metrics.reprojection_rms_px},
      {"--max-gyro-rms", metrics.gyro_rms_rad_s},
      {"--max-accel-rms", metrics.accel_rms_m_s2},
      {"--max-position-rms", metrics.position_rms_m}};
    YAML::Node report;
    report["schema_version"] = 1;
    report["candidate"] = std::filesystem::absolute(candidate).string();
    report["data"] = spr_calib::dataYaml(data, options);
    report["metrics"] = spr_calib::metricsYaml(metrics);
    report["extrinsics_and_time_refitted"] = false;
    report["biases_refitted"] = false;
    report["heldout_gravity_direction_refitted"] = true;
    for (const auto& limit : limits) {
      report["explicit_limits"][limit.first] = limit.second;
      accepted = accepted && values.at(limit.first) <= limit.second;
    }
    report["status"] = limits.empty() ? "EVALUATED" : (accepted ? "PASSED_EXPLICIT_LIMITS" : "FAILED");
    if (limits.empty()) report["accuracy_accepted"] = YAML::Null;
    else report["accuracy_accepted"] = accepted;
    report["scope"] = "fixed-board trajectory consistency; not OpenVINS replay or flight acceptance";
    std::filesystem::create_directories(output);
    spr_calib::writeYaml(output / "validation.yaml", report);
    std::cout << report["status"].as<std::string>() << ": " << output / "validation.yaml" << '\n';
    return accepted ? 0 : 1;
  } catch (const std::exception& error) {
    std::cerr << "validate_joint: " << error.what() << '\n';
    return 1;
  }
}
