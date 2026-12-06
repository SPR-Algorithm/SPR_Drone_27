#include "board.hpp"

#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct Options {
  fs::path session;
  fs::path output;
  bool verbose = false;
};

struct View {
  std::string name;
  std::vector<cv::Point3f> objects;
  std::vector<cv::Point2f> left;
  std::vector<cv::Point2f> right;
};

struct Solution {
  cv::Mat k0, d0, k1, d1, rotation, translation;
  double left_rms_px = 0.0;
  double right_rms_px = 0.0;
  double stereo_rms_px = 0.0;
};

struct HeldoutError {
  std::string name;
  double left_rms_px = 0.0;
  double right_prediction_rms_px = 0.0;
};

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> values;
  std::istringstream stream(line);
  std::string value;
  while (std::getline(stream, value, ',')) {
    if (!value.empty() && value.back() == '\r') value.pop_back();
    values.push_back(value);
  }
  return values;
}

int64_t parseTimestamp(const std::string& value) {
  size_t consumed = 0;
  const int64_t stamp = std::stoll(value, &consumed);
  if (consumed != value.size() || stamp <= 0) {
    throw std::runtime_error("invalid positive integer timestamp in index.csv");
  }
  return stamp;
}

YAML::Node matrixYaml(const cv::Mat& matrix) {
  YAML::Node result(YAML::NodeType::Sequence);
  for (int row = 0; row < matrix.rows; ++row) {
    YAML::Node values(YAML::NodeType::Sequence);
    for (int col = 0; col < matrix.cols; ++col) {
      values.push_back(matrix.at<double>(row, col));
    }
    values.SetStyle(YAML::EmitterStyle::Flow);
    result.push_back(values);
  }
  return result;
}

void writeYaml(const fs::path& path, const YAML::Node& data) {
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(17);
  emitter << data;
  if (!emitter.good()) throw std::runtime_error(emitter.GetLastError());
  std::ofstream output(path);
  output << emitter.c_str() << '\n';
  output.close();
  if (!output) throw std::runtime_error("cannot write " + path.string());
}

Options parseOptions(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    if (option == "--help" || option == "-h") {
      std::cout << "Usage: calibrate --session DIRECTORY --output NEW_DIRECTORY [--verbose]\n"
                << "Use the timestamped capture directory containing index.csv, meta.yaml, left/ and right/.\n"
                << "The resulting camchain.yaml models the recorded image mode and resolution.\n"
                << "Inspect held-out right-image prediction errors, baseline and coverage in report.yaml.\n";
      std::exit(0);
    } else if (option == "--verbose") {
      options.verbose = true;
    } else if ((option == "--session" || option == "--output") && i + 1 < argc) {
      const fs::path value = argv[++i];
      if (option == "--session") options.session = value;
      else options.output = value;
    } else {
      throw std::runtime_error("unknown or incomplete option: " + option);
    }
  }
  if (options.session.empty() || options.output.empty()) {
    throw std::runtime_error("--session and --output are required");
  }
  if (!fs::is_directory(options.session)) throw std::runtime_error("session directory does not exist");
  if (fs::exists(options.output)) throw std::runtime_error("output already exists; use a new directory");
  return options;
}

std::string sourceField(const YAML::Node& meta, const std::string& camera,
                        const std::string& nested, const std::string& old_key) {
  if (meta[camera] && meta[camera][nested]) {
    return meta[camera][nested].as<std::string>();
  }
  return meta[old_key].as<std::string>("");
}

std::vector<View> loadViews(const Options& options, const YAML::Node& meta,
                            const spr_calib::BoardConfig& board, cv::Size image_size,
                            std::vector<std::string>& rejected) {
  std::ifstream index(options.session / "index.csv");
  if (!index) throw std::runtime_error("session requires index.csv from capture");
  std::string line;
  if (!std::getline(index, line)) throw std::runtime_error("empty index.csv");
  const auto headings = splitCsv(line);
  std::map<std::string, size_t> columns;
  for (size_t i = 0; i < headings.size(); ++i) columns[headings[i]] = i;
  for (const auto* name : {"name", "stamp_ns", "right_stamp_ns"}) {
    if (!columns.count(name)) throw std::runtime_error(std::string("index.csv lacks ") + name);
  }
  const double tolerance = meta["max_stereo_delta_sec"].as<double>(0.001);
  if (!std::isfinite(tolerance) || tolerance <= 0.0) {
    throw std::runtime_error("invalid max_stereo_delta_sec in meta.yaml");
  }
  std::set<std::string> names;
  int64_t previous_left = 0, previous_right = 0;
  std::vector<View> views;
  while (std::getline(index, line)) {
    if (line.empty() || line == "\r") continue;
    const auto row = splitCsv(line);
    if (row.size() != headings.size()) throw std::runtime_error("malformed index.csv row");
    const auto& name = row.at(columns.at("name"));
    if (name.empty() || name == "." || name == ".." ||
        name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos ||
        !names.insert(name).second) {
      throw std::runtime_error("invalid or duplicate image name in index.csv");
    }
    const int64_t left_stamp = parseTimestamp(row.at(columns.at("stamp_ns")));
    const int64_t right_stamp = parseTimestamp(row.at(columns.at("right_stamp_ns")));
    if (left_stamp <= previous_left || right_stamp <= previous_right ||
        std::abs(static_cast<double>(right_stamp - left_stamp)) > tolerance * 1e9) {
      throw std::runtime_error("image timestamps are non-increasing or exceed stereo tolerance");
    }
    previous_left = left_stamp;
    previous_right = right_stamp;
    const cv::Mat left = cv::imread((options.session / "left" / (name + ".png")).string(), cv::IMREAD_GRAYSCALE);
    const cv::Mat right = cv::imread((options.session / "right" / (name + ".png")).string(), cv::IMREAD_GRAYSCALE);
    if (left.empty() || right.empty() || left.size() != image_size || right.size() != image_size) {
      rejected.push_back(name + ": unreadable image or resolution mismatch");
      continue;
    }
    View view;
    view.name = name;
    cv::Size left_pattern, right_pattern;
    if (!spr_calib::detectBoard(left, board, view.left, left_pattern) ||
        !spr_calib::detectBoard(right, board, view.right, right_pattern) ||
        left_pattern != right_pattern) {
      rejected.push_back(name + ": complete corresponding boards not detected");
      continue;
    }
    spr_calib::alignStereoCornerOrder(view.left, view.right);
    view.objects = spr_calib::makeObjectPoints(left_pattern.width, left_pattern.height, board.square_m);
    if (options.verbose) std::cout << "detected " << name << '\n';
    views.push_back(std::move(view));
  }
  return views;
}

Solution solve(const std::vector<View>& views, const std::vector<size_t>& training,
               cv::Size image_size) {
  std::vector<std::vector<cv::Point3f>> objects;
  std::vector<std::vector<cv::Point2f>> left, right;
  for (size_t index : training) {
    objects.push_back(views.at(index).objects);
    left.push_back(views.at(index).left);
    right.push_back(views.at(index).right);
  }
  Solution result;
  std::vector<cv::Mat> rotations, translations;
  const auto criteria = cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-9);
  // The exported model describes these captured pixels. Rectified input topics
  // therefore produce a model for the rectified images, not raw lens optics.
  // Fix k3 to zero so the fitted radtan model is compatible with OpenVINS'
  // four coefficients; never fit a nonzero k3 and discard it during export.
  result.left_rms_px = cv::calibrateCamera(objects, left, image_size, result.k0, result.d0,
                                          rotations, translations, cv::CALIB_FIX_K3, criteria);
  result.right_rms_px = cv::calibrateCamera(objects, right, image_size, result.k1, result.d1,
                                           rotations, translations, cv::CALIB_FIX_K3, criteria);
  cv::Mat essential, fundamental;
  result.stereo_rms_px = cv::stereoCalibrate(objects, left, right, result.k0, result.d0,
      result.k1, result.d1, image_size, result.rotation, result.translation,
      essential, fundamental, cv::CALIB_FIX_INTRINSIC, criteria);
  for (const cv::Mat* matrix : {&result.k0, &result.k1, &result.d0, &result.d1,
                                &result.rotation, &result.translation}) {
    if (!cv::checkRange(*matrix)) throw std::runtime_error("solver produced non-finite parameters");
  }
  if (result.k0.at<double>(0, 0) <= 0.0 || result.k0.at<double>(1, 1) <= 0.0 ||
      result.k1.at<double>(0, 0) <= 0.0 || result.k1.at<double>(1, 1) <= 0.0 ||
      cv::norm(result.translation) <= 1e-9 || !std::isfinite(result.stereo_rms_px)) {
    throw std::runtime_error("solver produced invalid focal length, baseline or RMS");
  }
  return result;
}

double reprojectionRms(const std::vector<cv::Point2f>& observed,
                       const std::vector<cv::Point2f>& predicted) {
  double squared = 0.0;
  for (size_t i = 0; i < observed.size(); ++i) {
    const cv::Point2d error = cv::Point2d(observed[i]) - cv::Point2d(predicted[i]);
    squared += error.dot(error);
  }
  return std::sqrt(squared / static_cast<double>(observed.size()));
}

std::vector<HeldoutError> evaluate(const std::vector<View>& views,
                                  const std::vector<size_t>& heldout,
                                  const Solution& solution) {
  std::vector<HeldoutError> errors;
  for (size_t index : heldout) {
    const View& view = views.at(index);
    cv::Mat rvec, translation;
    if (!cv::solvePnP(view.objects, view.left, solution.k0, solution.d0,
                      rvec, translation, false, cv::SOLVEPNP_ITERATIVE)) {
      throw std::runtime_error("held-out PnP failed for " + view.name);
    }
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    cv::Mat right_rotation = solution.rotation * rotation;
    cv::Mat right_rvec;
    cv::Rodrigues(right_rotation, right_rvec);
    const cv::Mat right_translation = solution.rotation * translation + solution.translation;
    for (const auto& point : view.objects) {
      const cv::Mat object = (cv::Mat_<double>(3, 1) << point.x, point.y, point.z);
      const cv::Mat point_left = rotation * object + translation;
      const cv::Mat point_right = right_rotation * object + right_translation;
      if (point_left.at<double>(2) <= 0.0 || point_right.at<double>(2) <= 0.0) {
        throw std::runtime_error("held-out board is behind a camera: " + view.name);
      }
    }
    std::vector<cv::Point2f> predicted_left, predicted_right;
    cv::projectPoints(view.objects, rvec, translation, solution.k0, solution.d0, predicted_left);
    cv::projectPoints(view.objects, right_rvec, right_translation,
                      solution.k1, solution.d1, predicted_right);
    HeldoutError error;
    error.name = view.name;
    error.left_rms_px = reprojectionRms(view.left, predicted_left);
    error.right_prediction_rms_px = reprojectionRms(view.right, predicted_right);
    if (!std::isfinite(error.left_rms_px) || !std::isfinite(error.right_prediction_rms_px)) {
      throw std::runtime_error("non-finite held-out error for " + view.name);
    }
    errors.push_back(error);
  }
  return errors;
}

YAML::Node cameraYaml(const cv::Mat& k, const cv::Mat& d, cv::Size image_size,
                      const std::string& topic, const std::string& frame_id) {
  YAML::Node result;
  result["camera_model"] = "pinhole";
  result["distortion_model"] = "radtan";
  for (double value : {k.at<double>(0, 0), k.at<double>(1, 1),
                        k.at<double>(0, 2), k.at<double>(1, 2)}) {
    result["intrinsics"].push_back(value);
  }
  const cv::Mat flat = d.reshape(1, 1);
  for (int i = 0; i < flat.cols; ++i) result["distortion_coeffs"].push_back(flat.at<double>(0, i));
  result["resolution"].push_back(image_size.width);
  result["resolution"].push_back(image_size.height);
  result["rostopic"] = topic;
  result["frame_id"] = frame_id;
  return result;
}

void exportResults(const Options& options, const YAML::Node& meta,
                    const spr_calib::BoardConfig& board, cv::Size image_size,
                    const std::vector<View>& views, const std::vector<size_t>& training,
                    const std::vector<size_t>& heldout, const std::vector<std::string>& rejected,
                    const Solution& solution, const std::vector<HeldoutError>& errors) {
  YAML::Node chain;
  chain["cam0"] = cameraYaml(solution.k0, solution.d0, image_size,
      sourceField(meta, "left", "image_topic", "left_topic"),
      sourceField(meta, "left", "frame_id", "left_frame_id"));
  chain["cam1"] = cameraYaml(solution.k1, solution.d1, image_size,
      sourceField(meta, "right", "image_topic", "right_topic"),
      sourceField(meta, "right", "frame_id", "right_frame_id"));
  cv::Mat transform = cv::Mat::eye(4, 4, CV_64F);
  solution.rotation.copyTo(transform(cv::Rect(0, 0, 3, 3)));
  solution.translation.copyTo(transform(cv::Rect(3, 0, 1, 3)));
  chain["cam1"]["T_cn_cnm1"] = matrixYaml(transform);
  chain["board"]["cols"] = board.cols;
  chain["board"]["rows"] = board.rows;
  chain["board"]["square_m"] = board.square_m;

  YAML::Node report;
  report["schema_version"] = 1;
  report["status"] = "solved; accuracy acceptance requires developer review";
  report["source_session"] = fs::absolute(options.session).string();
  report["image_model_note"] = "pinhole/radtan fitted to recorded images; rectified images are not raw lens measurements";
  report["translation_unit"] = "m";
  report["transform_direction"] = "T_cn_cnm1 maps cam0 coordinates to cam1 coordinates";
  report["training_only_fit"] = true;
  report["holdout_policy"] = "every fifth valid image pair, deterministically excluded from all parameter fitting";
  report["holdout_pose_method"] = "left-camera PnP; right pixels predicted using fixed stereo extrinsics";
  report["uncertainty_estimated"] = false;
  report["repeatability_measured"] = false;
  report["hardware_accuracy_verified"] = false;
  report["quality_thresholds"] = "no project-wide RMS or coverage acceptance threshold is assumed";
  report["training_left_rms_px"] = solution.left_rms_px;
  report["training_right_rms_px"] = solution.right_rms_px;
  report["training_stereo_rms_px"] = solution.stereo_rms_px;
  report["baseline_m"] = cv::norm(solution.translation);
  for (size_t index : training) report["training_views"].push_back(views.at(index).name);
  for (size_t index : heldout) report["heldout_views"].push_back(views.at(index).name);
  report["rejected_views"] = rejected;
  double left_squared = 0.0, right_squared = 0.0;
  for (const auto& error : errors) {
    YAML::Node entry;
    entry["name"] = error.name;
    entry["left_rms_px"] = error.left_rms_px;
    entry["right_prediction_rms_px"] = error.right_prediction_rms_px;
    report["heldout_per_view"].push_back(entry);
    left_squared += error.left_rms_px * error.left_rms_px;
    right_squared += error.right_prediction_rms_px * error.right_prediction_rms_px;
  }
  report["heldout_left_rms_px"] = std::sqrt(left_squared / errors.size());
  report["heldout_right_prediction_rms_px"] = std::sqrt(right_squared / errors.size());
  std::set<int> left_bins, right_bins;
  for (const auto& view : views) {
    const auto left = spr_calib::coverageBins(view.left, image_size);
    const auto right = spr_calib::coverageBins(view.right, image_size);
    left_bins.insert(left.begin(), left.end());
    right_bins.insert(right.begin(), right.end());
  }
  report["coverage_left_fraction"] = left_bins.size() / 48.0;
  report["coverage_right_fraction"] = right_bins.size() / 48.0;
  // Directory creation is exclusive: an existing attempt is never overwritten.
  if (!options.output.parent_path().empty()) fs::create_directories(options.output.parent_path());
  if (!fs::create_directory(options.output)) throw std::runtime_error("cannot create a new output directory");
  writeYaml(options.output / "camchain.yaml", chain);
  YAML::Node cam0, cam1;
  cam0["cam0"] = chain["cam0"];
  cam1["cam1"] = chain["cam1"];
  writeYaml(options.output / "cam0.yaml", cam0);
  writeYaml(options.output / "cam1.yaml", cam1);
  writeYaml(options.output / "report.yaml", report);
  std::cout << std::setprecision(6)
            << "Training stereo RMS: " << solution.stereo_rms_px << " px\n"
            << "Held-out right prediction RMS: " << report["heldout_right_prediction_rms_px"].as<double>() << " px\n"
            << "Baseline: " << cv::norm(solution.translation) << " m\n"
            << "Wrote " << fs::absolute(options.output) << "\n"
            << "Review report.yaml; successful numerical solving is not physical accuracy acceptance.\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parseOptions(argc, argv);
    cv::setNumThreads(2);
    const YAML::Node meta = YAML::LoadFile((options.session / "meta.yaml").string());
    if (meta["input_failed"].as<bool>(false)) {
      throw std::runtime_error("capture reports an input error; use a complete session");
    }
    spr_calib::BoardConfig board;
    const YAML::Node geometry = meta["board"];
    board.cols = geometry ? geometry["cols"].as<int>() : meta["board_cols"].as<int>();
    board.rows = geometry ? geometry["rows"].as<int>() : meta["board_rows"].as<int>();
    board.square_m = geometry ? geometry["square_m"].as<double>() : meta["square_size_m"].as<double>();
    board.auto_orientation = geometry ? geometry["auto_orientation"].as<bool>(true) : meta["auto_orientation"].as<bool>(true);
    (void)spr_calib::makeObjectPoints(board.cols, board.rows, board.square_m);
    const cv::Size image_size(meta["resolution_width"].as<int>(), meta["resolution_height"].as<int>());
    if (image_size.width <= 0 || image_size.height <= 0) throw std::runtime_error("invalid capture resolution");
    std::vector<std::string> rejected;
    const auto views = loadViews(options, meta, board, image_size, rejected);
    const int min_pairs = meta["min_pairs"].as<int>(30);
    if (min_pairs < 3 || views.size() < static_cast<size_t>(min_pairs) || views.size() < 5) {
      throw std::runtime_error("not enough valid pairs: need capture min_pairs and at least 5 for the training/holdout split");
    }
    std::vector<size_t> training, heldout;
    for (size_t i = 0; i < views.size(); ++i) {
      (i % 5 == 4 ? heldout : training).push_back(i);
    }
    const Solution solution = solve(views, training, image_size);
    const auto errors = evaluate(views, heldout, solution);
    exportResults(options, meta, board, image_size, views, training, heldout, rejected, solution, errors);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "calibrate: " << error.what() << '\n';
    return 1;
  }
}
