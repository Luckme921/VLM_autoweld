// Explicit, operator-triggered Eye-In-Hand sampling. No robot control or motion APIs.
#include <area_scan_3d_camera/Camera.h>
#include <area_scan_3d_camera/HandEyeCalibration.h>
#include <dobot_msgs_v4/srv/get_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>
#include <nlohmann/json.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <ctime>

namespace fs = std::filesystem;
using json = nlohmann::json;
using Pose = std::array<double, 6>;
using Quaternion = std::array<double, 4>; // SDK w,x,y,z

static void require_ok(const mmind::eye::ErrorStatus& status, const std::string& operation)
{
  if (!status.isOK())
    throw std::runtime_error(operation + ": code=" + std::to_string(status.errorCode) + " " + status.errorDescription);
}

static std::string now_utc()
{
  const auto now = std::chrono::system_clock::now();
  const auto time = std::chrono::system_clock::to_time_t(now);
  std::tm utc{};
  gmtime_r(&time, &utc);
  std::ostringstream out;
  out << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
  return out.str();
}

static Pose parse_pose(const std::string& reply)
{
  std::smatch match;
  if (!std::regex_search(reply, match, std::regex(R"(\{([^{}]+)\})")))
    throw std::runtime_error("GetPose response has no brace list: " + reply);
  std::istringstream values(match[1].str());
  Pose pose{};
  for (double& value : pose) {
    if (!(values >> value) || !std::isfinite(value))
      throw std::runtime_error("GetPose response does not contain six finite values");
    if (&value != &pose.back() && values.get() != ',')
      throw std::runtime_error("GetPose response comma missing");
  }
  if (values.peek() != std::char_traits<char>::eof())
    throw std::runtime_error("GetPose response has extra values");
  return pose;
}

static Quaternion to_quaternion(const Pose& pose, const std::string& convention)
{
  constexpr double deg = M_PI / 180.0;
  double w, x, y, z;
  if (convention == "rotation_vector_deg") {
    const double magnitude = std::hypot(pose[3], pose[4], pose[5]);
    if (magnitude < 1e-12)
      return {1, 0, 0, 0};
    const double scale = std::sin(magnitude * deg / 2) / magnitude;
    w = std::cos(magnitude * deg / 2);
    x = pose[3] * scale; y = pose[4] * scale; z = pose[5] * scale;
  } else if (convention == "fixed_xyz_euler_deg") {
    const double cx = std::cos(pose[3]*deg/2), sx = std::sin(pose[3]*deg/2);
    const double cy = std::cos(pose[4]*deg/2), sy = std::sin(pose[4]*deg/2);
    const double cz = std::cos(pose[5]*deg/2), sz = std::sin(pose[5]*deg/2);
    w = cx*cy*cz + sx*sy*sz;
    x = sx*cy*cz - cx*sy*sz;
    y = cx*sy*cz + sx*cy*sz;
    z = cx*cy*sz - sx*sy*cz;
  } else {
    throw std::runtime_error("unverified GetPose convention: sampling blocked");
  }
  const double norm = std::sqrt(w*w + x*x + y*y + z*z);
  Quaternion q{w/norm, x/norm, y/norm, z/norm};
  if (q[0] < 0) for (double& part : q) part = -part;
  return q;
}

static Pose get_tool0(const rclcpp::Node::SharedPtr& node,
                      const rclcpp::Client<dobot_msgs_v4::srv::GetPose>::SharedPtr& client)
{
  auto request = std::make_shared<dobot_msgs_v4::srv::GetPose::Request>();
  request->user = 0;
  request->tool = 0;
  auto future = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(5)) != rclcpp::FutureReturnCode::SUCCESS)
    throw std::runtime_error("GetPose(user=0,tool=0) timed out");
  const auto response = future.get();
  if (!response || response->res != 0)
    throw std::runtime_error("GetPose returned nonzero res");
  return parse_pose(response->robot_return);
}

static void save_json(const fs::path& path, const json& data)
{
  const fs::path temp = path.string() + ".tmp";
  if (fs::exists(temp)) throw std::runtime_error("stale temporary session file exists");
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    if (!out) throw std::runtime_error("cannot open temporary session file");
    out << data.dump(2) << '\n';
    out.flush();
    if (!out) throw std::runtime_error("cannot write session file");
  }
  fs::rename(temp, path);
}

int main(int argc, char** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    const Pose example{-62.5055, -339.3638, 521.2677, -94.6331, 1.0131, -177.1989};
    const Quaternion q = to_quaternion(example, "fixed_xyz_euler_deg");
    const Quaternion expected{0.023067, -0.011975, 0.735009, -0.677559};
    for (int i = 0; i < 4; ++i)
      if (std::abs(q[i] - expected[i]) > 1e-6) return 1;
    const Quaternion rv = to_quaternion(Pose{0, 0, 0, 90, 0, 0}, "rotation_vector_deg");
    if (std::abs(rv[0] - std::sqrt(0.5)) > 1e-12 || std::abs(rv[1] - std::sqrt(0.5)) > 1e-12)
      return 1;
    std::cout << "offline quaternion self-test passed\n";
    return 0;
  }
  // Intentionally strict: no connection without all arguments and an explicit convention acknowledgment.
  if (argc != 11 || std::string(argv[1]) != "--session-dir" || std::string(argv[3]) != "--profile-yaml" ||
      std::string(argv[5]) != "--calibration-yaml" || std::string(argv[7]) != "--convention" ||
      std::string(argv[9]) != "--confirm-convention") {
    std::cerr << "Usage: handeye_sdk_capture --session-dir NEW_DIR --profile-yaml FILE "
                 "--calibration-yaml FILE "
                 "--convention fixed_xyz_euler_deg|rotation_vector_deg "
                 "--confirm-convention CONVENTION_INDEPENDENTLY_VERIFIED\n";
    return 2;
  }
  const fs::path session_dir = argv[2];
  const fs::path profile_path = argv[4];
  const fs::path calibration_path = argv[6];
  const std::string convention = argv[8];
  if (std::string(argv[10]) != "CONVENTION_INDEPENDENTLY_VERIFIED" ||
      (convention != "fixed_xyz_euler_deg" && convention != "rotation_vector_deg")) {
    std::cerr << "GetPose convention is not independently verified; refusing live capture\n";
    return 2;
  }
  if (fs::exists(session_dir)) {
    std::cerr << "Session directory already exists; refusing overwrite/resume\n";
    return 2;
  }
  bool ros_started = false;
  try {
    const YAML::Node calibration_config = YAML::LoadFile(calibration_path.string());
    const YAML::Node hand_eye = calibration_config["hand_eye"];
    if (hand_eye["robot_pose_convention_status"].as<std::string>() != "verified_for_handeye" ||
        hand_eye["robot_pose_convention"].as<std::string>() != convention)
      throw std::runtime_error("calibration.yaml has not verified this GetPose convention; no connection made");
    const YAML::Node config = YAML::LoadFile(profile_path.string());
    const YAML::Node camera_profile = config["profiles"]["handeye"];
    const std::string ip = config["camera"]["ip"].as<std::string>();
    const std::string serial = config["camera"]["serial"].as<std::string>();
    const std::string expected_user_set = camera_profile["device_user_set"].as<std::string>();
    const double exposure = camera_profile["scan_2d"]["exposure_time_ms"].as<double>();
    const std::string mode = camera_profile["scan_2d"]["exposure_mode"].as<std::string>();
    if (mode != "Timed" || !std::isfinite(exposure) || exposure <= 0)
      throw std::runtime_error("invalid handeye camera profile");

    mmind::eye::Camera camera;
    require_ok(camera.connect(ip), "camera.connect");
    struct Disconnect { mmind::eye::Camera& camera; ~Disconnect() { camera.disconnect(); } } disconnect{camera};
    mmind::eye::CameraInfo info;
    require_ok(camera.getCameraInfo(info), "camera.getCameraInfo");
    if (info.serialNumber != serial || info.ipAddress != ip)
      throw std::runtime_error("camera serial/IP mismatch");
    std::string selected_user_set, actual_mode;
    double actual_exposure = 0;
    auto& user_set = camera.currentUserSet();
    require_ok(user_set.getName(selected_user_set), "UserSet.getName");
    require_ok(user_set.getEnumValue("Scan2DExposureMode", actual_mode), "get exposure mode");
    require_ok(user_set.getFloatValue("Scan2DExposureTime", actual_exposure), "get exposure time");
    if (selected_user_set != expected_user_set || actual_mode != mode || std::abs(actual_exposure-exposure) > 0.01)
      throw std::runtime_error("camera runtime profile mismatch; use explicit profile apply first");

    rclcpp::init(argc, argv);
    ros_started = true;
    auto node = std::make_shared<rclcpp::Node>("autoweld_handeye_sdk_capture");
    auto client = node->create_client<dobot_msgs_v4::srv::GetPose>("/dobot_bringup_ros2/srv/GetPose");
    if (!client->wait_for_service(std::chrono::seconds(3)))
      throw std::runtime_error("read-only DOBOT GetPose service unavailable");

    mmind::eye::HandEyeCalibration calibration;
    require_ok(calibration.initializeCalibration(camera,
        mmind::eye::HandEyeCalibration::CameraMountingMode::EyeInHand,
        mmind::eye::HandEyeCalibration::CalibrationBoardModel::CGB_20), "initializeCalibration");
    fs::create_directories(session_dir);
    json session = {
      {"schema_version", 1}, {"session_id", session_dir.filename().string()},
      {"mounting", "eye_in_hand"}, {"board_model", "CGB_20"}, {"sdk_version", "2.6.0"},
      {"camera_serial", serial}, {"camera_firmware", info.firmwareVersion.toString()},
      {"device_user_set", selected_user_set}, {"camera_profile", profile_path.string()},
      {"robot_pose_convention", convention},
      {"robot_pose_convention_evidence", "operator asserted independent verification; see audit records"},
      {"created_utc", now_utc()}, {"samples", json::array()}
    };
    save_json(session_dir / "session.json", session);
    std::cout << "Read-only robot + SDK camera session ready. No automatic movement.\n";
    for (;;) {
      std::cout << "Enter: add one sample; c: calculate after >=15 successes; q: quit > " << std::flush;
      std::string command;
      if (!std::getline(std::cin, command) || command == "q") break;
      if (command == "c") {
        int count = 0;
        for (const auto& item : session["samples"]) if (item["sdk_detection"] == "success") ++count;
        if (count < 15) { std::cout << "Need >=15 successful samples\n"; continue; }
        mmind::eye::HandEyeCalibration::Transformation output;
        require_ok(calibration.calculateExtrinsics(camera, output), "calculateExtrinsics");
        json candidate = {{"status", "direction_unverified_validation_pending"},
                          {"sdk_output_direction", "unverified"},
                          {"raw_sdk_xyz_m_qw_qx_qy_qz", {output.x, output.y, output.z,
                                                         output.qW, output.qX, output.qY, output.qZ}},
                          {"created_utc", now_utc()}};
        save_json(session_dir / "candidate_raw.json", candidate);
        std::cout << "Raw candidate saved; independent validation required.\n";
        break;
      }
      if (!command.empty()) { std::cout << "Unknown command\n"; continue; }
      const Pose pose = get_tool0(node, client);
      const std::string pose_timestamp = now_utc();
      const Quaternion q = to_quaternion(pose, convention);
      mmind::eye::HandEyeCalibration::Transformation sdk_pose(
          pose[0], pose[1], pose[2], q[0], q[1], q[2], q[3]);
      mmind::eye::Color2DImage image;
      const auto status = calibration.addPoseAndDetect(camera, sdk_pose, image);
      const Pose pose_after = get_tool0(node, client);
      bool stable = true;
      for (int i = 0; i < 6; ++i)
        if (std::abs(pose_after[i] - pose[i]) > (i < 3 ? 0.5 : 0.2)) stable = false;
      const int index = session["samples"].size() + 1;
      std::string image_name;
      if (status.isOK() && image.isEmpty())
        throw std::runtime_error("SDK accepted sample but recognition image is empty; stop session");
      if (status.isOK() && !image.isEmpty()) {
        image_name = "FeatureRecognitionResult_" + std::to_string(index) + ".png";
        cv::Mat view(image.height(), image.width(), CV_8UC3, image.data());
        if (!cv::imwrite((session_dir / image_name).string(), view))
          throw std::runtime_error("SDK accepted sample but image write failed; stop session");
      }
      session["samples"].push_back({{"index", index}, {"timestamp_utc", now_utc()},
          {"phase", "calibration"}, {"robot_pose_source", "GetPose(user=0,tool=0)"},
          {"robot_pose_timestamp_utc", pose_timestamp},
          {"robot_raw_xyz_mm_rx_ry_rz_deg", pose}, {"robot_pose_convention", convention},
          {"robot_raw_after_capture", pose_after}, {"robot_stationary_check", stable},
          {"robot_quaternion_sdk_wxyz", q}, {"camera_serial", serial},
          {"device_user_set", selected_user_set}, {"camera_profile", profile_path.string()},
          {"board_model", "CGB_20"}, {"sdk_detection", status.isOK() ? "success" : "failure"},
          {"sdk_error_code", status.errorCode}, {"sdk_error_description", status.errorDescription},
          {"feature_image_path", image_name.empty() ? json(nullptr) : json(image_name)},
          {"point_camera_mm", nullptr}});
      save_json(session_dir / "session.json", session);
      std::cout << "sample " << index << ": " << (status.isOK() ? "success" : "failure") << "\n";
      if (!stable)
        throw std::runtime_error("robot pose changed during capture; SDK session is tainted and cannot be resumed");
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "handeye capture error: " << error.what() << '\n';
    if (ros_started && rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
