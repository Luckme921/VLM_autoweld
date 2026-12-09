// Explicit, operator-triggered Eye-In-Hand sampling. No robot control or motion APIs.
#include <area_scan_3d_camera/Camera.h>
#include <area_scan_3d_camera/HandEyeCalibration.h>
#include <dobot_msgs_v4/srv/get_pose.hpp>
#include <dobot_msgs_v4/srv/get_angle.hpp>
#include <dobot_msgs_v4/srv/robot_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <yaml-cpp/yaml.h>
#include <nlohmann/json.hpp>

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <ctime>
#include <cstring>
#include <thread>
#include <mutex>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <sys/wait.h>

namespace fs = std::filesystem;
using json = nlohmann::json;
using Pose = std::array<double, 6>;
using Quaternion = std::array<double, 4>; // SDK w,x,y,z

static void require_ok(const mmind::eye::ErrorStatus& status, const std::string& operation)
{
  if (!status.isOK())
    throw std::runtime_error(operation + ": code=" + std::to_string(status.errorCode) + " " + status.errorDescription);
}

struct BoardView {
  bool complete = false;
  int bright_circle_candidates = 0;
  std::vector<cv::Point2f> centers;
  std::string reason;
};

static BoardView inspect_complete_cgb020(const cv::Mat& color)
{
  BoardView result;
  if (color.empty()) {
    result.reason = "empty 2D image";
    return result;
  }
  cv::Mat gray, normalized;
  if (color.channels() == 3) cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);
  else if (color.channels() == 1) gray = color;
  else throw std::runtime_error("unsupported 2D image channel count");
  cv::normalize(gray, normalized, 0, 255, cv::NORM_MINMAX);
  cv::SimpleBlobDetector::Params params;
  params.filterByColor = true;
  params.blobColor = 255;
  params.filterByArea = true;
  params.minArea = 1500;
  params.maxArea = 30000;
  params.filterByCircularity = true;
  params.minCircularity = 0.7f;
  params.filterByConvexity = false;
  params.filterByInertia = false;
  const auto detector = cv::SimpleBlobDetector::create(params);
  std::vector<cv::KeyPoint> blobs;
  detector->detect(normalized, blobs);
  result.bright_circle_candidates = static_cast<int>(blobs.size());
  bool found = cv::findCirclesGrid(normalized, cv::Size(4, 5), result.centers,
                                   cv::CALIB_CB_ASYMMETRIC_GRID, detector);
  if (!found || result.centers.size() != 20) {
    result.centers.clear();
    found = cv::findCirclesGrid(normalized, cv::Size(4, 5), result.centers,
                                cv::CALIB_CB_ASYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING, detector);
  }
  // CGB-020 has three cross-marked discs. Blob circularity can discard them
  // even when all 20 white discs are fully visible. Use connected components
  // as a conservative visual fallback; SDK recognition is still required.
  if (!found || result.centers.size() != 20) {
    cv::Mat thresholded, labels, stats, centroids;
    const double otsu = cv::threshold(gray, thresholded, 0, 255,
                                      cv::THRESH_BINARY | cv::THRESH_OTSU);
    cv::threshold(gray, thresholded, std::max(40.0, otsu), 255, cv::THRESH_BINARY);
    const int count = cv::connectedComponentsWithStats(thresholded, labels, stats, centroids);
    const double area_scale = static_cast<double>(gray.cols) * gray.rows / (2400.0 * 1800.0);
    std::vector<double> areas;
    std::vector<cv::Point2f> component_centers;
    for (int i = 1; i < count; ++i) {
      const double area = stats.at<int>(i, cv::CC_STAT_AREA);
      const int width = stats.at<int>(i, cv::CC_STAT_WIDTH);
      const int height = stats.at<int>(i, cv::CC_STAT_HEIGHT);
      const int left = stats.at<int>(i, cv::CC_STAT_LEFT);
      const int top = stats.at<int>(i, cv::CC_STAT_TOP);
      if (area <= 2000.0 * area_scale || area >= 20000.0 * area_scale ||
          width < 1 || height < 1 ||
          static_cast<double>(width) / height < 0.65 ||
          static_cast<double>(width) / height > 1.55 ||
          left < 20 || top < 20 || left + width >= gray.cols - 20 ||
          top + height >= gray.rows - 20) continue;
      const float x = static_cast<float>(centroids.at<double>(i, 0));
      const float y = static_cast<float>(centroids.at<double>(i, 1));
      if (x < 20 || y < 20 || x >= gray.cols - 20 || y >= gray.rows - 20) continue;
      areas.push_back(area);
      component_centers.emplace_back(x, y);
    }
    result.bright_circle_candidates = static_cast<int>(component_centers.size());
    if (component_centers.size() == 20) {
      const auto [smallest, largest] = std::minmax_element(areas.begin(), areas.end());
      if (*largest / *smallest <= 2.2) {
        result.centers = std::move(component_centers);
        found = true;
        result.reason = "20 bright disc components; SDK recognition must also succeed";
      }
    }
  }
  result.complete = found && result.centers.size() == 20;
  if (result.complete) {
    for (const auto& center : result.centers) {
      if (center.x < 20 || center.y < 20 ||
          center.x >= color.cols - 20 || center.y >= color.rows - 20) {
        result.complete = false;
        result.reason = "circle center too close to image border";
        break;
      }
    }
    if (result.complete) {
      std::vector<double> nearest;
      nearest.reserve(result.centers.size());
      for (size_t i = 0; i < result.centers.size(); ++i) {
        double distance = std::numeric_limits<double>::infinity();
        for (size_t j = 0; j < result.centers.size(); ++j) {
          if (i == j) continue;
          distance = std::min(distance, cv::norm(result.centers[i] - result.centers[j]));
        }
        nearest.push_back(distance);
      }
      std::sort(nearest.begin(), nearest.end());
      const double spacing = nearest[nearest.size() / 2];
      const auto bounds_x = std::minmax_element(result.centers.begin(), result.centers.end(),
        [](const cv::Point2f& a, const cv::Point2f& b) { return a.x < b.x; });
      const auto bounds_y = std::minmax_element(result.centers.begin(), result.centers.end(),
        [](const cv::Point2f& a, const cv::Point2f& b) { return a.y < b.y; });
      const double minimum_margin = std::min({static_cast<double>(bounds_x.first->x),
        color.cols - static_cast<double>(bounds_x.second->x),
        static_cast<double>(bounds_y.first->y),
        color.rows - static_cast<double>(bounds_y.second->y)});
      // This checks space for the physical board outside the outermost discs,
      // not just whether all disc centers happen to be inside the image.
      if (!std::isfinite(spacing) || spacing <= 0 || minimum_margin < 1.25 * spacing) {
        result.complete = false;
        result.reason = "board outer margin too small; entire board may be clipped";
      }
    }
  } else {
    result.reason = "20 complete bright discs not detected; SDK sample not attempted";
  }
  return result;
}

static BoardView inspect_complete_cgb020(const mmind::eye::Color2DImage& image)
{
  if (image.width() <= 0 || image.height() <= 0) return {};
  const cv::Mat color(image.height(), image.width(), CV_8UC3,
                      const_cast<void*>(static_cast<const void*>(image.data())));
  return inspect_complete_cgb020(color);
}

static void save_board20_check(const fs::path& path,
                               const mmind::eye::Color2DImage& image,
                               const BoardView& board)
{
  const cv::Mat color(image.height(), image.width(), CV_8UC3,
                      const_cast<void*>(static_cast<const void*>(image.data())));
  cv::Mat annotated = color.clone();
  if (board.complete)
    cv::drawChessboardCorners(annotated, cv::Size(4, 5), board.centers, true);
  if (!cv::imwrite(path.string(), annotated))
    throw std::runtime_error("cannot save board20 check image: " + path.string());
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

static Pose parse_six_values(const std::string& reply, const std::string& name)
{
  std::smatch match;
  if (!std::regex_search(reply, match, std::regex(R"(\{([^{}]+)\})")))
    throw std::runtime_error(name + " response has no brace list: " + reply);
  std::istringstream values(match[1].str());
  Pose pose{};
  for (double& value : pose) {
    if (!(values >> value) || !std::isfinite(value))
      throw std::runtime_error(name + " response does not contain six finite values");
    if (&value != &pose.back() && values.get() != ',')
      throw std::runtime_error(name + " response comma missing");
  }
  if (values.peek() != std::char_traits<char>::eof())
    throw std::runtime_error(name + " response has extra values");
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
  return parse_six_values(response->robot_return, "GetPose");
}

static Pose get_angles(const rclcpp::Node::SharedPtr& node,
                       const rclcpp::Client<dobot_msgs_v4::srv::GetAngle>::SharedPtr& client)
{
  auto future = client->async_send_request(std::make_shared<dobot_msgs_v4::srv::GetAngle::Request>());
  if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(5)) != rclcpp::FutureReturnCode::SUCCESS)
    throw std::runtime_error("GetAngle timed out");
  const auto response = future.get();
  if (!response || response->res != 0)
    throw std::runtime_error("GetAngle returned nonzero res");
  return parse_six_values(response->robot_return, "GetAngle");
}

static std::string robot_mode(const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<dobot_msgs_v4::srv::RobotMode>::SharedPtr& client)
{
  auto future = client->async_send_request(std::make_shared<dobot_msgs_v4::srv::RobotMode::Request>());
  if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(5)) != rclcpp::FutureReturnCode::SUCCESS)
    throw std::runtime_error("RobotMode timed out");
  const auto response = future.get();
  if (!response || response->res != 0)
    throw std::runtime_error("RobotMode returned nonzero res");
  return response->robot_return;
}

static double translation_delta_mm(const Pose& a, const Pose& b)
{
  return std::hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2]);
}

static double rotation_delta_deg(const Pose& a, const Pose& b, const std::string& convention)
{
  const auto qa = to_quaternion(a, convention);
  const auto qb = to_quaternion(b, convention);
  double dot = 0;
  for (int i = 0; i < 4; ++i) dot += qa[i]*qb[i];
  return 2.0 * std::acos(std::min(1.0, std::abs(dot))) * 180.0 / M_PI;
}

static double max_joint_delta_deg(const Pose& a, const Pose& b)
{
  double result = 0;
  for (int i = 0; i < 6; ++i) result = std::max(result, std::abs(a[i]-b[i]));
  return result;
}

static std::array<double, 3> relative_rotation_axis(const Pose& a, const Pose& b,
                                                    const std::string& convention)
{
  const auto p = to_quaternion(a, convention), q = to_quaternion(b, convention);
  const std::array<double, 3> vector{
    p[0]*q[1]-p[1]*q[0]-p[2]*q[3]+p[3]*q[2],
    p[0]*q[2]+p[1]*q[3]-p[2]*q[0]-p[3]*q[1],
    p[0]*q[3]-p[1]*q[2]+p[2]*q[1]-p[3]*q[0]};
  const double length = std::hypot(vector[0], vector[1], vector[2]);
  if (length < 1e-9) return {0, 0, 0};
  return {vector[0]/length, vector[1]/length, vector[2]/length};
}

static bool stationary(const Pose& pose_a, const Pose& pose_b, const Pose& joint_a,
                       const Pose& joint_b, const std::string& convention)
{
  return translation_delta_mm(pose_a, pose_b) <= 0.5 &&
         rotation_delta_deg(pose_a, pose_b, convention) <= 0.2 &&
         max_joint_delta_deg(joint_a, joint_b) <= 0.2;
}

static json tool0_matrix_m(const Pose& pose, const Quaternion& q)
{
  const double w=q[0], x=q[1], y=q[2], z=q[3];
  return json::array({
    json::array({1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), pose[0]/1000}),
    json::array({2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), pose[1]/1000}),
    json::array({2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), pose[2]/1000}),
    json::array({0, 0, 0, 1})});
}

static int accepted_count(const json& session)
{
  int count = 0;
  for (const auto& item : session["samples"])
    if (item.value("counted_for_solver", false)) ++count;
  return count;
}

static bool sdk_sample_acceptable(bool sdk_success, bool image_present, bool same_robot_mode,
                                  bool pose_and_joint_stationary, bool feedback_stationary)
{
  return sdk_success && image_present && same_robot_mode &&
         pose_and_joint_stationary && feedback_stationary;
}

static void save_image(const fs::path& path, const mmind::eye::Color2DImage& image)
{
  if (image.isEmpty()) throw std::runtime_error("SDK returned an empty recognition image");
  static_assert(sizeof(mmind::eye::ColorBGR) == 3, "SDK BGR pixel layout changed");
  cv::Mat view(static_cast<int>(image.height()), static_cast<int>(image.width()), CV_8UC3);
  std::memcpy(view.data, image.data(), image.height() * image.width() * sizeof(mmind::eye::ColorBGR));
  if (!cv::imwrite(path.string(), view))
    throw std::runtime_error("cannot save recognition image: " + path.string());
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

static void save_yaml_new(const fs::path& path, const YAML::Node& data)
{
  if (fs::exists(path)) throw std::runtime_error("candidate already exists; refusing overwrite");
  const fs::path temp = path.string() + ".tmp";
  YAML::Emitter emitter;
  emitter << data;
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    if (!out || !(out << emitter.c_str() << '\n'))
      throw std::runtime_error("cannot write candidate YAML");
    out.flush();
    if (!out) throw std::runtime_error("cannot flush candidate YAML");
  }
  fs::rename(temp, path);
}

struct CameraLock {
  int fd{-1};
  CameraLock()
  {
    const auto path = "/tmp/autoweld_camera_sdk_" + std::to_string(getuid()) + ".lock";
    fd = open(path.c_str(), O_CREAT | O_RDWR, 0600);
    if (fd < 0)
      throw std::runtime_error("cannot open AutoWeld camera SDK lock");
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
      close(fd);
      fd = -1;
      throw std::runtime_error("another AutoWeld camera process owns the SDK lock");
    }
  }
  ~CameraLock() { if (fd >= 0) { flock(fd, LOCK_UN); close(fd); } }
};

// The vendor driver publishes actual joint feedback at about 10 Hz. Observe the
// entire SDK call; two endpoint GetPose readings alone cannot detect a move-back.
class JointMotionMonitor {
public:
  JointMotionMonitor()
  {
    node_ = std::make_shared<rclcpp::Node>("autoweld_handeye_joint_monitor");
    subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (!active_) return;
        static const std::array<std::string, 6> expected_names{
          "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
        if (msg->position.size() < 6 || msg->name.size() < 6) { gap_ = true; return; }
        for (int i = 0; i < 6; ++i)
          if (msg->name[i] != expected_names[i] || !std::isfinite(msg->position[i])) {
            gap_ = true;
            return;
          }
        const auto now = std::chrono::steady_clock::now();
        if (count_ && now - last_ > std::chrono::milliseconds(500)) gap_ = true;
        last_ = now;
        ++count_;
        for (int i = 0; i < 6; ++i)
          if (std::abs(msg->position[i] * 180.0 / M_PI - baseline_[i]) > 0.2)
            moved_ = true;
      });
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
  }
  ~JointMotionMonitor()
  {
    executor_.cancel();
    if (thread_.joinable()) thread_.join();
  }
  void begin(const Pose& joints)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    baseline_ = joints;
    started_ = std::chrono::steady_clock::now();
    last_ = started_;
    count_ = 0;
    moved_ = false;
    gap_ = false;
    active_ = true;
  }
  json finish()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    active_ = false;
    const bool fresh = count_ >= 2 && !gap_ &&
      std::chrono::steady_clock::now() - last_ <= std::chrono::milliseconds(500) &&
      last_ - started_ >= std::chrono::milliseconds(100);
    return {{"observed_joint_messages", count_}, {"feedback_fresh", fresh},
            {"movement_observed", moved_}, {"stationary", fresh && !moved_}};
  }
private:
  std::mutex mutex_;
  Pose baseline_{};
  bool active_{false}, moved_{false}, gap_{false};
  size_t count_{0};
  std::chrono::steady_clock::time_point started_{}, last_{};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

int main(int argc, char** argv)
{
  if (argc == 3 && std::string(argv[1]) == "--check-board-image") {
    const cv::Mat image = cv::imread(argv[2], cv::IMREAD_COLOR);
    const auto board = inspect_complete_cgb020(image);
    std::cout << "complete_20_circle_grid=" << (board.complete ? "true" : "false")
              << " bright_circle_candidates=" << board.bright_circle_candidates
              << " reason=" << board.reason << '\n';
    return board.complete ? 0 : 2;
  }
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    cv::Mat complete_board = cv::Mat::zeros(550, 600, CV_8UC3);
    for (int row = 0; row < 5; ++row)
      for (int column = 0; column < 4; ++column)
        cv::circle(complete_board, cv::Point(120 + 90*column + 45*(row % 2), 110 + 70*row),
                   25, cv::Scalar(255, 255, 255), cv::FILLED);
    if (!inspect_complete_cgb020(complete_board).complete) return 1;
    if (inspect_complete_cgb020(complete_board(cv::Rect(0, 0, 600, 440))).complete) return 1;
    cv::circle(complete_board, cv::Point(120, 110), 28, cv::Scalar(0, 0, 0), cv::FILLED);
    if (inspect_complete_cgb020(complete_board).complete) return 1;
    const Pose example{-62.5055, -339.3638, 521.2677, -94.6331, 1.0131, -177.1989};
    const Quaternion q = to_quaternion(example, "fixed_xyz_euler_deg");
    const Quaternion expected{0.023067, -0.011975, 0.735009, -0.677559};
    for (int i = 0; i < 4; ++i)
      if (std::abs(q[i] - expected[i]) > 1e-6) return 1;
    const Quaternion rv = to_quaternion(Pose{0, 0, 0, 90, 0, 0}, "rotation_vector_deg");
    if (std::abs(rv[0] - std::sqrt(0.5)) > 1e-12 || std::abs(rv[1] - std::sqrt(0.5)) > 1e-12)
      return 1;
    const Pose zero{};
    if (!stationary(zero, zero, zero, zero, "fixed_xyz_euler_deg") ||
        stationary(zero, Pose{1, 0, 0, 0, 0, 0}, zero, zero, "fixed_xyz_euler_deg") ||
        stationary(zero, zero, zero, Pose{0, 0, 0, 0.3, 0, 0}, "fixed_xyz_euler_deg"))
      return 1;
    if (!sdk_sample_acceptable(true, true, true, true, true) ||
        sdk_sample_acceptable(false, true, true, true, true) ||
        sdk_sample_acceptable(true, true, true, false, true) ||
        sdk_sample_acceptable(true, true, true, true, false))
      return 1;
    std::cout << "offline quaternion self-test passed\n";
    return 0;
  }
  // Intentionally strict: no connection without all arguments and an explicit convention acknowledgment.
  if (argc != 13 || std::string(argv[1]) != "--session-dir" || std::string(argv[3]) != "--profile-yaml" ||
      std::string(argv[5]) != "--calibration-yaml" || std::string(argv[7]) != "--convention" ||
      std::string(argv[9]) != "--confirm-convention" || std::string(argv[11]) != "--pose-library") {
    std::cerr << "Usage: handeye_sdk_capture --session-dir NEW_DIR --profile-yaml FILE "
                 "--calibration-yaml FILE "
                 "--convention fixed_xyz_euler_deg|rotation_vector_deg "
                 "--confirm-convention CONVENTION_INDEPENDENTLY_VERIFIED --pose-library DIR\n";
    return 2;
  }
  const fs::path session_dir = argv[2];
  const fs::path profile_path = argv[4];
  const fs::path calibration_path = argv[6];
  const fs::path pose_library = argv[12];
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

    CameraLock camera_lock;
    mmind::eye::Camera camera;
    require_ok(camera.connect(ip), "camera.connect");
    struct Disconnect { mmind::eye::Camera& camera; ~Disconnect() { camera.disconnect(); } } disconnect{camera};
    mmind::eye::CameraInfo info;
    require_ok(camera.getCameraInfo(info), "camera.getCameraInfo");
    if (info.serialNumber != serial || info.ipAddress != ip ||
        info.model != config["camera"]["model"].as<std::string>())
      throw std::runtime_error("camera model/serial/IP mismatch");
    std::string selected_user_set, actual_mode;
    double actual_exposure = 0;
    require_ok(camera.currentUserSet().getName(selected_user_set), "UserSet.getName");
    if (selected_user_set != expected_user_set) {
      require_ok(camera.userSetManager().selectUserSet(expected_user_set), "select handeye UserSet");
      require_ok(camera.currentUserSet().getName(selected_user_set), "readback UserSet");
    }
    if (selected_user_set != expected_user_set)
      throw std::runtime_error("handeye UserSet readback mismatch");
    auto& user_set = camera.currentUserSet();
    require_ok(user_set.getEnumValue("Scan2DExposureMode", actual_mode), "read exposure mode");
    if (actual_mode != mode)
      require_ok(user_set.setEnumValue("Scan2DExposureMode", mode), "set runtime exposure mode");
    require_ok(user_set.getEnumValue("Scan2DExposureMode", actual_mode), "readback exposure mode");
    if (actual_mode != mode)
      throw std::runtime_error("exposure mode readback mismatch");
    require_ok(user_set.getFloatValue("Scan2DExposureTime", actual_exposure), "read exposure time");
    if (std::abs(actual_exposure-exposure) > 0.01)
      require_ok(user_set.setFloatValue("Scan2DExposureTime", exposure), "set runtime exposure time");
    require_ok(user_set.getFloatValue("Scan2DExposureTime", actual_exposure), "readback exposure time");
    if (std::abs(actual_exposure-exposure) > 0.01)
      throw std::runtime_error("exposure time readback mismatch");

    // Keep the hand-eye camera settings in the same YAML as normal captures.
    // Optional values are applied only when explicitly configured; every write is read back.
    const auto configured = [](const YAML::Node& value) {
      return value && !value.IsNull() && !(value.IsScalar() && value.as<std::string>() == "TBD");
    };
    json optional_parameters = json::object();
    const auto apply_enum = [&](const YAML::Node& value, const char* name) {
      if (!configured(value)) return;
      const std::string expected = value.as<std::string>();
      std::string before, after;
      require_ok(user_set.getEnumValue(name, before), std::string("read ") + name);
      if (before != expected) require_ok(user_set.setEnumValue(name, expected), std::string("set ") + name);
      require_ok(user_set.getEnumValue(name, after), std::string("readback ") + name);
      if (after != expected) throw std::runtime_error(std::string(name) + " readback mismatch");
      optional_parameters[name] = after;
    };
    const auto apply_float = [&](const YAML::Node& value, const char* name) {
      if (!configured(value)) return;
      const double expected = value.as<double>();
      if (!std::isfinite(expected)) throw std::runtime_error(std::string(name) + " is not finite");
      double before = 0, after = 0;
      require_ok(user_set.getFloatValue(name, before), std::string("read ") + name);
      if (std::abs(before - expected) > 0.01)
        require_ok(user_set.setFloatValue(name, expected), std::string("set ") + name);
      require_ok(user_set.getFloatValue(name, after), std::string("readback ") + name);
      if (std::abs(after - expected) > 0.01) throw std::runtime_error(std::string(name) + " readback mismatch");
      optional_parameters[name] = after;
    };
    apply_float(camera_profile["scan_3d"]["gain_db"], "Scan3DGain");
    apply_enum(camera_profile["projector"]["fringe_coding_mode"], "ProjectorFringeCodingMode");
    const auto sequence = camera_profile["scan_3d"]["exposure_sequence_ms"];
    if (configured(sequence)) {
      const auto expected = sequence.as<std::vector<double>>();
      if (expected.empty() || expected.size() > 2)
        throw std::runtime_error("3D exposure sequence must have one or two values");
      std::vector<double> before, after;
      require_ok(user_set.getFloatArrayValue("Scan3DExposureSequence", before), "read 3D exposure sequence");
      if (before != expected)
        require_ok(user_set.setFloatArrayValue("Scan3DExposureSequence", expected), "set 3D exposure sequence");
      require_ok(user_set.getFloatArrayValue("Scan3DExposureSequence", after), "readback 3D exposure sequence");
      if (after.size() != expected.size()) throw std::runtime_error("3D exposure sequence length mismatch");
      for (size_t i = 0; i < after.size(); ++i)
        if (std::abs(after[i] - expected[i]) > 0.01)
          throw std::runtime_error("3D exposure sequence readback mismatch");
      optional_parameters["Scan3DExposureSequence"] = after;
    }
    apply_enum(camera_profile["projector"]["power_level"], "ProjectorPowerLevel");
    apply_enum(camera_profile["projector"]["processing_mode"], "ProjectorProcessingMode");
    apply_enum(camera_profile["point_cloud"]["surface_smoothing"], "PointCloudSurfaceSmoothing");

    rclcpp::init(argc, argv);
    ros_started = true;
    auto node = std::make_shared<rclcpp::Node>("autoweld_handeye_sdk_capture");
    auto client = node->create_client<dobot_msgs_v4::srv::GetPose>("/dobot_bringup_ros2/srv/GetPose");
    auto angle_client = node->create_client<dobot_msgs_v4::srv::GetAngle>("/dobot_bringup_ros2/srv/GetAngle");
    auto mode_client = node->create_client<dobot_msgs_v4::srv::RobotMode>("/dobot_bringup_ros2/srv/RobotMode");
    if (!client->wait_for_service(std::chrono::seconds(3)) ||
        !angle_client->wait_for_service(std::chrono::seconds(3)) ||
        !mode_client->wait_for_service(std::chrono::seconds(3)))
      throw std::runtime_error("read-only DOBOT GetPose/GetAngle/RobotMode service unavailable");
    const auto starting_mode = robot_mode(node, mode_client);
    JointMotionMonitor motion_monitor;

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
      {"robot_mode_at_start", starting_mode},
      {"camera_parameters", {{"Scan2DExposureMode", actual_mode}, {"Scan2DExposureTime_ms", actual_exposure},
                              {"optional_readback", optional_parameters}, {"saved_to_device", false}}},
      {"sdk_state", "active_not_resumable"}, {"created_utc", now_utc()}, {"samples", json::array()}
    };
    save_json(session_dir / "session.json", session);
    std::cout << "AutoWeld Hand-Eye Calibration: camera and read-only robot connected; board CGB-020.\n"
              << "Move only with your own MoveIt session; keep the board fixed. Target: 20 valid poses.\n";
    int preview_index = 0;
    std::string selected_reference_session;
    for (;;) {
      std::cout << "Accepted " << accepted_count(session) << "/20; next attempt "
                << session["samples"].size()+1
                << ". v=preview; Enter=capture; h=history; s=select session; r=replay pose; k=coverage; c=calculate; q=quit > " << std::flush;
      std::string command;
      if (!std::getline(std::cin, command) || command == "q") break;
      if (command == "l") {
        std::cout << session["samples"].dump(2) << '\n';
        continue;
      }
      if (command == "h") {
        if (!fs::exists(pose_library)) {
          std::cout << "No historical pose references yet. No robot motion is sent.\n";
          continue;
        }
        int shown = 0;
        for (const auto& item : fs::directory_iterator(pose_library)) {
          if (!item.is_directory() || !fs::is_regular_file(item.path() / "pose.json")) continue;
          try {
            std::ifstream stream(item.path() / "pose.json");
            const json reference = json::parse(stream);
            if (reference.value("detection_status", "") != "accepted_reference_only_not_a_new_sample") continue;
            const std::string source_session = fs::path(reference.at("source_session").get<std::string>()).filename().string();
            if (!selected_reference_session.empty() && source_session != selected_reference_session) continue;
            std::cout << "session=" << source_session << " ";
            std::cout << reference.at("pose_id").get<std::string>()
                      << " joints_deg=" << reference.at("actual_joint_angles_deg")
                      << " Tool0=" << reference.at("robot_raw_xyz_mm_rx_ry_rz_deg")
                      << " image=" << reference.at("reference_image") << '\n';
            ++shown;
          } catch (const std::exception& error) {
            std::cout << "Invalid historical reference " << item.path() << ": " << error.what() << '\n';
          }
        }
        if (!shown) std::cout << "No valid historical pose references. No robot motion is sent.\n";
        continue;
      }
      if (command == "s") {
        if (!selected_reference_session.empty()) {
          std::cout << "Reference session is locked to " << selected_reference_session << " for this run.\n";
          continue;
        }
        std::cout << "Exact previous session ID (see h; blank cancels): " << std::flush;
        std::string chosen;
        if (!std::getline(std::cin, chosen) || chosen.empty()) continue;
        if (!std::regex_match(chosen, std::regex("[A-Za-z0-9_-]{1,80}"))) {
          std::cout << "Invalid session ID.\n"; continue;
        }
        bool found = false;
        if (fs::exists(pose_library)) for (const auto& item : fs::directory_iterator(pose_library)) {
          if (!item.is_directory() || !fs::is_regular_file(item.path() / "pose.json")) continue;
          try {
            std::ifstream stream(item.path() / "pose.json");
            const json reference = json::parse(stream);
            if (reference.value("detection_status", "") == "accepted_reference_only_not_a_new_sample" &&
                fs::path(reference.at("source_session").get<std::string>()).filename() == chosen &&
                reference.value("camera_serial", "") == serial && reference.value("board_model", "") == "CGB_20") {
              found = true; break;
            }
          } catch (const std::exception&) {}
        }
        if (!found) { std::cout << "No matching historical session for this camera and board.\n"; continue; }
        selected_reference_session = chosen;
        session["replay_reference_session_id"] = chosen;
        save_json(session_dir / "session.json", session);
        std::cout << "Locked historical session: " << chosen << ". Only its poses may be replayed.\n";
        continue;
      }
      if (command == "v") {
        const fs::path preview_dir = session_dir / "previews" /
          ("preview_" + std::to_string(++preview_index));
        fs::create_directories(preview_dir);
        json preview = {{"timestamp_utc", now_utc()}, {"status", "incomplete"},
                        {"counted_for_solver", false}, {"sdk_add_called", false},
                        {"image_note", "raw capture2D and SDK testRecognition are separate captures"}};
        const Pose first_pose = get_tool0(node, client);
        const Pose first_joint = get_angles(node, angle_client);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const Pose pose = get_tool0(node, client);
        const Pose joints = get_angles(node, angle_client);
        preview["robot_raw_xyz_mm_rx_ry_rz_deg"] = pose;
        preview["actual_joint_angles_deg"] = joints;
        if (!stationary(first_pose, pose, first_joint, joints, convention)) {
          preview["status"] = "robot_not_stationary";
          save_json(preview_dir / "preview.json", preview);
          std::cout << "Preview stopped: robot not stationary; no sample added.\n";
          continue;
        }
        motion_monitor.begin(joints);
        mmind::eye::Frame2D raw_frame;
        const auto raw_status = camera.capture2D(raw_frame);
        mmind::eye::Color2DImage recognized;
        mmind::eye::ErrorStatus test_status(
          mmind::eye::ErrorStatus::MMIND_STATUS_NO_DATA_ERROR, "2D capture failed");
        if (raw_status.isOK() && !raw_frame.isEmpty()) {
          const auto raw_image = raw_frame.getColorImage();
          save_image(preview_dir / "raw_2d.png", raw_image);
          preview["raw_2d_image"] = (preview_dir / "raw_2d.png").string();
          const auto board = inspect_complete_cgb020(raw_image);
          preview["complete_20_circle_grid"] = board.complete;
          preview["bright_circle_candidates"] = board.bright_circle_candidates;
          preview["board_check_reason"] = board.reason;
          save_board20_check(preview_dir / "board20_check.png", raw_image, board);
          preview["board20_check_image"] = (preview_dir / "board20_check.png").string();
          test_status = calibration.testRecognition(camera, recognized);
        }
        preview["recognition_error_code"] = test_status.errorCode;
        preview["recognition_error_description"] = test_status.errorDescription;
        const Pose after_pose = get_tool0(node, client);
        const Pose after_joints = get_angles(node, angle_client);
        preview["robot_raw_after_preview"] = after_pose;
        preview["joint_angles_after_preview_deg"] = after_joints;
        preview["joint_monitor"] = motion_monitor.finish();
        const bool still = stationary(pose, after_pose, joints, after_joints, convention) &&
                           preview["joint_monitor"]["stationary"].get<bool>();
        if (!recognized.isEmpty()) {
          save_image(preview_dir / "recognition.png", recognized);
          preview["recognition_image"] = (preview_dir / "recognition.png").string();
        }
        preview["status"] = !still ? "robot_moved_during_preview" :
          (test_status.isOK() && !recognized.isEmpty()
            ? "sdk_recognized_operator_inspect_image"
            : "sdk_board_not_recognized");
        save_json(preview_dir / "preview.json", preview);
        std::cout << "Preview: " << preview["status"]
                  << "; bright-circle candidates=" << preview.value("bright_circle_candidates", 0)
                  << "; images: " << preview_dir
                  << "; accepted samples: " << accepted_count(session) << "/20. "
                  << "SDK recognition controls acceptance; inspect its image. Enter takes a NEW image.\n";
        continue;
      }
      if (command == "k") {
        std::cout << "Accepted samples: " << accepted_count(session) << "; attempts: "
                  << session["samples"].size() << ". SDK minimum 15; target 20.\n";
        double min_mm = INFINITY, min_deg = INFINITY;
        for (size_t i = 0; i < session["samples"].size(); ++i) {
          const auto& a = session["samples"][i];
          if (!a.value("counted_for_solver", false)) continue;
          for (size_t j = i+1; j < session["samples"].size(); ++j) {
            const auto& b = session["samples"][j];
            if (!b.value("counted_for_solver", false)) continue;
            const Pose pa = a["robot_raw_xyz_mm_rx_ry_rz_deg"].get<Pose>();
            const Pose pb = b["robot_raw_xyz_mm_rx_ry_rz_deg"].get<Pose>();
            min_mm = std::min(min_mm, translation_delta_mm(pa, pb));
            min_deg = std::min(min_deg, rotation_delta_deg(pa, pb, convention));
          }
        }
        if (std::isfinite(min_mm)) std::cout << "Nearest accepted pair: translation " << min_mm
                                               << " mm, rotation " << min_deg << " deg (independent minima).\n";
        std::vector<Pose> accepted;
        for (const auto& item : session["samples"])
          if (item.value("counted_for_solver", false))
            accepted.push_back(item["robot_raw_xyz_mm_rx_ry_rz_deg"].get<Pose>());
        if (accepted.size() >= 3) {
          const auto first = relative_rotation_axis(accepted[0], accepted[1], convention);
          bool axes_similar = true;
          for (size_t i = 2; i < accepted.size(); ++i) {
            const auto axis = relative_rotation_axis(accepted[0], accepted[i], convention);
            const double dot = std::abs(first[0]*axis[0]+first[1]*axis[1]+first[2]*axis[2]);
            if (dot < 0.95) axes_similar = false;
          }
          std::cout << "Rotation axes relative to first pose: "
                    << (axes_similar ? "mostly parallel; seek another safe direction" : "multiple directions observed")
                    << " (diagnostic only).\n";
        }
        continue;
      }
      if (command == "c") {
        const int count = accepted_count(session);
        if (count < 15) { std::cout << "Need >=15 accepted samples\n"; continue; }
        if (session["sdk_state"] != "active_not_resumable")
          throw std::runtime_error("SDK state tainted; calculation forbidden");
        std::cout << "Calculate candidate from " << count << " accepted samples? type YES > " << std::flush;
        std::string confirmation;
        if (!std::getline(std::cin, confirmation) || confirmation != "YES") continue;
        mmind::eye::HandEyeCalibration::Transformation output;
        require_ok(calibration.calculateExtrinsics(camera, output), "calculateExtrinsics");
        YAML::Node candidate;
        candidate["status"] = "candidate_only_direction_unverified_accuracy_unverified";
        candidate["sdk_output_direction"] = "unverified";
        candidate["accepted_sample_count"] = count;
        candidate["session_id"] = session["session_id"].get<std::string>();
        candidate["translation_unit"] = "m";
        candidate["quaternion_order"] = "wxyz";
        candidate["raw_sdk_xyz_m_qw_qx_qy_qz"] = std::vector<double>{output.x, output.y, output.z,
          output.qW, output.qX, output.qY, output.qZ};
        candidate["created_utc"] = now_utc();
        save_yaml_new(session_dir / "candidate.yaml", candidate);
        session["sdk_state"] = "solved_not_resumable";
        save_json(session_dir / "session.json", session);
        std::cout << "Raw candidate saved: " << (session_dir / "candidate.yaml") << '\n'
                  << "SDK raw [x,y,z m, qW,qX,qY,qZ]: " << output.toString() << '\n'
                  << "Candidate only; direction and accuracy unverified. Do not use for robot motion.\n";
        break;
      }
      if (command == "r") {
        if (selected_reference_session.empty()) {
          std::cout << "Select exactly one historical session with s first; no replay requested.\n";
          continue;
        }
        std::cout << "Historical pose ID (h lists references; blank cancels): " << std::flush;
        std::string pose_id;
        if (!std::getline(std::cin, pose_id) || pose_id.empty()) continue;
        const fs::path helper = fs::path(argv[0]).parent_path() / "handeye_replay_pose";
        const pid_t child = fork();
        if (child == 0) {
          execl(helper.c_str(), helper.c_str(), pose_id.c_str(), "--library", pose_library.c_str(),
                "--reference-session", selected_reference_session.c_str(),
                "--execute", static_cast<char*>(nullptr));
          _exit(127);
        }
        if (child < 0) { std::cout << "Could not launch replay helper.\n"; continue; }
        int status = 0;
        if (waitpid(child, &status, 0) < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
          std::cout << "Replay cancelled or failed; no camera sample added.\n";
          continue;
        }
        std::cout << "Pose reached. Check camera view with v, then press Enter to capture a NEW sample.\n";
        continue;
      }
      if (!command.empty()) { std::cout << "Unknown command\n"; continue; }
      const int index = session["samples"].size() + 1;
      std::ostringstream dirname;
      dirname << "sample_" << std::setw(3) << std::setfill('0') << index;
      const fs::path sample_dir = session_dir / "samples" / dirname.str();
      fs::create_directories(sample_dir);
      json record = {{"index", index}, {"phase", "calibration"}, {"timestamp_utc", now_utc()},
                     {"camera_serial", serial}, {"camera_profile", profile_path.string()},
                     {"camera_parameters", session["camera_parameters"]}, {"board_model", "CGB_20"},
                     {"robot_pose_source", "GetPose(user=0,tool=0)"}, {"robot_pose_convention", convention},
                     {"counted_for_solver", false}, {"status", "incomplete"}};
      session["samples"].push_back(record);
      save_json(session_dir / "session.json", session);
      const auto finish = [&](const std::string& reason) {
        record["status"] = reason;
        session["samples"].back() = record;
        save_json(sample_dir / "sample.json", record);
        save_json(session_dir / "session.json", session);
        std::cout << "attempt " << index << ": " << reason << "; accepted " << accepted_count(session) << "/20\n";
      };
      const Pose first_pose = get_tool0(node, client);
      const Pose first_joint = get_angles(node, angle_client);
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      const Pose pose = get_tool0(node, client);
      const Pose joints = get_angles(node, angle_client);
      const std::string mode_before = robot_mode(node, mode_client);
      const std::string pose_timestamp = now_utc();
      record["robot_raw_before_check"] = first_pose;
      record["joint_angles_before_check_deg"] = first_joint;
      record["robot_raw_xyz_mm_rx_ry_rz_deg"] = pose;
      record["actual_joint_angles_deg"] = joints;
      record["robot_mode_before"] = mode_before;
      record["robot_pose_timestamp_utc"] = pose_timestamp;
      const Quaternion q = to_quaternion(pose, convention);
      record["robot_quaternion_sdk_wxyz"] = q;
      record["robot_T_base_Tool0_m"] = tool0_matrix_m(pose, q);
      record["precheck_translation_delta_mm"] = translation_delta_mm(first_pose, pose);
      record["precheck_rotation_delta_deg"] = rotation_delta_deg(first_pose, pose, convention);
      record["precheck_max_joint_delta_deg"] = max_joint_delta_deg(first_joint, joints);
      if (!stationary(first_pose, pose, first_joint, joints, convention)) {
        finish("failed_robot_not_stationary_before_capture");
        continue;
      }
      for (const auto& previous : session["samples"]) {
        if (!previous.value("counted_for_solver", false)) continue;
        const Pose prior = previous["robot_raw_xyz_mm_rx_ry_rz_deg"].get<Pose>();
        if (translation_delta_mm(prior, pose) < 5.0 &&
            rotation_delta_deg(prior, pose, convention) < 3.0) {
          std::cout << "Warning: near an accepted pose; this is a diversity hint, not an automatic rejection.\n";
          record["near_duplicate_warning"] = true;
          break;
        }
      }
      mmind::eye::Color2DImage test_image;
      motion_monitor.begin(joints);
      mmind::eye::Frame2D raw_frame;
      const auto raw_status = camera.capture2D(raw_frame);
      record["raw_2d_error_code"] = raw_status.errorCode;
      record["raw_2d_error_description"] = raw_status.errorDescription;
      if (raw_status.isOK() && !raw_frame.isEmpty()) {
        const auto raw_image = raw_frame.getColorImage();
        save_image(sample_dir / "raw_2d_before_sdk_add.png", raw_image);
        record["raw_2d_image"] = (sample_dir / "raw_2d_before_sdk_add.png").string();
        record["raw_2d_note"] = "separate capture2D call before SDK add; not the exact addPoseAndDetect image";
        const auto board = inspect_complete_cgb020(raw_image);
        record["complete_20_circle_grid_precheck"] = board.complete;
        record["bright_circle_candidates_precheck"] = board.bright_circle_candidates;
        record["board_check_reason"] = board.reason;
        save_board20_check(sample_dir / "board20_check.png", raw_image, board);
        record["board20_check_image"] = (sample_dir / "board20_check.png").string();
        // Diagnostic only. The vendor SDK decides whether this board pose is
        // recognized; our heuristic must never override its result.
      }
      mmind::eye::ErrorStatus test_status(
        mmind::eye::ErrorStatus::MMIND_STATUS_NO_DATA_ERROR, "not run because raw 2D capture failed");
      if (raw_status.isOK() && !raw_frame.isEmpty())
        test_status = calibration.testRecognition(camera, test_image);
      record["test_recognition_error_code"] = test_status.errorCode;
      record["test_recognition_error_description"] = test_status.errorDescription;
      const Pose after_test_pose = get_tool0(node, client);
      const Pose after_test_joints = get_angles(node, angle_client);
      record["test_joint_monitor"] = motion_monitor.finish();
      if (!stationary(pose, after_test_pose, joints, after_test_joints, convention) ||
          !record["test_joint_monitor"]["stationary"].get<bool>()) {
        finish("failed_stationarity_or_joint_feedback_during_test_recognition");
        continue;
      }
      if (!raw_status.isOK() || raw_frame.isEmpty()) {
        finish("failed_raw_2d_capture");
        continue;
      }
      if (!test_status.isOK() || test_image.isEmpty()) {
        finish("failed_board_recognition_precheck");
        continue;
      }
      save_image(sample_dir / "recognition_precheck.png", test_image);
      record["recognition_precheck_image"] = (sample_dir / "recognition_precheck.png").string();
      const Pose sdk_pose_raw = get_tool0(node, client);
      const Pose sdk_joints_before = get_angles(node, angle_client);
      if (!stationary(pose, sdk_pose_raw, joints, sdk_joints_before, convention)) {
        finish("failed_robot_moved_between_precheck_and_sdk_add");
        continue;
      }
      const Quaternion sdk_q = to_quaternion(sdk_pose_raw, convention);
      record["robot_raw_xyz_mm_rx_ry_rz_deg"] = sdk_pose_raw;
      record["actual_joint_angles_deg"] = sdk_joints_before;
      record["robot_pose_timestamp_utc"] = now_utc();
      record["robot_quaternion_sdk_wxyz"] = sdk_q;
      record["robot_T_base_Tool0_m"] = tool0_matrix_m(sdk_pose_raw, sdk_q);
      record["sdk_add_started_utc"] = now_utc();
      record["status"] = "sdk_add_in_flight_state_unknown_if_interrupted";
      session["samples"].back() = record;
      save_json(sample_dir / "sample.json", record);
      save_json(session_dir / "session.json", session);
      mmind::eye::HandEyeCalibration::Transformation sdk_pose(
          sdk_pose_raw[0], sdk_pose_raw[1], sdk_pose_raw[2], sdk_q[0], sdk_q[1], sdk_q[2], sdk_q[3]);
      mmind::eye::Color2DImage image;
      try {
      motion_monitor.begin(sdk_joints_before);
      const auto status = calibration.addPoseAndDetect(camera, sdk_pose, image);
      record["sdk_add_finished_utc"] = now_utc();
      record["sdk_error_code"] = status.errorCode;
      record["sdk_error_description"] = status.errorDescription;
      const Pose pose_after = get_tool0(node, client);
      const Pose joints_after = get_angles(node, angle_client);
      const std::string mode_after = robot_mode(node, mode_client);
      record["sdk_joint_monitor"] = motion_monitor.finish();
      record["robot_raw_after_capture"] = pose_after;
      record["joint_angles_after_capture_deg"] = joints_after;
      record["robot_mode_after"] = mode_after;
      record["postcheck_translation_delta_mm"] = translation_delta_mm(sdk_pose_raw, pose_after);
      record["postcheck_rotation_delta_deg"] = rotation_delta_deg(sdk_pose_raw, pose_after, convention);
      record["postcheck_max_joint_delta_deg"] = max_joint_delta_deg(sdk_joints_before, joints_after);
      if (!image.isEmpty()) {
        save_image(sample_dir / "sdk_recognition.png", image);
        record["sdk_recognition_image"] = (sample_dir / "sdk_recognition.png").string();
      }
      if (!status.isOK()) {
        if (mode_after != mode_before ||
            !stationary(sdk_pose_raw, pose_after, sdk_joints_before, joints_after, convention) ||
            !record["sdk_joint_monitor"]["stationary"].get<bool>())
          throw std::runtime_error("robot moved or feedback failed during rejected SDK add; solver state uncertain");
        record["counted_for_solver"] = false;
        finish("failed_sdk_add_pose_retryable");
        continue;
      }
      if (!sdk_sample_acceptable(status.isOK(), !image.isEmpty(), mode_after == mode_before,
          stationary(sdk_pose_raw, pose_after, sdk_joints_before, joints_after, convention),
          record["sdk_joint_monitor"]["stationary"].get<bool>())) {
        throw std::runtime_error("SDK sample state cannot be rolled back; session stopped, no candidate allowed");
      }
      record["counted_for_solver"] = true;
      finish("accepted");
      } catch (const std::exception& error) {
        session["sdk_state"] = "tainted_after_add_cannot_undo_or_resume";
        record["counted_for_solver"] = false;
        record["failure_detail"] = error.what();
        finish("failed_after_sdk_add_state_tainted");
        throw;
      }
    }
    if (session["sdk_state"] == "active_not_resumable") {
      session["sdk_state"] = "closed_without_candidate_not_resumable";
      save_json(session_dir / "session.json", session);
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "handeye capture error: " << error.what() << '\n';
    if (ros_started && rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
