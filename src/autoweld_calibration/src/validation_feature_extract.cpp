#include <area_scan_3d_camera/Mapping2DToDepth.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {
double median(std::vector<double> values)
{
    if (values.empty())
        throw std::runtime_error("no valid mapped 3D points");
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

mmind::eye::CameraMatrix read_matrix(const YAML::Node& node)
{
    mmind::eye::CameraMatrix result;
    result.fx = node["fx"].as<double>();
    result.fy = node["fy"].as<double>();
    result.cx = node["cx"].as<double>();
    result.cy = node["cy"].as<double>();
    return result;
}

void extract(const fs::path& session)
{
    const fs::path camera_dir = session / "camera";
    const auto snapshot = YAML::LoadFile((camera_dir / "camera_snapshot.yaml").string());
    if (snapshot["point_cloud"]["unit"].as<std::string>() != "mm")
        throw std::runtime_error("camera point cloud unit is not mm");
    const cv::Mat gray = cv::imread((camera_dir / "image_2d.png").string(), cv::IMREAD_GRAYSCALE);
    const cv::Mat depth_image = cv::imread((camera_dir / "depth.tiff").string(), cv::IMREAD_UNCHANGED);
    if (gray.empty() || depth_image.empty() || depth_image.type() != CV_32FC1)
        throw std::runtime_error("missing 2D image or 32-bit depth TIFF");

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
    auto detector = cv::SimpleBlobDetector::create(params);
    std::vector<cv::Point2f> centers;
    bool found = cv::findCirclesGrid(gray, cv::Size(4, 5), centers,
                                     cv::CALIB_CB_ASYMMETRIC_GRID, detector);
    std::string preprocessing = "raw_grayscale";
    if (!found || centers.size() != 20) {
        cv::Mat blurred;
        cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 0);
        centers.clear();
        found = cv::findCirclesGrid(blurred, cv::Size(4, 5), centers,
                                    cv::CALIB_CB_ASYMMETRIC_GRID, detector);
        preprocessing = "gaussian_blur_5x5_fallback";
    }
    if (!found || centers.size() != 20) {
        centers.clear();
        found = cv::findCirclesGrid(gray, cv::Size(4, 5), centers,
                                    cv::CALIB_CB_ASYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING,
                                    detector);
        preprocessing = "raw_grayscale_cluster_fallback";
    }
    if (!found || centers.size() != 20)
        throw std::runtime_error("complete CGB-020 5x4 asymmetric circle grid not detected");

    const auto& intri = snapshot["intrinsics"];
    mmind::eye::CameraIntrinsics intrinsics;
    intrinsics.texture.cameraMatrix = read_matrix(intri["texture"]);
    intrinsics.depth.cameraMatrix = read_matrix(intri["depth"]);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            intrinsics.depthToTexture.rotation[i][j] =
                intri["depth_to_texture_rotation"][i][j].as<double>();
        intrinsics.depthToTexture.translation[i] =
            intri["depth_to_texture_translation_mm"][i].as<double>();
    }
    if (gray.cols != snapshot["image_size"][0].as<int>() ||
        gray.rows != snapshot["image_size"][1].as<int>() ||
        depth_image.cols != snapshot["depth_size"][0].as<int>() ||
        depth_image.rows != snapshot["depth_size"][1].as<int>())
        throw std::runtime_error("saved dimensions do not match camera snapshot");
    mmind::eye::DepthMap depth;
    depth.resize(depth_image.cols, depth_image.rows);
    for (int y = 0; y < depth_image.rows; ++y)
        for (int x = 0; x < depth_image.cols; ++x)
            depth.at(y, x).z = depth_image.at<float>(y, x);
    mmind::eye::GrayScale2DImage mask;
    mask.resize(gray.cols, gray.rows);
    const cv::Point2f selected = centers.front();
    const int cx = static_cast<int>(std::lround(selected.x));
    const int cy = static_cast<int>(std::lround(selected.y));
    if (cx < 4 || cy < 4 || cx + 4 >= gray.cols || cy + 4 >= gray.rows)
        throw std::runtime_error("selected circle too close to image border");
    for (int y = cy - 3; y <= cy + 3; ++y)
        for (int x = cx - 3; x <= cx + 3; ++x)
            mask.at(y, x).gray = 255;

    mmind::eye::PointCloud mapped;
    const auto status = mmind::eye::getPointCloudAfterMapping(depth, mask, intrinsics, mapped);
    if (!status.isOK())
        throw std::runtime_error("SDK 2D-to-depth mapping failed: " + status.errorDescription);
    std::vector<double> xs, ys, zs;
    for (size_t i = 0; i < mapped.width() * mapped.height(); ++i) {
        const auto& point = mapped[i];
        if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
            point.z > 0) {
            xs.push_back(point.x);
            ys.push_back(point.y);
            zs.push_back(point.z);
        }
    }
    if (xs.size() < 10 || xs.size() > 49)
        throw std::runtime_error("unexpected mapped point count for 7x7 texture mask: " +
                                 std::to_string(xs.size()));
    const std::vector<double> point{median(xs), median(ys), median(zs)};
    std::vector<double> spread;
    for (size_t i = 0; i < xs.size(); ++i)
        spread.push_back(std::hypot(xs[i] - point[0], ys[i] - point[1], zs[i] - point[2]));
    const double median_spread = median(spread);
    if (median_spread > 2.0)
        throw std::runtime_error("mapped center neighborhood is not a stable local 3D patch");

    YAML::Node output;
    output["status"] = "single_pose_feature_candidate";
    output["board"] = "CGB-020 5x4-20mm Version B";
    output["detector"] = "OpenCV asymmetric circles grid 4x5; white blobs";
    output["preprocessing"] = preprocessing;
    output["detected_circle_count"] = centers.size();
    for (const auto& center : centers)
        output["circle_centers_2d_px"].push_back(std::vector<double>{center.x, center.y});
    output["feature_id"] = "circle_row0_col0_image_top_left";
    output["feature_pixel_uv"] = std::vector<double>{selected.x, selected.y};
    output["mapping"] = "Mech-Eye SDK 2.6.0 getPointCloudAfterMapping, 7x7 texture mask";
    output["point_camera_mm"] = point;
    output["mapped_valid_point_count"] = xs.size();
    output["median_local_spread_mm"] = median_spread;
    output["orientation_note"] = "board label is lower right in this image; across-pose index consistency remains to verify";
    const fs::path result_path = session / "feature_2d3d.yaml";
    if (fs::exists(result_path))
        throw std::runtime_error("feature result already exists; refusing overwrite");
    YAML::Emitter emitter;
    emitter << output;
    std::ofstream file(result_path);
    if (!file || !(file << emitter.c_str() << '\n'))
        throw std::runtime_error("cannot write feature result");
    std::cout << "feature result: " << result_path << '\n' << output << '\n';
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        if (argc != 3 || std::string(argv[1]) != "--session") {
            std::cerr << "Usage: validation_feature_extract --session VALIDATION_DIR\n";
            return 2;
        }
        extract(argv[2]);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "validation feature error: " << error.what() << '\n';
        return 1;
    }
}
