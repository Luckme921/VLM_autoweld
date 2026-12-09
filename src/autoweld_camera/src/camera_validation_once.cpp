#include <area_scan_3d_camera/Camera.h>
#include <opencv2/imgcodecs.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;
using mmind::eye::Camera;
using mmind::eye::ErrorStatus;

namespace {
void require_ok(const ErrorStatus& status, const std::string& operation)
{
    if (!status.isOK())
        throw std::runtime_error(operation + ": " + std::to_string(status.errorCode) + " " +
                                 status.errorDescription);
}

std::string utc_now()
{
    const auto now = std::chrono::system_clock::now();
    const auto value = std::chrono::system_clock::to_time_t(now);
    std::tm utc{};
    gmtime_r(&value, &utc);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return buffer;
}

YAML::Node camera_matrix(const mmind::eye::CameraMatrix& value)
{
    YAML::Node node;
    node["fx"] = value.fx;
    node["fy"] = value.fy;
    node["cx"] = value.cx;
    node["cy"] = value.cy;
    return node;
}

void write_yaml_new(const fs::path& path, const YAML::Node& node)
{
    YAML::Emitter emitter;
    emitter << node;
    std::ofstream stream(path, std::ios::out | std::ios::trunc);
    if (!stream || !(stream << emitter.c_str() << '\n'))
        throw std::runtime_error("cannot write " + path.string());
    stream.close();
    if (!stream)
        throw std::runtime_error("cannot close " + path.string());
}

YAML::Node inspect(Camera& camera, const mmind::eye::CameraInfo& info)
{
    YAML::Node result;
    result["read_at_utc"] = utc_now();
    result["camera"]["model"] = info.model;
    result["camera"]["serial"] = info.serialNumber;
    result["camera"]["ip"] = info.ipAddress;
    result["camera"]["firmware"] = info.firmwareVersion.toString();
    result["camera"]["hardware"] = info.hardwareVersion.toString();
    auto& user_set = camera.currentUserSet();
    std::string text;
    require_ok(user_set.getName(text), "read UserSet");
    result["device_user_set"] = text;

    const auto read_enum = [&](const char* sdk_name, const char* section, const char* field) {
        std::string value;
        const auto status = user_set.getEnumValue(sdk_name, value);
        if (status.isOK())
            result[section][field] = value;
        else {
            result[section][field] = YAML::Node(YAML::NodeType::Null);
            result["unavailable"][sdk_name] = status.errorDescription;
        }
    };
    const auto read_float = [&](const char* sdk_name, const char* section, const char* field) {
        double value = 0;
        const auto status = user_set.getFloatValue(sdk_name, value);
        if (status.isOK())
            result[section][field] = value;
        else {
            result[section][field] = YAML::Node(YAML::NodeType::Null);
            result["unavailable"][sdk_name] = status.errorDescription;
        }
    };
    read_enum("Scan2DExposureMode", "scan_2d", "exposure_mode");
    read_float("Scan2DExposureTime", "scan_2d", "exposure_time_ms");
    read_float("Scan2DGain", "scan_2d", "gain_db");
    read_float("Scan2DSharpenFactor", "scan_2d", "sharpen_factor");
    read_float("Scan3DGain", "scan_3d", "gain_db");
    std::vector<double> exposure_sequence;
    const auto exposure_status = user_set.getFloatArrayValue("Scan3DExposureSequence", exposure_sequence);
    if (exposure_status.isOK())
        result["scan_3d"]["exposure_sequence_ms"] = exposure_sequence;
    else {
        result["scan_3d"]["exposure_sequence_ms"] = YAML::Node(YAML::NodeType::Null);
        result["unavailable"]["Scan3DExposureSequence"] = exposure_status.errorDescription;
    }
    read_enum("ProjectorPowerLevel", "projector", "power_level");
    read_enum("ProjectorFringeCodingMode", "projector", "fringe_coding_mode");
    read_enum("ProjectorProcessingMode", "projector", "processing_mode");
    read_enum("PointCloudSurfaceSmoothing", "point_cloud", "surface_smoothing");
    mmind::eye::CoordinateUnit unit;
    const auto unit_status = camera.getPointCloudUnit(unit);
    if (unit_status.isOK())
        result["point_cloud"]["unit"] = unit == mmind::eye::CoordinateUnit::Millimeter ? "mm" : "m";
    else {
        result["point_cloud"]["unit"] = YAML::Node(YAML::NodeType::Null);
        result["unavailable"]["point_cloud_unit"] = unit_status.errorDescription;
    }
    return result;
}

void capture_once(Camera& camera, YAML::Node snapshot, const fs::path& output_dir,
                  const YAML::Node& outputs = YAML::Node())
{
    if (!output_dir.is_absolute() || fs::exists(output_dir) || !fs::is_directory(output_dir.parent_path()))
        throw std::runtime_error("output directory must be a new absolute path under an existing parent");
    if (snapshot["point_cloud"]["unit"].as<std::string>("") != "mm")
        throw std::runtime_error("point cloud unit is not confirmed mm; no capture performed");

    mmind::eye::CameraIntrinsics intrinsics;
    require_ok(camera.getCameraIntrinsics(intrinsics), "read intrinsics");
    mmind::eye::Frame2DAnd3D frame;
    snapshot["capture_start_utc"] = utc_now();
    require_ok(camera.capture2DAnd3D(frame), "capture2DAnd3D");
    snapshot["capture_end_utc"] = utc_now();
    snapshot["capture_api"] = "MechEyeApi::capture2DAnd3D";
    snapshot["timing_note"] = "UTC times bound one combined SDK call; exact separate 2D/3D exposure instants are unavailable";
    auto image = frame.frame2D().getColorImage();
    auto depth = frame.frame3D().getDepthMap();
    if (image.width() <= 0 || image.height() <= 0 || depth.width() <= 0 || depth.height() <= 0)
        throw std::runtime_error("empty 2D image or depth map");

    if (!fs::create_directory(output_dir))
        throw std::runtime_error("cannot create output directory");
    snapshot["image_size"] = YAML::Load("[]");
    snapshot["image_size"].push_back(image.width());
    snapshot["image_size"].push_back(image.height());
    snapshot["depth_size"] = YAML::Load("[]");
    snapshot["depth_size"].push_back(depth.width());
    snapshot["depth_size"].push_back(depth.height());
    snapshot["intrinsics"]["texture"] = camera_matrix(intrinsics.texture.cameraMatrix);
    snapshot["intrinsics"]["depth"] = camera_matrix(intrinsics.depth.cameraMatrix);
    for (int i = 0; i < 3; ++i) {
        YAML::Node row;
        for (int j = 0; j < 3; ++j)
            row.push_back(intrinsics.depthToTexture.rotation[i][j]);
        snapshot["intrinsics"]["depth_to_texture_rotation"].push_back(row);
        snapshot["intrinsics"]["depth_to_texture_translation_mm"].push_back(
            intrinsics.depthToTexture.translation[i]);
    }
    snapshot["mapping_note"] = "2D pixels and depth/PLY points are NOT index-aligned; use SDK mapping API";

    // A direct validation capture has no output profile: keep its required raw
    // products enabled without indexing an undefined yaml-cpp node.
    const bool default_outputs = !outputs.IsDefined() || outputs.IsNull();
    const auto enabled = [&](const char* key) {
        if (default_outputs) return std::string(key) != "textured_ply";
        const auto value = outputs[key];
        return value.IsDefined() && !value.IsNull() && value.as<bool>();
    };
    const fs::path image_tmp = output_dir / "image_2d.tmp.png";
    const fs::path depth_tmp = output_dir / "depth.tmp.tiff";
    const fs::path cloud_tmp = output_dir / "pointcloud.tmp.ply";
    const fs::path textured_tmp = output_dir / "textured_pointcloud.tmp.ply";
    const cv::Mat color(image.height(), image.width(), CV_8UC3, image.data());
    const cv::Mat depth_mat(depth.height(), depth.width(), CV_32FC1, depth.data());
    if (enabled("image_2d_png") && !cv::imwrite(image_tmp.string(), color))
        throw std::runtime_error("cannot save 2D image");
    if (enabled("depth_tiff") && !cv::imwrite(depth_tmp.string(), depth_mat))
        throw std::runtime_error("cannot save depth map");
    if (enabled("raw_ply"))
        require_ok(frame.frame3D().saveUntexturedPointCloud(mmind::eye::FileFormat::PLY,
                                                            cloud_tmp.string()), "save raw PLY");
    if (enabled("textured_ply"))
        require_ok(frame.saveTexturedPointCloud(mmind::eye::FileFormat::PLY,
                                                textured_tmp.string()), "save textured PLY");
    const auto commit = [&](const fs::path& temporary, const fs::path& final, const char* key,
                            bool ply) {
        if (!fs::exists(temporary) || fs::file_size(temporary) < 1024)
            throw std::runtime_error("captured file missing or unexpectedly small: " + temporary.string());
        if (ply) {
            std::ifstream header(temporary);
            std::string line;
            std::getline(header, line);
            if (line != "ply")
                throw std::runtime_error("saved point cloud is not PLY");
            bool ascii = false, ended = false;
            std::size_t vertices = 0;
            while (std::getline(header, line)) {
                if (line == "format ascii 1.0") ascii = true;
                if (line.rfind("element vertex ", 0) == 0)
                    vertices = std::stoull(line.substr(15));
                if (line == "end_header") { ended = true; break; }
            }
            if (!ascii || !ended || vertices == 0)
                throw std::runtime_error("PLY header incomplete or empty");
            std::size_t actual = 0;
            while (std::getline(header, line)) if (!line.empty()) ++actual;
            if (actual != vertices)
                throw std::runtime_error("PLY vertex count does not match complete file");
        }
        fs::rename(temporary, final);
        snapshot["files"][key] = final.string();
    };
    if (enabled("image_2d_png")) commit(image_tmp, output_dir / "image_2d.png", "image_2d", false);
    if (enabled("depth_tiff")) commit(depth_tmp, output_dir / "depth.tiff", "depth", false);
    if (enabled("raw_ply")) commit(cloud_tmp, output_dir / "pointcloud.ply", "pointcloud", true);
    if (enabled("textured_ply"))
        commit(textured_tmp, output_dir / "textured_pointcloud.ply", "textured_pointcloud", true);
    snapshot["status"] = "capture_only_feature_unverified";
    write_yaml_new(output_dir / "camera_snapshot.yaml", snapshot);
    std::cout << "captured " << output_dir << '\n';
}

void preview_2d_once(Camera& camera, YAML::Node snapshot, const fs::path& output_dir)
{
    if (!output_dir.is_absolute() || fs::exists(output_dir) || !fs::is_directory(output_dir.parent_path()))
        throw std::runtime_error("preview output directory must be a new absolute path");
    mmind::eye::Frame2D frame;
    snapshot["capture_start_utc"] = utc_now();
    require_ok(camera.capture2D(frame), "capture2D preview");
    snapshot["capture_end_utc"] = utc_now();
    auto image = frame.getColorImage();
    if (image.width() <= 0 || image.height() <= 0)
        throw std::runtime_error("empty 2D preview image");
    if (!fs::create_directory(output_dir))
        throw std::runtime_error("cannot create preview output directory");
    snapshot["image_size"].push_back(image.width());
    snapshot["image_size"].push_back(image.height());
    const fs::path temporary = output_dir / "image_2d.tmp.png";
    const fs::path final = output_dir / "image_2d.png";
    const cv::Mat color(image.height(), image.width(), CV_8UC3, image.data());
    if (!cv::imwrite(temporary.string(), color) || fs::file_size(temporary) < 1024)
        throw std::runtime_error("cannot save 2D preview image");
    fs::rename(temporary, final);
    snapshot["files"]["image_2d"] = final.string();
    snapshot["status"] = "preview_2d_only_detection_unverified";
    write_yaml_new(output_dir / "camera_snapshot.yaml", snapshot);
    std::cout << "2D preview " << output_dir << '\n';
}

void apply_runtime_exposure(Camera& camera, const YAML::Node& config, YAML::Node& snapshot,
                            double requested_ms)
{
    const auto handeye = config["profiles"]["handeye"];
    if (!handeye || snapshot["device_user_set"].as<std::string>() != "calib" ||
        handeye["device_user_set"].as<std::string>() != "calib" ||
        snapshot["scan_2d"]["exposure_mode"].as<std::string>("") != "Timed" ||
        handeye["scan_2d"]["exposure_mode"].as<std::string>() != "Timed" ||
        std::abs(handeye["scan_2d"]["exposure_time_ms"].as<double>() - requested_ms) > 0.01)
        throw std::runtime_error("runtime exposure request does not match calib/Timed handeye profile");
    auto& user_set = camera.currentUserSet();
    double before = 0;
    require_ok(user_set.getFloatValue("Scan2DExposureTime", before), "read exposure before write");
    if (std::abs(before - requested_ms) > 0.01)
        require_ok(user_set.setFloatValue("Scan2DExposureTime", requested_ms), "set runtime exposure");
    double actual = 0;
    require_ok(user_set.getFloatValue("Scan2DExposureTime", actual), "read exposure after write");
    if (std::abs(actual - requested_ms) > 0.01)
        throw std::runtime_error("Scan2DExposureTime readback mismatch; no capture performed");
    snapshot["runtime_exposure_change"]["before_ms"] = before;
    snapshot["runtime_exposure_change"]["requested_ms"] = requested_ms;
    snapshot["runtime_exposure_change"]["readback_ms"] = actual;
    snapshot["runtime_exposure_change"]["saved_to_device"] = false;
    snapshot["scan_2d"]["exposure_time_ms"] = actual;
    snapshot["read_at_utc"] = utc_now();
}

void apply_profile(Camera& camera, const mmind::eye::CameraInfo& info,
                   const YAML::Node& profile, YAML::Node& snapshot)
{
    if (!profile || !profile["device_user_set"] || profile["device_user_set"].IsNull())
        throw std::runtime_error("selected profile has no UserSet; no capture performed");
    const std::string requested = profile["device_user_set"].as<std::string>();
    if (snapshot["device_user_set"].as<std::string>() != requested) {
        require_ok(camera.userSetManager().selectUserSet(requested), "select UserSet");
        snapshot = inspect(camera, info);
    }
    if (snapshot["device_user_set"].as<std::string>() != requested)
        throw std::runtime_error("UserSet readback mismatch");
    auto& user_set = camera.currentUserSet();
    const auto set_enum = [&](const YAML::Node& value, const char* sdk_name, const char* section,
                              const char* field) {
        if (!value || value.IsNull() || value.as<std::string>() == "TBD") return;
        const auto expected = value.as<std::string>();
        std::string before, after;
        require_ok(user_set.getEnumValue(sdk_name, before), std::string("read ") + sdk_name);
        if (before != expected) require_ok(user_set.setEnumValue(sdk_name, expected), std::string("set ") + sdk_name);
        require_ok(user_set.getEnumValue(sdk_name, after), std::string("readback ") + sdk_name);
        if (after != expected) throw std::runtime_error(std::string(sdk_name) + " readback mismatch");
        snapshot[section][field] = after;
        snapshot["applied_profile"][sdk_name]["before"] = before;
        snapshot["applied_profile"][sdk_name]["actual"] = after;
    };
    const auto set_float = [&](const YAML::Node& value, const char* sdk_name, const char* section,
                               const char* field) {
        if (!value || value.IsNull() || value.as<std::string>() == "TBD") return;
        const double expected = value.as<double>();
        if (!std::isfinite(expected)) throw std::runtime_error(std::string(sdk_name) + " must be finite");
        double before = 0, after = 0;
        require_ok(user_set.getFloatValue(sdk_name, before), std::string("read ") + sdk_name);
        if (std::abs(before - expected) > 0.01)
            require_ok(user_set.setFloatValue(sdk_name, expected), std::string("set ") + sdk_name);
        require_ok(user_set.getFloatValue(sdk_name, after), std::string("readback ") + sdk_name);
        if (std::abs(after - expected) > 0.01)
            throw std::runtime_error(std::string(sdk_name) + " readback mismatch");
        snapshot[section][field] = after;
        snapshot["applied_profile"][sdk_name]["before"] = before;
        snapshot["applied_profile"][sdk_name]["actual"] = after;
    };
    set_enum(profile["scan_2d"]["exposure_mode"], "Scan2DExposureMode", "scan_2d", "exposure_mode");
    set_float(profile["scan_2d"]["exposure_time_ms"], "Scan2DExposureTime", "scan_2d", "exposure_time_ms");
    set_float(profile["scan_2d"]["gain_db"], "Scan2DGain", "scan_2d", "gain_db");
    set_float(profile["scan_2d"]["sharpen_factor"], "Scan2DSharpenFactor", "scan_2d", "sharpen_factor");
    set_float(profile["scan_3d"]["gain_db"], "Scan3DGain", "scan_3d", "gain_db");
    set_enum(profile["projector"]["fringe_coding_mode"], "ProjectorFringeCodingMode", "projector", "fringe_coding_mode");
    const auto exposure_node = profile["scan_3d"]["exposure_sequence_ms"];
    if (exposure_node && !exposure_node.IsNull() &&
        !(exposure_node.IsScalar() && exposure_node.as<std::string>() == "TBD")) {
        const auto expected = exposure_node.as<std::vector<double>>();
        if (expected.empty() || expected.size() > 2)
            throw std::runtime_error("Scan3DExposureSequence requires one or two exposure values");
        std::vector<double> before, after;
        require_ok(user_set.getFloatArrayValue("Scan3DExposureSequence", before), "read 3D exposure sequence");
        const auto same = [](const std::vector<double>& a, const std::vector<double>& b) {
            if (a.size() != b.size()) return false;
            for (size_t i = 0; i < a.size(); ++i)
                if (!std::isfinite(a[i]) || std::abs(a[i] - b[i]) > 0.01) return false;
            return true;
        };
        if (!same(before, expected))
            require_ok(user_set.setFloatArrayValue("Scan3DExposureSequence", expected), "set 3D exposure sequence");
        require_ok(user_set.getFloatArrayValue("Scan3DExposureSequence", after), "readback 3D exposure sequence");
        if (!same(after, expected)) throw std::runtime_error("Scan3DExposureSequence readback mismatch");
        snapshot["scan_3d"]["exposure_sequence_ms"] = after;
        snapshot["applied_profile"]["Scan3DExposureSequence"]["before"] = before;
        snapshot["applied_profile"]["Scan3DExposureSequence"]["actual"] = after;
    }
    set_enum(profile["projector"]["power_level"], "ProjectorPowerLevel", "projector", "power_level");
    set_enum(profile["projector"]["processing_mode"], "ProjectorProcessingMode", "projector", "processing_mode");
    set_enum(profile["point_cloud"]["surface_smoothing"], "PointCloudSurfaceSmoothing", "point_cloud", "surface_smoothing");
    snapshot["applied_profile"]["saved_to_device"] = false;
    snapshot["read_at_utc"] = utc_now();
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        const bool inspect_request = argc == 4 && std::string(argv[1]) == "--config" &&
                                     std::string(argv[3]) == "--inspect";
        const bool capture_request = argc == 6 && std::string(argv[1]) == "--config" &&
                                     std::string(argv[3]) == "--capture" &&
                                     std::string(argv[4]) == "--output-dir";
        const bool runtime_capture_request = argc == 8 && std::string(argv[1]) == "--config" &&
                                             std::string(argv[3]) == "--capture" &&
                                             std::string(argv[4]) == "--output-dir" &&
                                             std::string(argv[6]) == "--runtime-exposure-ms";
        const bool preview_request = argc == 6 && std::string(argv[1]) == "--config" &&
                                     std::string(argv[3]) == "--preview-2d" &&
                                     std::string(argv[4]) == "--output-dir";
        const bool runtime_preview_request = argc == 8 && std::string(argv[1]) == "--config" &&
                                             std::string(argv[3]) == "--preview-2d" &&
                                             std::string(argv[4]) == "--output-dir" &&
                                             std::string(argv[6]) == "--runtime-exposure-ms";
        const bool profile_capture_request = argc == 8 && std::string(argv[1]) == "--config" &&
                                             std::string(argv[3]) == "--capture" &&
                                             std::string(argv[4]) == "--output-dir" &&
                                             std::string(argv[6]) == "--profile";
        if (!inspect_request && !capture_request && !runtime_capture_request &&
            !preview_request && !runtime_preview_request && !profile_capture_request) {
            std::cerr << "Usage: camera_validation_once --config mecheye_profiles.yaml "
                         "--inspect | --capture|--preview-2d --output-dir NEW_ABSOLUTE_DIR "
                         "[--runtime-exposure-ms PROFILE_VALUE|--profile NAME]\n";
            return 2;
        }
        const YAML::Node config = YAML::LoadFile(argv[2]);
        const auto expected = config["camera"];
        if (!expected || !expected["model"] || !expected["serial"] || !expected["ip"])
            throw std::runtime_error("camera identity missing from profile YAML");
        Camera camera;
        require_ok(camera.connect(expected["ip"].as<std::string>()), "connect configured camera IP");
        try {
            mmind::eye::CameraInfo connected;
            require_ok(camera.getCameraInfo(connected), "read connected camera identity");
            if (connected.serialNumber != expected["serial"].as<std::string>() ||
                connected.ipAddress != expected["ip"].as<std::string>() ||
                connected.model != expected["model"].as<std::string>())
                throw std::runtime_error("connected camera identity does not match profile; no capture performed");
            auto snapshot = inspect(camera, connected);
            if (inspect_request)
                std::cout << snapshot << '\n';
            else {
                const fs::path output_dir(argv[5]);
                if (!output_dir.is_absolute() || fs::exists(output_dir) ||
                    !fs::is_directory(output_dir.parent_path()))
                    throw std::runtime_error("capture output directory must be new and absolute");
                if (runtime_capture_request || runtime_preview_request) {
                    const double exposure_ms = std::stod(argv[7]);
                    if (!std::isfinite(exposure_ms))
                        throw std::runtime_error("invalid exposure value");
                    apply_runtime_exposure(camera, config, snapshot, exposure_ms);
                }
                YAML::Node outputs;
                if (profile_capture_request) {
                    const auto profile = config["profiles"][std::string(argv[7])];
                    if (!profile || !profile["outputs"])
                        throw std::runtime_error("profile missing or outputs not configured");
                    if (profile["outputs"]["ros_pointcloud2"].as<bool>(false))
                        throw std::runtime_error("ROS PointCloud2 publication is not implemented");
                    apply_profile(camera, connected, profile, snapshot);
                    outputs = profile["outputs"];
                }
                if (preview_request || runtime_preview_request)
                    preview_2d_once(camera, snapshot, argv[5]);
                else
                    capture_once(camera, snapshot, argv[5], outputs);
            }
        } catch (...) {
            camera.disconnect();
            throw;
        }
        camera.disconnect();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "camera validation error: " << error.what() << '\n';
        return 1;
    }
}
