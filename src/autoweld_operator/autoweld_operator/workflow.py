"""One explicit ROI capture and one selected visible seam per plan."""
import csv
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import time
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory

from autoweld_calibration.hand_eye import dobot_pose, matrix
from autoweld_calibration.tcp import load_calibration, tcp_transform
from autoweld_camera.profiles import load_profile, validate_capture_profile
from autoweld_camera.roi import default_roi_path, load_3d_roi


def config_file(package, name):
    return Path(get_package_share_directory(package)) / 'config' / name


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


def utc():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save_record(path, data):
    temp = path.with_name('.' + uuid4().hex + '.tmp')
    temp.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    temp.replace(path)


def command(argv):
    result = subprocess.run(argv, capture_output=True, text=True, timeout=240)
    if result.returncode:
        raise RuntimeError((result.stderr + '\n' + result.stdout).strip()[-1500:])
    return result.stdout


def flange(raw):
    return np.asarray(dobot_pose(raw, "fixed_xyz_euler_deg"))


def stationary(readings):
    if len(readings)<2:
        return False
    first = flange(readings[0]["pose"])
    for reading in readings:
        pose = flange(reading["pose"])
        change_deg = np.degrees(Rotation.from_matrix(first[:3,:3].T @ pose[:3,:3]).magnitude())
        if (reading["mode"] not in (4, 5) or np.linalg.norm(first[:3,3]-pose[:3,3]) > .0001
                or change_deg > .02):
            return False
    return True


def capture(root, profile, read_robot):
    config = config_file('autoweld_camera', 'mecheye_profiles.yaml')
    settings = validate_capture_profile(load_profile(config, profile))
    serial = settings['camera']['serial']
    selected = default_roi_path(root, serial, profile)
    if not selected.is_file():
        raise ValueError(f'请先在 ROI 取景窗按 K 保存 {profile} 的 3D 框：{selected}')
    roi = selected.resolve(strict=True)
    load_3d_roi(roi, serial, profile)
    readings = [read_robot()]
    if readings[0]['mode'] not in (4, 5):
        raise ValueError('请先停稳机械臂，当前控制器模式不能拍照')
    args = [executable('autoweld_camera', 'camera_capture'), '--task', '--profile', profile,
            '--config', str(config), '--roi', str(roi), '--output-root', str(root)]
    failure = None
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(command, args)
        while not future.done():
            time.sleep(.25)
            if not failure:
                try:
                    readings.append(read_robot())
                except Exception as exc:
                    failure = str(exc)
        output = future.result()
    paths = [Path(s.removeprefix('Capture directory: ')) for s in output.splitlines()
             if s.startswith('Capture directory: ')]
    if len(paths) != 1 or paths[0].parent != root/'tasks':
        raise ValueError('采集没有返回本次任务的独立目录')
    task = paths[0]
    try:
        readings.append(read_robot())
    except Exception as exc:
        failure = str(exc)
    manifest = yaml.safe_load((task/'manifest.yaml').read_text())
    ply = task/'process/roi_pointcloud.ply'
    if (manifest['task_id'] != task.name or manifest['profile'] != profile or
            manifest['camera']['serial'] != serial or manifest['files'][ply.name]['sha256'] != digest(ply)):
        raise ValueError(f'本次点云与任务清单不符：{task}')
    binding = dict(task_id=task.name, roi_ply=str(ply), roi_sha256=digest(ply), camera_serial=serial,
                   source='GetPose(user=0,tool=0)', pose_convention='fixed_xyz_euler_deg',
                   readings=readings, static_ok=not failure and stationary(readings), error=failure)
    save_record(task/'capture_pose.json', binding)
    if not binding['static_ok']:
        raise ValueError(f'采集期间法兰位姿、运行状态或读回异常。数据已保留：{task}')
    return ply


def extract_view(ply, root):
    ply = ply.resolve(strict=True)
    parent = ply.parent.parent
    out = parent/'result' if ply.parent.name == 'process' and (parent/'manifest.yaml').exists() else root/'seam_results'
    output = command([executable('autoweld_seam','pipe_seam'), '--input', str(ply), '--output-root', str(out)])
    folder = Path(output.strip().splitlines()[-1].rsplit(' ',1)[0])
    report = json.loads((folder/'report.json').read_text())
    if folder.parent != out or report['input'] != str(ply) or report['status'] != 'review_required':
        raise ValueError('提取结果与本次点云不匹配')
    return folder


def load_segment(folder, segment):
    report = json.loads((folder/'report.json').read_text())
    if report['status'] != 'review_required' or report['frame'] != 'camera' or report['unit'] != 'mm':
        raise ValueError('提取结果坐标或状态异常')
    with (folder/'poses_camera.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != report['path_points']:
        raise ValueError('轨迹点数与提取报告不符')
    selected = [r for r in rows if int(r['segment']) == segment]
    if len(selected) < 2 or [int(r['index']) for r in selected] != list(range(len(selected))):
        raise ValueError('弧段点不足或顺序不连续')
    return np.array([matrix([float(r[k])/1000 for k in ('x_mm','y_mm','z_mm')],
                            [float(r[k]) for k in ('qx','qy','qz','qw')]) for r in selected])


def base_path(camera_poses, base_flange, flange_camera, base_mm, local_yz_mm):
    result = base_flange @ flange_camera @ camera_poses
    local_m = np.array([0., *local_yz_mm])/1000.
    result[:,:3,3] += np.asarray(base_mm)/1000. + result[:,:3,:3] @ local_m
    if not np.isfinite(result).all():
        raise ValueError('路径或偏置含无效数值')
    return result


def validated_hand_eye(calibration):
    hand = calibration['hand_eye']
    res = hand.get('result') or {}
    if hand.get('status') != 'measured_validated' or res.get('transform') != 'T_flange_camera':
        raise ValueError('正式手眼外参尚未验收（calibration.yaml / hand_eye.result），当前可审核相机系路径')
    frames = calibration['frames']
    if (frames.get('robot_base') != 'base_link' or frames.get('camera') != 'camera'
            or hand.get('mounting') != 'eye_in_hand' or hand.get('robot_pose_input') != 'T_base_Tool0'
            or hand.get('robot_pose_convention') != 'fixed_xyz_euler_deg'
            or hand.get('sdk_output_direction') not in ('T_flange_camera', 'T_camera_flange')
            or not res.get('camera_serial')):
        raise ValueError('手眼标定的坐标系、姿态约定、SDK 方向或相机序列号不符')
    x = np.asarray(matrix(res['translation_m'],res['quaternion_xyzw']))
    stored = np.asarray(res['homogeneous_matrix'], dtype=float)
    if stored.shape != (4, 4) or not np.allclose(x, stored, rtol=0, atol=1e-7):
        raise ValueError('正式手眼外参的矩阵和四元数不一致')
    return x


def planning_inputs(folder, segment, base_mm, local_yz_mm):
    config = config_file('autoweld_calibration','calibration.yaml')
    calibration = load_calibration(config)
    tcp = tcp_transform(calibration)
    x = validated_hand_eye(calibration)
    res = calibration['hand_eye']['result']
    report = json.loads((folder/'report.json').read_text())
    ply = Path(report['input'])
    task = ply.parent.parent
    record = task/'capture_pose.json'
    if not record.is_file():
        raise ValueError('此视角缺少拍照时的 Tool0 记录，请使用「重新拍照并提取」')
    bind = json.loads(record.read_text())
    manifest = yaml.safe_load((task/'manifest.yaml').read_text())
    if (ply != task/'process/roi_pointcloud.ply' or bind['source'] != 'GetPose(user=0,tool=0)'
            or bind['pose_convention'] != 'fixed_xyz_euler_deg' or bind['static_ok'] is not True
            or not stationary(bind['readings']) or bind['task_id'] != task.name
            or manifest['task_id'] != task.name or bind['roi_ply'] != str(ply)
            or not (digest(ply) == bind['roi_sha256'] == report['input_sha256'] == manifest['files'][ply.name]['sha256'])
            or manifest['camera']['serial'] != bind['camera_serial'] or res.get('camera_serial') != bind['camera_serial']):
        raise ValueError('复核拍照绑定失败，请检查任务、相机序列号、点云及标定版本')
    path = base_path(load_segment(folder,segment), flange(bind['readings'][0]['pose']), x, base_mm, local_yz_mm)
    metadata = dict(task_id=task.name, result_id=folder.name, segment=segment, frame='base_link', tip='welding_tcp',
                    base_offset_mm=base_mm, local_yz_offset_mm=local_yz_mm, camera_serial=bind['camera_serial'],
                    calibration_sha256=digest(config), roi_sha256=bind['roi_sha256'], pose_csv_sha256=digest(folder/'poses_camera.csv'),
                    capture_pose_sha256=digest(record), tcp_matrix=tcp['homogeneous_matrix'],
                    position_unit='m', quaternion_order='xyzw')
    return path, metadata
