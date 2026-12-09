from types import SimpleNamespace

import numpy as np
import pytest
from PyQt5.QtWidgets import QApplication
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotTrajectory, PlanningScene
from scipy.spatial.transform import Rotation

from autoweld_operator import workflow as w
from autoweld_operator.motion import JOINTS, Motion, prepare_trajectory
from autoweld_operator.workbench import Workbench


def test_both_result_images_display_and_clear(tmp_path):
    import json
    from PyQt5.QtGui import QImage
    app = QApplication.instance() or QApplication([])
    win = Workbench(tmp_path, False, offline=True)
    (tmp_path/'report.json').write_text(json.dumps(dict(segments=1,path_points=10)))
    image = QImage(100,80,QImage.Format_RGB32)
    image.fill(0xff0000)
    for filename in ('camera_overlay.jpg','cloud_projection.png'):
        assert image.save(str(tmp_path/filename))
    win.show_result((tmp_path,None))
    assert not win.image.pixmap().isNull()
    assert not win.cloud_image.pixmap().isNull()
    win.clear_source()
    assert win.source_pixmap is None and win.cloud_pixmap is None
    assert win.cloud_image.text() == '请选择当前任务点云'
    win.close()
    app.processEvents()


def test_invalid_link_has_actionable_message():
    from autoweld_operator.motion import checked
    with pytest.raises(RuntimeError,match='FK welding_tcp.*INVALID_LINK_NAME.*welding_tcp:=true'):
        checked(SimpleNamespace(error_code=SimpleNamespace(val=-18)), 'FK welding_tcp')


def test_generated_model_contains_calibrated_tip():
    import xml.etree.ElementTree as ET
    from autoweld_calibration.welding_model import welding_model
    from autoweld_calibration.tcp import tcp_transform
    model = welding_model()
    urdf = ET.fromstring(model['robot_description'])
    semantic = ET.fromstring(model['robot_description_semantic'])
    assert urdf.find("./link[@name='welding_tcp']") is not None
    chain = semantic.find("./group[@name='cr5_group']/chain")
    assert chain.get('tip_link') == 'welding_tcp'
    joint = next(j for j in urdf.findall('joint') if j.find('child').get('link') == 'welding_tcp')
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'Link6'
    origin = joint.find('origin')
    actual = np.eye(4)
    actual[:3,3] = np.fromstring(origin.get('xyz'), sep=' ')
    actual[:3,:3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'),sep=' ')).as_matrix()
    config = w.load_calibration(w.config_file('autoweld_calibration','calibration.yaml'))
    assert np.allclose(actual,tcp_transform(config)['homogeneous_matrix'], atol=1e-10)


def test_curve_local_offset_rotates_with_torch_and_base_offset_does_not():
    poses = np.tile(np.eye(4),(2,1,1))
    poses[1,:3,:3] = Rotation.from_euler('z',90,degrees=True).as_matrix()
    flange = np.eye(4)
    flange[:3,3] = [.1, .2, .3]
    result = w.base_path(poses,flange,np.eye(4),[3,0,0],[2,-1])
    assert np.allclose(result[:,:3,3],[[.103,.202,.299],[.101,.200,.299]])
    assert np.allclose(result[:,:3,:3],poses[:,:3,:3])


def test_motion_then_return_during_exposure_is_rejected():
    a = dict(mode=5,pose=[10,20,30,2,3,4])
    assert w.stationary([a,a])
    assert not w.stationary([a,dict(a,mode=7),a])
    assert not w.stationary([a,dict(a,pose=[11,20,30,2,3,4]),a])


def test_unaccepted_handeye_blocks_transform(tmp_path,monkeypatch):
    cfg=w.load_calibration(w.config_file('autoweld_calibration','calibration.yaml'))
    cfg['hand_eye']['result']=None
    monkeypatch.setattr(w,'load_calibration',lambda _:cfg)
    with pytest.raises(ValueError,match='尚未验收'):
        w.planning_inputs(tmp_path,1,[0]*3,[0]*2)


def trajectory(step=.01):
    traj=RobotTrajectory()
    traj.joint_trajectory.joint_names=JOINTS
    traj.joint_trajectory.points=[JointTrajectoryPoint(positions=[0.]*6),
        JointTrajectoryPoint(positions=[step]*6,time_from_start=Duration(nanosec=100_000_000))]
    return traj


def test_controller_start_order_jump_and_timing():
    assert prepare_trajectory(trajectory(),np.zeros(6),True)>=.1
    with pytest.raises(ValueError,match='跳变'):
        prepare_trajectory(trajectory(.5),np.zeros(6),True)
    with pytest.raises(ValueError,match='起点'):
        prepare_trajectory(trajectory(),np.ones(6),True)
    traj=trajectory()
    traj.joint_trajectory.joint_names=list(reversed(JOINTS))
    with pytest.raises(ValueError,match='排列'):
        prepare_trajectory(traj,np.zeros(6),False)


def test_scene_gate_before_execution():
    scene=PlanningScene()
    client=SimpleNamespace(scene=lambda:scene,scene_key=Motion.scene_key)
    with pytest.raises(ValueError,match='场景已变化'):
        Motion.execute_phase(client,trajectory(),'stale')
    with pytest.raises(ValueError,match='缺少工件'):
        Motion.execute_phase(client,trajectory(),Motion.scene_key(scene))


def test_window_starts_without_device_and_invalidates_plan(tmp_path):
    app=QApplication.instance() or QApplication([])
    win=Workbench(tmp_path,False)
    assert not win.execute.isEnabled()
    win.plan={'simulation':True}
    win.offsets[0].setValue(1.)
    assert win.plan is None
    assert '重新规划' in win.status.text()
    win.close()
    app.processEvents()


def test_installed_rviz_profile_plays_all_states_and_replaces_previous_plan():
    import yaml
    config = yaml.safe_load(w.config_file('autoweld_calibration', 'seam_review.rviz').read_text())
    display, = [item for item in config['Visualization Manager']['Displays']
                if item['Class'] == 'moveit_rviz_plugin/Trajectory']
    timing = display['State Display Time']
    assert timing.endswith('s') and float(timing[:-1]) > 0
    assert display['Value'] and display['Loop Animation'] and display['Interrupt Display']
    assert display['Trajectory Topic'] == '/display_planned_path'


def test_tiny_last_interval_preserves_all_positions():
    traj=trajectory()
    traj.joint_trajectory.points.append(JointTrajectoryPoint(
        positions=[.010001]*6,time_from_start=Duration(nanosec=100_100_000)))
    duration=prepare_trajectory(traj,np.zeros(6),True)
    assert .2 <= duration < 2
    assert traj.joint_trajectory.points[-1].positions[0] == .010001


def test_model_path_comparison_detects_internal_position_and_angle_error():
    from autoweld_operator.motion import path_error
    desired=np.tile(np.eye(4),(5,1,1))
    desired[:,0,3]=np.arange(5)*.002
    measured=desired.copy()
    measured[2,1,3]=.003
    measured[2,:3,:3]=Rotation.from_euler('x',4,degrees=True).as_matrix()
    assert path_error(measured,desired)==pytest.approx((3.,4.))


def test_capture_and_plan_are_bound_to_same_task(tmp_path,monkeypatch):
    import json
    import yaml
    from autoweld_camera.roi import default_roi_path, save_3d_roi
    config=w.config_file('autoweld_camera','mecheye_profiles.yaml')
    serial=w.load_profile(config,'handeye')['camera']['serial']
    roi=default_roi_path(tmp_path,serial,'handeye')
    save_3d_roi(roi,{k:[1.,100.] for k in 'xyz'},serial,'handeye')
    task=tmp_path/'tasks/task_mock'
    ply=task/'process/roi_pointcloud.ply'

    def fake_capture(args):
        assert '--task' in args and Path(args[args.index('--roi')+1])==roi
        ply.parent.mkdir(parents=True)
        ply.write_text('mock capture')
        (task/'manifest.yaml').write_text(yaml.safe_dump(dict(task_id=task.name,profile='handeye',
            camera=dict(serial=serial),files={ply.name:dict(sha256=w.digest(ply))})))
        return f'Capture directory: {task}\n'
    from pathlib import Path
    monkeypatch.setattr(w,'command',fake_capture)
    assert w.capture(tmp_path,'handeye',lambda:dict(mode=5,pose=[10,20,30,0,0,0],timestamp_utc=w.utc()))==ply
    folder=task/'result/seam_mock'
    folder.mkdir(parents=True)
    (folder/'report.json').write_text(json.dumps(dict(input=str(ply),input_sha256=w.digest(ply),
        status='review_required',frame='camera',unit='mm',path_points=2)))
    (folder/'poses_camera.csv').write_text('segment,index,x_mm,y_mm,z_mm,qx,qy,qz,qw\n1,0,0,0,300,0,0,0,1\n1,1,2,0,300,0,0,0,1\n')
    cfg=w.load_calibration(w.config_file('autoweld_calibration','calibration.yaml'))
    cfg['hand_eye'].update(status='measured_validated', sdk_output_direction='T_flange_camera', result=dict(transform='T_flange_camera',camera_serial=serial,
        translation_m=[0.,0.,0.],quaternion_xyzw=[0.,0.,0.,1.],homogeneous_matrix=np.eye(4).tolist()))
    monkeypatch.setattr(w,'load_calibration',lambda _:cfg)
    path,meta=w.planning_inputs(folder,1,[1.,0.,0.],[2.,0.])
    assert np.allclose(path[0,:3,3],[.011,.022,.330])
    assert meta['task_id']==task.name
    ply.write_text('changed')
    with pytest.raises(ValueError,match='绑定失败'):
        w.planning_inputs(folder,1,[0.]*3,[0.]*2)


def test_execution_checks_ack_and_actual_final_joints(monkeypatch):
    from autoweld_operator import motion
    from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
    scene = PlanningScene()
    scene.world.collision_objects = [CollisionObject(id='test_workpiece')]
    scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='Link6')]
    traj = trajectory()
    class FakeAction:
        def __init__(self,*args):
            pass
        def wait_for_server(self,**kwargs):
            return True
        def send_goal_async(self,goal):
            assert goal.trajectory == traj
            reply=SimpleNamespace(status=motion.GoalStatus.STATUS_SUCCEEDED,
                                  result=SimpleNamespace(error_code=SimpleNamespace(val=1)))
            return SimpleNamespace(accepted=True,get_result_async=lambda:reply)
    monkeypatch.setattr(motion,'ActionClient',FakeAction)
    client=SimpleNamespace(scene=lambda:scene,scene_key=Motion.scene_key,robot=lambda *_:'{5}',
                           node=None,wait=lambda result,_:result)
    q=iter([np.zeros(6),np.full(6,.01)])
    client.angles=lambda:next(q)
    assert Motion.execute_phase(client,traj,Motion.scene_key(scene)) == 0
    q=iter([np.zeros(6),np.full(6,.03)])
    with pytest.raises(ValueError,match='终点|最终关节偏差'):
        Motion.execute_phase(client,traj,Motion.scene_key(scene))


def test_capture_requires_matching_saved_roi_and_profile(tmp_path):
    from autoweld_camera.roi import default_roi_path, save_3d_roi
    app = QApplication.instance() or QApplication([])
    win = Workbench(tmp_path, False)
    assert win.roi.isEnabled() and not win.capture.isEnabled()
    name = 'handeye'
    serial = w.load_profile(w.config_file('autoweld_camera','mecheye_profiles.yaml'), name)['camera']['serial']
    preset = default_roi_path(tmp_path, serial, name)
    save_3d_roi(preset, {axis: [0.,10.] for axis in 'xyz'}, serial, name)
    win.roi_returned(preset)
    assert win.capture.isEnabled()
    win.profile.setCurrentText('welding_scan')
    assert not win.capture.isEnabled()
    win.close()
    app.processEvents()


def test_offline_roi_picker_cancel_preserves_result_and_fullscreen(tmp_path):
    from PyQt5.QtCore import QTimer, Qt
    from PyQt5.QtWidgets import QFileDialog
    app = QApplication.instance() or QApplication([])
    win = Workbench(tmp_path, False, offline=True)
    win.showFullScreen()
    win.folder = tmp_path
    seen = []
    def cancel():
        dialog = app.activeModalWidget()
        seen.append((dialog.parentWidget(), dialog.isVisible(), dialog.fileMode(),
                     dialog.testOption(QFileDialog.DontUseNativeDialog), dialog.windowModality()))
        dialog.reject()
    QTimer.singleShot(100, cancel)
    assert win.roi.isEnabled() and not win.capture.isEnabled()
    win.roi.click()
    assert seen == [(win, True, QFileDialog.Directory, True, Qt.WindowModal)]
    assert win.folder == tmp_path and win.isFullScreen() and win.roi_window is None
    win.toggle_fullscreen()
    assert not win.isFullScreen()
    win.close()
    app.processEvents()


def test_title_buttons_work_in_fullscreen(tmp_path):
    from PyQt5.QtWidgets import QToolButton
    app = QApplication.instance() or QApplication([])
    win = Workbench(tmp_path, False, offline=True)
    win.showFullScreen()
    buttons = {b.accessibleName(): b for b in win.menuBar().findChildren(QToolButton)}
    assert all(buttons[s].isVisible() for s in ('最小化', '还原为小窗', '关闭窗口'))
    buttons['还原为小窗'].click()
    assert not win.isFullScreen() and not win.isMaximized()
    win.zoom.click()
    assert win.isMaximized()
    buttons['最小化'].click()
    assert win.isMinimized()
    buttons['关闭窗口'].click()
    assert not win.isVisible()
    app.processEvents()


def test_fullscreen_history_file_picker_opens_and_submits_exact_ply(tmp_path, monkeypatch):
    from PyQt5.QtCore import QTimer
    from PyQt5.QtWidgets import QFileDialog, QLineEdit
    from autoweld_operator import workbench
    app = QApplication.instance() or QApplication([])
    win = Workbench(tmp_path, False, offline=True)
    win.showFullScreen()
    ply = tmp_path / 'selected.ply'
    ply.touch()
    selected = []
    monkeypatch.setattr(workbench, 'extract_view', lambda path, root: selected.append((path, root)))
    monkeypatch.setattr(win, 'work', lambda text, run, done: run())
    seen = []
    def select():
        picker = app.activeModalWidget()
        seen.append((picker.parentWidget(), picker.isVisible(), picker.fileMode()))
        picker.findChild(QLineEdit, "fileNameEdit").setText(str(ply))
        QTimer.singleShot(1000, picker.reject)
        picker.accept()
    QTimer.singleShot(100, select)
    win.file.click()
    assert seen == [(win, True, QFileDialog.ExistingFile)]
    assert selected == [(ply, tmp_path)]
    win.close()


def test_accepted_handeye_requires_consistent_frames_direction_and_4x4():
    cfg = w.load_calibration(w.config_file('autoweld_calibration', 'calibration.yaml'))
    hand = cfg['hand_eye']
    hand.update(status='measured_validated', sdk_output_direction='T_camera_flange', result={
        'camera_serial': 'test', 'transform': 'T_flange_camera', 'translation_m': [0, 0, 0],
        'quaternion_xyzw': [0, 0, 0, 1], 'homogeneous_matrix': np.eye(4).tolist()})
    assert np.array_equal(w.validated_hand_eye(cfg), np.eye(4))
    hand['result']['homogeneous_matrix'] = [np.eye(4).tolist()]
    with pytest.raises(ValueError, match='矩阵'):
        w.validated_hand_eye(cfg)
    hand['robot_pose_input'] = 'T_base_welding_tcp'
    with pytest.raises(ValueError, match='坐标系'):
        w.validated_hand_eye(cfg)
