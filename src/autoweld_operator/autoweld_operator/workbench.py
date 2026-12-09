"""Qt operator console, using the installed camera and seam tools."""
import argparse
import csv
import json
import sys
from pathlib import Path
from uuid import uuid4

import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import Qt, QProcess, QThread, QUrl
from PyQt5.QtGui import QDesktopServices, QPixmap
from PyQt5.QtWidgets import (QApplication, QComboBox, QDoubleSpinBox,
                             QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QMessageBox, QProgressBar, QPushButton, QSizePolicy, QVBoxLayout, QWidget)
from rosidl_runtime_py.convert import message_to_ordereddict
from autoweld_camera.operator_window import OperatorWindow
from autoweld_camera.profiles import load_profile, validate_capture_profile
from autoweld_camera.roi import default_roi_path, load_3d_roi
from autoweld_calibration.tcp import load_calibration, tcp_transform

from .motion import Motion, STANDOFF_M
from .workflow import (base_path, capture, config_file, extract_view, flange, load_segment,
                       planning_inputs, save_record, utc, validated_hand_eye)


class Job(QThread):
    def __init__(self, fn):
        super().__init__()
        self.fn, self.value, self.error = fn, None, None

    def run(self):
        try:
            self.value = self.fn()
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__


class Workbench(OperatorWindow):
    def __init__(self, root, allow_execution, offline=False):
        super().__init__()
        self.root, self.allow_execution = root, allow_execution
        self.offline = offline
        self.folder = self.live_ply = self.plan = self.job = self.roi_window = None
        self.phase = 0
        self.source_pixmap = None
        self.cloud_pixmap = None
        self.setWindowTitle('AutoWeld · 相贯管路径工作台')
        layout = QHBoxLayout()
        left = QVBoxLayout()
        def box(title):
            group = QGroupBox(title)
            controls = QGridLayout(group)
            left.addWidget(group)
            return controls
        source = box('1   取景和采集')
        self.profile = QComboBox()
        self.profile.addItems(['handeye','welding_scan','debug'])
        source.addWidget(QLabel('相机 profile'),0,0)
        source.addWidget(self.profile,0,1)
        def button(grid, row, title, fn):
            btn = QPushButton(title)
            btn.clicked.connect(fn)
            grid.addWidget(btn,row,0,1,2)
            return btn
        self.roi = button(source,1,'打开历史采集 · 预览 ROI…' if offline else '相机取景 · 设置 3D 裁剪框',self.open_roi)
        self.capture = button(source,2,'按已保存的 3D 框拍照并提取',self.capture_view)
        self.file = button(source,3,'从已有裁剪 PLY 提取焊缝…',self.open_file)
        offsets = box('2   弧段与路径偏置')
        self.segment = QComboBox()
        offsets.addWidget(QLabel('可见弧段'),0,0)
        offsets.addWidget(self.segment,0,1)
        self.offsets = []
        for i,label in enumerate(('Base X','Base Y','Base Z','沿曲线横向 +Y','沿枪轴 +Z'),1):
            field = QDoubleSpinBox()
            field.setRange(-20,20)
            field.setDecimals(2)
            field.setSingleStep(.1)
            field.setSuffix(' mm')
            offsets.addWidget(QLabel(label),i,0)
            offsets.addWidget(field,i,1)
            self.offsets.append(field)
            field.valueChanged.connect(self.invalidate)
        self.segment.currentIndexChanged.connect(self.invalidate)
        self.profile.currentTextChanged.connect(self.profile_changed)
        planning = box('3   轨迹审核与无弧空走')
        self.sim = button(planning,0,'模拟摆放 · 试规划',lambda: self.make_plan(True))
        self.real = button(planning,1,'按拍照位姿规划',lambda: self.make_plan(False))
        self.rviz = button(planning,2,'显示 RViz 预览窗口',self.show_rviz)
        self.execute = button(planning,3,'执行已审核轨迹',self.execute_next)
        self.plan_hint = QLabel()
        self.plan_hint.setWordWrap(True)
        planning.addWidget(self.plan_hint,4,0,1,2)
        self.window_switch = QProcess(self)
        self.window_switch.finished.connect(self.window_switch_finished)
        self.window_switch.errorOccurred.connect(self.window_switch_error)
        left.addStretch()
        layout.addLayout(left,1)
        right = QVBoxLayout()
        self.info = QLabel()
        self.info.setWordWrap(True)
        self.info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        right.addWidget(self.info)
        self.image = QLabel('打开裁剪 PLY 或重新拍照，查看本次焊缝')
        self.image.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(420,280)
        self.image.setStyleSheet('background:#20272b;color:white')
        right.addWidget(QLabel('原始相机图像 · 红色焊缝投影'))
        right.addWidget(self.image,1)
        right.addWidget(QLabel('点云投影 · 红色焊缝（静态图片，交互点云见结果 review.ply）'))
        self.cloud_image = QLabel('提取完成后显示点云焊缝')
        self.cloud_image.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        self.cloud_image.setAlignment(Qt.AlignCenter)
        self.cloud_image.setMinimumSize(420,200)
        self.cloud_image.setStyleSheet('background:#20272b;color:white')
        right.addWidget(self.cloud_image,1)
        self.review = QPushButton('浏览本次结果文件…')
        self.review.clicked.connect(self.browse_results)
        right.addWidget(self.review)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(Qt.TextSelectableByMouse)
        right.addWidget(self.status)
        self.progress = QProgressBar()
        self.progress.setRange(0, 0)
        right.addWidget(self.progress)
        layout.addLayout(right,2)
        central = QWidget()
        central.setLayout(layout)
        self.setCentralWidget(central)
        self.status.setText('打开已有裁剪 PLY，然后选一段弧，在 RViz 查看模拟轨迹。' if offline else
                            '先取景并保存 3D 裁剪框。机器人停稳后，再按已保存的框拍照并提取焊缝。')
        self.profile_changed()

    def check_capture_setup(self):
        self.profile_error = self.roi_error = ''
        if self.offline:
            return
        name = self.profile.currentText()
        try:
            config = config_file('autoweld_camera','mecheye_profiles.yaml')
            serial = validate_capture_profile(load_profile(config,name))['camera']['serial']
        except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
            self.profile_error = f'相机配置 {name} 尚不可用：{error}'
            return
        try:
            preset = default_roi_path(self.root,serial,name)
            if not preset.is_file():
                self.roi_error = '请先在取景窗保存默认 3D 裁剪框。'
            else:
                load_3d_roi(preset,serial,name)
        except (OSError, ValueError, KeyError, yaml.YAMLError) as error:
            self.roi_error = f'请重新保存 3D 裁剪框：{error}'

    def profile_changed(self):
        self.check_capture_setup()
        self.clear_source()
        if self.profile_error or self.roi_error:
            self.status.setText(self.profile_error or self.roi_error)
        elif not self.offline:
            self.status.setText('已有该相机配置的默认 3D 框，可重新取景，或在机器人停稳后拍照。')

    def clear_source(self):
        self.folder = self.live_ply = None
        self.segment.clear()
        self.source_pixmap = None
        self.cloud_pixmap = None
        self.image.setText('请选择当前任务点云')
        self.cloud_image.setText('请选择当前任务点云')
        self.invalidate()

    def invalidate(self):
        if self.plan:
            self.status.setText('计划已失效。RViz 仍可能显示上一次预览，请重新规划。')
        self.plan = None
        self.phase = 0
        self.refresh()

    def refresh(self):
        busy = self.job is not None or self.roi_window is not None
        ready = bool(self.folder and self.segment.count())
        try:
            calibration = load_calibration(config_file('autoweld_calibration','calibration.yaml'))
            hand = calibration['hand_eye']
            accepted = hand.get('status') == 'measured_validated'
            if accepted:
                tcp_transform(calibration)
                validated_hand_eye(calibration)
            calibration_state = '正式手眼已录入' if accepted else '正式手眼待验收 · 可提取焊缝和模拟摆放'
        except (OSError, ValueError, KeyError, AttributeError, yaml.YAMLError) as error:
            accepted, calibration_state = False, f'几何标定读取失败：{error}'
        self.info.setText(('离线演练' if self.offline else '现场工作台')+'    |    '+calibration_state+
                          ('    |    允许逐段确认空走' if self.allow_execution else '    |    仅规划')+
                          (f'\n结果：{self.folder}' if self.folder else ''))
        self.file.setEnabled(not busy)
        self.progress.setVisible(self.job is not None)
        self.profile.setEnabled(not busy and not self.offline)
        self.roi.setEnabled(not busy and not self.profile_error)
        self.roi.setToolTip(self.profile_error)
        self.capture.setEnabled(not busy and not self.offline and not (self.profile_error or self.roi_error))
        self.capture.setToolTip(self.profile_error or self.roi_error or '新建任务，读取静止的 Tool0 位姿并拍摄一帧。')
        for widget in [self.segment,*self.offsets,self.review,self.sim]:
            widget.setEnabled(not busy and ready)
        self.real.setEnabled(not busy and ready and accepted and not self.offline)
        self.real.setToolTip('需要正式手眼验收和当前拍照记录；不能使用未验证候选外参。')
        self.execute.setToolTip('需要正式手眼、--allow-execution、真实拍照任务及成功审核的非模拟规划。')
        self.rviz.setEnabled(not busy and self.window_switch.state() == QProcess.NotRunning)
        self.execute.setEnabled(bool(not busy and accepted and not self.offline and self.allow_execution and self.plan and
                                     self.live_ply and not self.plan['simulation'] and self.phase<2
                                     and self.plan['audit']['rviz_preview_delivered']))
        self.execute.setText(('确认空走 · 接近起点','确认空走 · 循迹并退出','本次空走已完成')[self.phase])
        if not accepted:
            hint = '正式手眼未验收：仅可模拟规划，禁止将模拟轨迹用于真机。'
        elif self.offline:
            hint = '离线模式：不连接或执行真实机器人。'
        elif not self.allow_execution:
            hint = '仅规划模式：真实空走需显式启用，并通过轨迹和碰撞检查。'
        else:
            hint = '真实空走需本次拍照记录、成功规划和 RViz 审核；每一阶段单独确认。'
        self.plan_hint.setText(hint)

    def show_rviz(self):
        if self.window_switch.state() != QProcess.NotRunning:
            return
        self.rviz.setEnabled(False)
        self.statusBar().showMessage('正在切换到本次 RViz 预览窗口…')
        self.window_switch.start(sys.executable, ['-m','autoweld_operator.rviz_window'])

    def window_switch_finished(self, code, status):
        detail = bytes(self.window_switch.readAllStandardError()).decode(errors='replace').strip()
        if code == 0 and status == QProcess.NormalExit:
            self.statusBar().showMessage('已显示 RViz。可用 Alt+Tab 返回工作台。', 6000)
        else:
            self.statusBar().showMessage(detail.splitlines()[-1] if detail else '切换失败，请用 Alt+Tab 选择 RViz。')
        self.refresh()

    def window_switch_error(self, error):
        if error == QProcess.FailedToStart:
            self.statusBar().showMessage('窗口切换工具启动失败，请用 Alt+Tab 选择 RViz。')
            self.refresh()

    def work(self, text, function, done):
        self.status.setText(text)
        self.job = Job(function)
        def finish():
            worker = self.job
            self.job = None
            try:
                if worker.error is not None:
                    raise RuntimeError(worker.error)
                done(worker.value)
            except Exception as error:
                self.invalidate()
                self.status.setText(f'未完成：{error}')
            worker.deleteLater()
            self.refresh()
        self.job.finished.connect(finish)
        self.refresh()
        self.job.start()

    def open_roi(self):
        if self.roi_window is not None or self.job is not None:
            return
        archive = None
        if self.offline:
            selected = self.choose_path('选择历史采集文件夹（含 raw/pointcloud.ply）', self.root)
            if not selected:
                return
            archive = Path(selected)
            if not any((archive / p).is_file() for p in ('raw/pointcloud.ply','pointcloud.ply')):
                self.status.setText('请选择含 raw/pointcloud.ply 的采集目录，或其 raw 子目录。')
                return
        try:
            from autoweld_camera.workbench import Workbench as RoiWorkbench
            config = config_file('autoweld_camera','mecheye_profiles.yaml')
            window = RoiWorkbench(config,self.profile.currentText(),archive,parent=self)
        except (ImportError, OSError, ValueError, KeyError, RuntimeError, yaml.YAMLError) as error:
            self.status.setText(f'无法打开取景窗口：{error}')
            return
        self.roi_window = window
        window.setAttribute(Qt.WA_DeleteOnClose)
        window.returned.connect(self.roi_returned)
        self.refresh()
        window.showFullScreen()
        window.raise_()
        window.activateWindow()

    def roi_returned(self, saved):
        self.roi_window = None
        self.check_capture_setup()
        if saved:
            self.clear_source()
            self.status.setText(f'已保存默认 3D 框。机器人停稳后可重新拍照并提取。\n{saved}')
        elif self.offline:
            self.status.setText('已返回离线工作台。可从已有裁剪 PLY 提取焊缝。')
        else:
            self.status.setText(self.profile_error or self.roi_error or '已返回工作台，下一次拍照使用已保存的默认 3D 框。')
        self.refresh()


    def capture_view(self):
        profile = self.profile.currentText()
        self.clear_source()
        def run():
            with Motion() as client:
                ply = capture(self.root,profile,client.read_robot)
            return extract_view(ply,self.root),ply
        self.work('正在读取 Tool0、重新拍照并提取…',run,self.show_result)

    def open_file(self):
        path = self.choose_path('选择历史裁剪 PLY 文件（相机系，毫米）', self.root, '点云 (*.ply *.PLY)')
        if path:
            self.clear_source()
            self.work('正在离线提取…',lambda:(extract_view(Path(path),self.root),None),self.show_result)

    def browse_results(self):
        path = self.choose_path('本次提取结果 · 选择文件查看', self.folder, '全部文件 (*)')
        if path and not QDesktopServices.openUrl(QUrl.fromLocalFile(path)):
            self.message(QMessageBox.Warning, '无法打开结果文件', path)

    def show_result(self, result):
        self.folder,self.live_ply = result
        report = json.loads((self.folder/'report.json').read_text())
        self.segment.clear()
        self.segment.addItems([str(i) for i in range(1,report['segments']+1)])
        img = self.folder/'camera_overlay.jpg'
        self.source_pixmap = QPixmap(str(img))
        self.cloud_pixmap = QPixmap(str(self.folder/'cloud_projection.png'))
        if self.source_pixmap.isNull():
            self.image.setText('无同次配对原图，不能生成可靠的 RGB 焊缝投影')
        if self.cloud_pixmap.isNull():
            self.cloud_image.setText('未生成点云投影，请查看本次结果文件')
        self.resize_preview()
        self.status.setText(f'相机图与点云投影分别显示。{report["segments"]} 段，共 {report["path_points"]} 点。图示为原始提取线，偏置后的运动请在 RViz 审核。')
        self.refresh()

    def resize_preview(self):
        if self.source_pixmap is not None and not self.source_pixmap.isNull():
            self.image.setPixmap(self.source_pixmap.scaled(self.image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        if self.cloud_pixmap is not None and not self.cloud_pixmap.isNull():
            self.cloud_image.setPixmap(self.cloud_pixmap.scaled(self.cloud_image.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))

    def resizeEvent(self,event):
        super().resizeEvent(event)
        self.resize_preview()

    def make_plan(self, simulation):
        self.invalidate()
        folder, seg = self.folder, int(self.segment.currentText())
        offsets = [w.value() for w in self.offsets]
        def run():
            with Motion() as client:
                if simulation:
                    cfg = load_calibration(config_file('autoweld_calibration','calibration.yaml'))
                    tcp = tcp_transform(cfg)['homogeneous_matrix']
                    camera = load_segment(folder,seg)
                    # Position the selected curve at a nominal joint pose for software rehearsal.
                    virtual_start = np.array([0.,.43,-1.47,-.26,1.72,0.])
                    anchor, = client.fk(virtual_start,['welding_tcp'])
                    base_camera = anchor @ np.linalg.inv(camera[0])
                    path = base_path(camera,base_camera,np.eye(4),offsets[:3],offsets[3:])
                    meta = dict(simulation=True, synthetic_base_camera=base_camera.tolist(),
                                virtual_start_rad=virtual_start.tolist(), result_id=folder.name,
                                segment=seg,base_offset_mm=offsets[:3],local_yz_offset_mm=offsets[3:])
                else:
                    if self.live_ply and Path(json.loads((folder/'report.json').read_text())['input']) != self.live_ply:
                        raise ValueError('结果与本次拍照任务不符')
                    path,meta = planning_inputs(folder,seg,offsets[:3],offsets[3:])
                    tcp = meta['tcp_matrix']
                steps,durations,scene_key,audit = client.plan(path,tcp,virtual_start if simulation else None)
            plan_dir = folder/('plan_'+uuid4().hex[:12])
            plan_dir.mkdir()
            with (plan_dir/'poses_base.csv').open('x') as f:
                writer = csv.writer(f)
                writer.writerow(['index','x_m','y_m','z_m','qx','qy','qz','qw'])
                for i,point in enumerate(path):
                    writer.writerow([i,*point[:3,3],*Rotation.from_matrix(point[:3,:3]).as_quat()])
            save_record(plan_dir/'plan.json',dict(metadata=meta,simulated_placement=simulation,created=utc(),
                        stage_seconds=durations,scene_sha256=scene_key,model_fk_checks=audit,
                        trajectories=[message_to_ordereddict(t) for t in steps]))
            return dict(steps=steps,seconds=durations,scene=scene_key,simulation=simulation,dir=plan_dir,meta=meta,audit=audit)
        def done(plan):
            self.plan = plan
            dur = plan['seconds']
            preview = ('RViz 青绿色机械臂循环预览，灰色为场景姿态' if plan['audit']['rviz_preview_delivered']
                       else '未确认 RViz 收到轨迹，请检查预览窗口后重新规划')
            self.status.setText(f'{"模拟摆放（不可执行）" if simulation else "真实拍照坐标"} · {preview}。接近 {dur[0]:.1f}s，循迹及退出 {dur[1]:.1f}s。'
                                f'模型 TCP 最大偏差 {plan["audit"]["max_tcp_error_mm"]:.2f} mm、{plan["audit"]["max_tcp_error_deg"]:.2f}°。\n{plan["dir"]}')
            if plan['audit']['rviz_preview_delivered']:
                self.show_rviz()
        self.work('正在规划接近、完整弧段和退出…',run,done)

    def execute_next(self):
        plan,phase = self.plan,self.phase
        if (self.offline or not self.allow_execution or not self.live_ply or not plan
                or plan['simulation'] or not plan['audit']['rviz_preview_delivered'] or phase not in (0,1)):
            return
        label = ('接近起点','循迹并退出')[phase]
        if self.message(QMessageBox.Question,'本次真实机械臂空走',
                f'执行「{label}」？请确认 RViz 已审核、碰撞模型与现场一致、工件固定、禁弧且工作区无人。\n{plan["dir"].name}',
                QMessageBox.Yes|QMessageBox.No,QMessageBox.No) != QMessageBox.Yes:
            return
        def run():
            m = plan['meta']
            targets,current = planning_inputs(self.folder,m['segment'],m['base_offset_mm'],m['local_yz_offset_mm'])
            if current != m:
                raise ValueError('标定、路径或采集记录已变化，请重新规划')
            path = plan['dir']/f'phase_{phase+1}.json'
            save_record(path,dict(stage=label,status='requested',time=utc()))
            try:
                with Motion() as client:
                    err = client.execute_phase(plan['steps'][phase],plan['scene'])
                    reading = client.read_robot()
                    if reading['mode'] != 5:
                        raise ValueError('执行返回后未确认机器人静止在已使能状态')
                    actual = flange(reading['pose']) @ np.asarray(m['tcp_matrix'])
                    goal = targets[0 if phase == 0 else -1].copy()
                    goal[:3,3] -= STANDOFF_M * goal[:3,2]
                    delta_mm = float(np.linalg.norm(actual[:3,3]-goal[:3,3])*1000)
                    delta_deg = float(np.degrees(Rotation.from_matrix(actual[:3,:3].T @ goal[:3,:3]).magnitude()))
            except Exception as error:
                save_record(path,dict(stage=label,status='not_confirmed',error=str(error),time=utc()))
                raise
            save_record(path,dict(stage=label,status='completed',max_final_joint_error_deg=err,
                                  controller=reading, tcp_target_base_m=goal.tolist(), tcp_actual_base_m=actual.tolist(),
                                  endpoint_delta_mm=delta_mm,endpoint_delta_deg=delta_deg,time=utc()))
            return err,delta_mm,delta_deg
        def done(errors):
            self.phase += 1
            self.status.setText(f'{label}完成。终点最大关节偏差 {errors[0]:.3f}°，控制器 TCP 相对目标偏差 '
                                f'{errors[1]:.2f} mm / {errors[2]:.2f}°。请现场核对。')
        self.work(f'真实空走：{label}。现场停止请用控制器。',run,done)

    def closeEvent(self,event):
        if self.job or self.roi_window:
            self.status.setText('请等待当前操作完成并关闭 ROI 窗口。')
            event.ignore()
        else:
            event.accept()


def main():
    p = argparse.ArgumentParser(description='相贯管焊缝工作台')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--allow-execution',action='store_true',help='启用经规划和人工确认的无弧空走')
    mode.add_argument('--offline',action='store_true',help='仅使用历史点云和虚拟摆放')
    args = p.parse_args()
    app = QApplication([])
    win = Workbench(Path.home()/'pointdata',args.allow_execution,args.offline)
    win.resize(1080,680)
    win.showFullScreen()
    win.raise_()
    win.activateWindow()
    return app.exec_()
