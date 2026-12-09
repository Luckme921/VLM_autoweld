#!/usr/bin/env python3
"""Mech-Eye Welding SDK capture workbench; renders saved raw PLY, not ROS clouds."""

import argparse
from datetime import datetime
from pathlib import Path
import subprocess
import shutil
import sys
from tempfile import TemporaryDirectory

import numpy as np
import yaml
from PyQt5.QtCore import QPoint, QRect, Qt, QThread, QTimer, QUrl, pyqtSignal
from PyQt5.QtGui import QDesktopServices, QImage, QKeySequence, QPainter, QPen
from PyQt5.QtWidgets import (QApplication, QDialog, QDialogButtonBox, QDoubleSpinBox, QPlainTextEdit, QHBoxLayout, QLabel,
                             QMessageBox, QPushButton, QShortcut, QSplitter, QVBoxLayout, QWidget)
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from autoweld_camera.operator_window import OperatorWindow
from autoweld_camera.profiles import load_profile, validate_capture_profile
from autoweld_camera.roi import (adjust_bounds_mm, crop_ascii_xyz_ply, default_roi_path,
                                 filter_cloud_m, load_3d_roi, set_default_roi,
                                 normalize_rect, sample_preview_points,
                                 save_3d_roi, save_preview_roi)
import vtk
from vtkmodules.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor


class ImageRoi(QWidget):
    changed = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(480, 360)
        self.image = QImage()
        self.start = None
        self.end = None
        self.roi = None

    def set_image(self, image):
        if not self.image.isNull() and self.image.size() != image.size():
            self.roi = None
        self.image = image
        self.update()

    def image_rect(self):
        if self.image.isNull():
            return QRect()
        size = self.image.size()
        size.scale(self.size(), Qt.KeepAspectRatio)
        return QRect((self.width() - size.width()) // 2,
                     (self.height() - size.height()) // 2, size.width(), size.height())

    def pixel(self, point):
        box = self.image_rect()
        if box.isEmpty():
            return None
        return QPoint(max(0, min(self.image.width(),
                        round((point.x() - box.x()) * self.image.width() / box.width()))),
                      max(0, min(self.image.height(),
                        round((point.y() - box.y()) * self.image.height() / box.height()))))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton and not self.image.isNull():
            self.start = self.pixel(event.pos())
            self.end = self.start

    def mouseMoveEvent(self, event):
        if self.start is not None:
            self.end = self.pixel(event.pos())
            self.update()

    def mouseReleaseEvent(self, event):
        if self.start is None:
            return
        self.end = self.pixel(event.pos())
        try:
            self.roi = normalize_rect(self.start.x(), self.start.y(), self.end.x(), self.end.y(),
                                      self.image.width(), self.image.height())
            self.changed.emit(self.roi)
        except ValueError:
            self.roi = None
        self.start = self.end = None
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), Qt.black)
        box = self.image_rect()
        if not box.isEmpty():
            painter.drawImage(box, self.image)
            if self.roi:
                r = self.roi
                x = box.x() + round(r["x"] * box.width() / self.image.width())
                y = box.y() + round(r["y"] * box.height() / self.image.height())
                w = round(r["width"] * box.width() / self.image.width())
                h = round(r["height"] * box.height() / self.image.height())
                painter.setPen(QPen(Qt.yellow, 2))
                painter.drawRect(x, y, w, h)
        else:
            painter.setPen(Qt.white)
            painter.drawText(self.rect(), Qt.AlignCenter, "等待相机2D图像…")


class CaptureWorker(QThread):
    session_ready = pyqtSignal(object)
    status = pyqtSignal(str)

    def __init__(self, config, profile, camera_serial, bounds):
        super().__init__()
        self.config, self.profile = config, profile
        self.camera_serial, self.bounds = camera_serial, bounds

    def run(self):
        try:
            executable = Path(get_package_prefix("autoweld_camera")) / "lib/autoweld_camera/camera_capture"
            command = [str(executable), "--profile", self.profile, "--config", str(self.config),
                       "--preview"]
            self.status.emit("SDK单次采集：正在应用YAML运行时参数、采集并保存原始PLY…")
            with TemporaryDirectory(prefix="autoweld_roi_") as temp:
                if self.bounds is None:
                    command.append("--no-roi")
                else:
                    preset = save_3d_roi(Path(temp) / "roi_3d.yaml", self.bounds,
                                         self.camera_serial, self.profile)
                    command.extend(["--roi", str(preset)])
                result = subprocess.run(command, capture_output=True, text=True, timeout=240, check=False)
            if result.returncode:
                raise RuntimeError(result.stderr.strip() or result.stdout.strip() or "SDK capture failed")
            for line in result.stdout.splitlines():
                if line.startswith("Capture directory: "):
                    self.session_ready.emit(Path(line.split(": ", 1)[1]))
                elif line.startswith("Removed old preview: "):
                    self.status.emit(f"已清理旧预览：{line.split(': ', 1)[1]}")
            if "Capture directory: " not in result.stdout:
                raise RuntimeError("SDK capture succeeded without a session directory")
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
            self.status.emit(f"SDK预览采集失败：{error}")


class ExportWorker(QThread):
    status = pyqtSignal(str)

    def __init__(self, source, directory, bounds, serial, profile):
        super().__init__()
        self.source, self.directory = source, directory
        self.bounds, self.serial, self.profile = bounds, serial, profile

    def run(self):
        try:
            self.directory.mkdir(parents=True, exist_ok=False)
            save_3d_roi(self.directory / "roi_3d.yaml", self.bounds, self.serial, self.profile)
            source_info = {"source_ply": str(self.source)}
            for name in ("image_2d.png", "camera_snapshot.yaml"):
                companion = self.source.parent / name
                if companion.is_file():
                    shutil.copyfile(companion, self.directory / name)
            source_info["photo_pair_archived"] = all(
                (self.directory / name).is_file() for name in ("image_2d.png", "camera_snapshot.yaml"))
            (self.directory / "source.yaml").write_text(
                yaml.safe_dump(source_info), encoding="utf-8")
            target = self.directory / "roi_pointcloud.ply"
            count = crop_ascii_xyz_ply(self.source, target, self.bounds)
            self.status.emit(f"已导出 {count} 点：{target}")
        except (OSError, ValueError) as error:
            self.status.emit(f"导出失败：{error}")


class Workbench(OperatorWindow):
    returned = pyqtSignal(object)

    def __init__(self, config, profile, offline_dir=None, parent=None):
        super().__init__(parent)
        self.offline = offline_dir is not None
        self.archive_review = self.offline and parent is not None
        self.saved_default = None
        self.committed_bounds = None
        if parent is not None:
            self.setWindowModality(Qt.WindowModal)
        self.config, self.profile, self.offline_dir = config, profile, offline_dir
        self.camera_serial = load_profile(config, profile)["camera"]["serial"]
        self.worker = None
        self.export_worker = None
        self.full_cloud_m = None
        self.cloud_bounds_mm = None
        self.current_ply = None
        self.data_root = Path.home() / "pointdata"
        self.roi3d_mm = None
        self.roi3d_enabled = False
        self.roi_axis = "x"
        self.roi_limit = 0
        self.roi_step_mm = 5.0
        self.shortcuts = []
        self.setWindowTitle(f"AutoWeld · {'历史点云 ROI 预览' if self.offline else '相机取景与 3D 裁剪'} · {profile}")
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        controls = QHBoxLayout()
        layout.addLayout(controls)
        self.start_button = QPushButton("拍一帧预览（SDK）")
        self.start_button.clicked.connect(self.start_capture)
        controls.addWidget(self.start_button)
        edit = QPushButton("查看相机参数文件")
        edit.clicked.connect(self.view_config)
        controls.addWidget(edit)
        save = QPushButton("另存2D参考框（像素）")
        save.clicked.connect(self.save_roi)
        controls.addWidget(save)
        load = QPushButton("载入已有3D裁剪框")
        load.clicked.connect(self.load_preset)
        controls.addWidget(load)
        self.export_button = QPushButton("导出当前帧的裁剪 PLY")
        self.export_button.clicked.connect(self.export_current)
        controls.addWidget(self.export_button)
        roi_controls = QHBoxLayout()
        layout.addLayout(roi_controls)
        fit = QPushButton("B：重置为整幅点云")
        fit.setShortcut("B")
        fit.clicked.connect(self.fit_3d_roi)
        roi_controls.addWidget(fit)
        toggle = QPushButton("T：开/关3D裁剪")
        toggle.setShortcut("T")
        toggle.clicked.connect(self.toggle_3d_roi)
        roi_controls.addWidget(toggle)
        bounds_controls = QHBoxLayout()
        layout.addLayout(bounds_controls)
        for key, label, callback in (
            ("X", "X轴", lambda: self.select_axis("x")),
            ("Y", "Y轴", lambda: self.select_axis("y")),
            ("Z", "Z轴", lambda: self.select_axis("z")),
            ("N", "下界", lambda: self.select_limit(0)),
            ("M", "上界", lambda: self.select_limit(1)),
            ("[", "减小边界", lambda: self.adjust_3d_roi(-1)),
            ("]", "增大边界", lambda: self.adjust_3d_roi(1))):
            button = QPushButton(f"{key}：{label}")
            if key in ("[", "]"):
                button.setAutoRepeat(True)
                button.setAutoRepeatDelay(350)
                button.setAutoRepeatInterval(80)
                button.setToolTip("点一次调一步，按住连续调整，松开停止")
            button.clicked.connect(callback)
            bounds_controls.addWidget(button)
            shortcut = QShortcut(QKeySequence(key), self)
            shortcut.setContext(Qt.WindowShortcut)
            shortcut.activated.connect(callback)
            self.shortcuts.append(shortcut)
        self.save_default = QPushButton("K：设为默认3D裁剪框")
        self.save_default.clicked.connect(self.save_3d_roi)
        roi_controls.addWidget(self.save_default)
        self.save_default.setShortcut("K")
        bounds_controls.addWidget(QLabel("步长 mm"))
        step = QDoubleSpinBox()
        step.setRange(0.1, 100.0)
        step.setDecimals(1)
        step.setSingleStep(1.0)
        step.setValue(self.roi_step_mm)
        step.valueChanged.connect(lambda value: setattr(self, "roi_step_mm", value))
        bounds_controls.addWidget(step)
        roi_controls.addStretch()
        self.use_roi = None
        if parent is not None:
            if not self.archive_review:
                self.use_roi = QPushButton("保存 3D 框并返回工作台")
                self.use_roi.clicked.connect(self.save_and_return)
                roi_controls.addWidget(self.use_roi)
            back = QPushButton("返回工作台")
            back.clicked.connect(self.close)
            roi_controls.addWidget(back)
        if self.archive_review:
            for widget in (edit, save):
                widget.setEnabled(False)
        views = QSplitter(Qt.Horizontal)
        layout.addWidget(views, 1)
        self.image = ImageRoi()
        self.image.setMinimumSize(240, 240)
        views.addWidget(self.image)
        self.vtk_widget = QVTKRenderWindowInteractor(central)
        views.addWidget(self.vtk_widget)
        views.setStretchFactor(0, 1)
        views.setStretchFactor(1, 3)
        views.setSizes([340, 1020])
        self.renderer = vtk.vtkRenderer()
        self.renderer.SetBackground(0.08, 0.10, 0.14)
        self.vtk_widget.GetRenderWindow().AddRenderer(self.renderer)
        self.vtk_widget.Initialize()
        self.vtk_widget.GetRenderWindow().GetInteractor().SetInteractorStyle(
            vtk.vtkInteractorStyleTrackballCamera())
        axes = vtk.vtkAxesActor()
        axes.AxisLabelsOff()
        self.orientation = vtk.vtkOrientationMarkerWidget()
        self.orientation.SetOrientationMarker(axes)
        self.orientation.SetInteractor(self.vtk_widget.GetRenderWindow().GetInteractor())
        self.orientation.SetViewport(0.0, 0.0, 0.18, 0.25)
        self.orientation.SetEnabled(1)
        self.orientation.InteractiveOff()
        self.cloud_seen = False
        self.placeholder = vtk.vtkTextActor()
        self.placeholder.SetInput("Waiting for 3D point cloud...")
        self.placeholder.GetTextProperty().SetColor(0.9, 0.9, 0.9)
        self.placeholder.SetPosition(20, 20)
        self.renderer.AddActor2D(self.placeholder)
        reset_view = QPushButton("重置3D视角")
        reset_view.clicked.connect(self.reset_3d_view)
        controls.addWidget(reset_view)
        layout.addWidget(QLabel("3D操作：左键旋转，中键/Shift+左键平移，滚轮缩放；场景中白球是相机原点(0,0,0)mm，X红/Y绿/Z蓝。"))
        self.status_label = QLabel("尚未拍照。点击 拍一帧预览（SDK）；先关闭官方相机节点，界面不会自动采集。")
        layout.addWidget(self.status_label)
        self.params_label = QLabel("实际相机参数：等待SDK采集快照；YAML参数仅在点击拍照时应用并读回。")
        layout.addWidget(self.params_label)
        self.image.changed.connect(lambda roi: self.status_label.setText(f"2D像素ROI: {roi}（尚非3D裁剪）"))
        self.roi_label = QLabel()
        layout.addWidget(self.roi_label)
        for label in (self.status_label, self.params_label, self.roi_label):
            label.setWordWrap(True)
        preset = default_roi_path(self.data_root, self.camera_serial, self.profile)
        if not self.archive_review and (preset.exists() or preset.is_symlink()):
            self.restore_roi(preset)
            self.committed_bounds = self.roi3d_mm
        self.update_roi_label()
        if offline_dir:
            self.start_button.setText("历史帧 · 离线查看")
            if self.archive_review:
                self.start_button.setToolTip("历史预览只用于检查裁剪范围，现场拍照使用单独保存的默认框。")
            self.start_button.setEnabled(False)
            QTimer.singleShot(0, self.load_offline)

    def start_capture(self):
        if self.offline or (self.worker and self.worker.isRunning()):
            return
        self.start_button.setEnabled(False)
        self.status_label.setText("SDK正在采集，完成后会从本次保存的PLY路径加载；请勿同时运行官方相机节点。")
        self.worker = CaptureWorker(self.config, self.profile, self.camera_serial,
                                    self.roi3d_mm if self.roi3d_enabled else None)
        self.worker.session_ready.connect(self.load_session)
        self.worker.status.connect(self.status_label.setText)
        self.worker.status.connect(lambda message: print(f"[camera_workbench] {message}", flush=True))
        self.worker.finished.connect(lambda: self.start_button.setEnabled(True))
        self.worker.start()

    def load_session(self, session):
        self.offline_dir = Path(session)
        self.load_offline()

    def load_offline(self):
        """Preview a prior AutoWeld capture without any ROS or camera connection."""
        from vtkmodules.util.numpy_support import vtk_to_numpy
        raw = self.offline_dir / "raw" if (self.offline_dir / "raw").is_dir() else self.offline_dir
        image_path, ply_path = raw / "image_2d.png", raw / "pointcloud.ply"
        if not ply_path.is_file():
            self.status_label.setText(f"离线目录缺少 pointcloud.ply：{raw}")
            return
        self.status_label.setText(f"正在读取PLY：{raw}")
        if image_path.is_file():
            image = QImage(str(image_path))
            if image.isNull():
                self.status_label.setText(f"无法解码2D图像：{image_path}")
                return
            self.image.set_image(image)
        else:
            self.image.set_image(QImage())
        reader = vtk.vtkPLYReader()
        reader.SetFileName(str(ply_path))
        reader.Update()
        points = reader.GetOutput().GetPoints()
        if points is None or not points.GetNumberOfPoints():
            self.status_label.setText(f"PLY无有效点：{ply_path}")
            return
        xyz_mm = vtk_to_numpy(points.GetData())
        finite = xyz_mm[np.isfinite(xyz_mm).all(axis=1)]
        if not len(finite):
            self.status_label.setText(f"PLY无有限XYZ：{ply_path}")
            return
        self.cloud_bounds_mm = {axis: [float(np.floor(lo)), float(np.ceil(hi))]
                                for axis, lo, hi in zip("xyz", finite.min(axis=0), finite.max(axis=0))}
        self.current_ply = ply_path
        self.show_cloud(np.asarray(sample_preview_points(xyz_mm), dtype=float) / 1000.0)
        self.params_label.setText("当前帧没有相机参数快照。")
        snapshot = raw / "camera_snapshot.yaml"
        if snapshot.is_file():
            data = yaml.safe_load(snapshot.read_text(encoding="utf-8")) or {}
            user_set = data.get("device_user_set", "?")
            scan_2d = data.get("scan_2d") or {}
            scan_3d = data.get("scan_3d") or {}
            self.params_label.setText(
                f"本次SDK实际参数：UserSet={user_set}；2D={scan_2d.get('exposure_mode', '?')} / "
                f"{scan_2d.get('exposure_time_ms', '?')} ms；3D曝光={scan_3d.get('exposure_sequence_ms', '?')} ms，"
                f"增益={scan_3d.get('gain_db', '?')} dB。完整快照：{snapshot}")
        cropped = raw.parent / "process" / "roi_pointcloud.ply"
        self.status_label.setText(f"原始PLY：{ply_path}（{points.GetNumberOfPoints()}点）" +
                                  (f"\n本次裁剪PLY：{cropped}" if cropped.is_file() else
                                   "\n本次无裁剪文件。可调整裁剪框后点击「导出当前帧的裁剪 PLY」。"))
        if self.archive_review:
            self.status_label.setText(f"历史原始点云：{ply_path}（{points.GetNumberOfPoints()} 点）。可调整边界预览，现场默认框保持原值。")
        print(f"[camera_workbench] 原始PLY：{ply_path}；完整点数={points.GetNumberOfPoints()}，"
              f"显示抽样点={len(self.full_cloud_m)}", flush=True)

    def select_axis(self, axis):
        self.roi_axis = axis
        self.status_label.setText(f"3D ROI当前编辑：{axis.upper()}轴，{'下界' if self.roi_limit == 0 else '上界'}；"
                                  f"步长{self.roi_step_mm:g} mm。")

    def select_limit(self, limit):
        self.roi_limit = limit
        self.select_axis(self.roi_axis)

    def fit_3d_roi(self):
        if self.full_cloud_m is None or not len(self.full_cloud_m):
            self.status_label.setText("尚无3D点云，不能初始化ROI。")
            return
        self.roi3d_mm = self.cloud_bounds_mm
        self.roi3d_enabled = True
        self.render_cloud()
        self.status_label.setText("裁剪框已重置为当前完整点云的 XYZ 范围。")

    def toggle_3d_roi(self):
        if self.roi3d_mm is None:
            self.fit_3d_roi()
            return
        self.roi3d_enabled = not self.roi3d_enabled
        self.render_cloud()
        self.status_label.setText(f"3D ROI {'开启' if self.roi3d_enabled else '关闭'}。")

    def adjust_3d_roi(self, direction):
        if self.roi3d_mm is None:
            self.status_label.setText("请先按 B 初始化整幅点云裁剪框，或载入已有3D裁剪框。")
            return
        try:
            self.roi3d_mm = adjust_bounds_mm(self.roi3d_mm, self.roi_axis, self.roi_limit,
                                              direction * self.roi_step_mm)
        except ValueError as error:
            self.status_label.setText(f"拒绝ROI调整：{error}")
            return
        self.roi3d_enabled = True
        self.render_cloud()
        self.status_label.setText(f"3D ROI相机系mm：{self.roi3d_mm}")

    def reset_3d_view(self):
        if self.full_cloud_m is None:
            self.status_label.setText("尚无3D点云，不能重置视角。")
            return
        self.renderer.ResetCamera()
        self.vtk_widget.GetRenderWindow().Render()

    def show_cloud(self, xyz):
        if not len(xyz):
            self.status_label.setText("本帧无有效3D点")
            return
        self.full_cloud_m = xyz
        self.render_cloud()

    def render_cloud(self):
        self.update_roi_label()
        if self.full_cloud_m is None:
            return
        from vtkmodules.util.numpy_support import numpy_to_vtk
        xyz = (filter_cloud_m(self.full_cloud_m, self.roi3d_mm)
               if self.roi3d_enabled and self.roi3d_mm else self.full_cloud_m)
        points = vtk.vtkPoints()
        points.SetData(numpy_to_vtk(np.ascontiguousarray(xyz, dtype=np.float32), deep=True))
        poly = vtk.vtkPolyData()
        poly.SetPoints(points)
        glyph = vtk.vtkVertexGlyphFilter()
        glyph.SetInputData(poly)
        glyph.Update()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(glyph.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.GetProperty().SetColor(0.25, 0.8, 0.95)
        actor.GetProperty().SetPointSize(3)
        self.renderer.RemoveAllViewProps()
        self.renderer.AddActor(actor)
        camera_axes = vtk.vtkAxesActor()
        camera_axes.SetTotalLength(0.10, 0.10, 0.10)  # displayed in meters; PLY coordinates converted from mm
        camera_axes.SetShaftTypeToCylinder()
        camera_axes.AxisLabelsOff()
        self.renderer.AddActor(camera_axes)
        origin = vtk.vtkSphereSource()
        origin.SetCenter(0.0, 0.0, 0.0)
        origin.SetRadius(0.006)
        origin_mapper = vtk.vtkPolyDataMapper()
        origin_mapper.SetInputConnection(origin.GetOutputPort())
        origin_actor = vtk.vtkActor()
        origin_actor.SetMapper(origin_mapper)
        origin_actor.GetProperty().SetColor(1.0, 1.0, 1.0)
        self.renderer.AddActor(origin_actor)
        if self.roi3d_enabled and self.roi3d_mm:
            x, y, z = (self.roi3d_mm[axis] for axis in "xyz")
            box = vtk.vtkCubeSource()
            box.SetBounds(x[0] / 1000.0, x[1] / 1000.0,
                          y[0] / 1000.0, y[1] / 1000.0,
                          z[0] / 1000.0, z[1] / 1000.0)
            edges = vtk.vtkExtractEdges()
            edges.SetInputConnection(box.GetOutputPort())
            box_mapper = vtk.vtkPolyDataMapper()
            box_mapper.SetInputConnection(edges.GetOutputPort())
            box_actor = vtk.vtkActor()
            box_actor.SetMapper(box_mapper)
            box_actor.GetProperty().SetColor(1.0, 0.85, 0.1)
            box_actor.GetProperty().SetLineWidth(2)
            self.renderer.AddActor(box_actor)
        if not len(xyz):
            text = vtk.vtkTextActor()
            text.SetInput("ROI contains no displayed points")
            text.GetTextProperty().SetColor(1.0, 0.4, 0.3)
            text.SetPosition(20, 20)
            self.renderer.AddActor2D(text)
        if not self.cloud_seen:
            self.renderer.ResetCamera()
            self.cloud_seen = True
        self.vtk_widget.GetRenderWindow().Render()

    def save_3d_roi(self):
        if self.archive_review:
            return False
        if self.roi3d_mm is None or not self.roi3d_enabled:
            self.message(QMessageBox.Warning, "无3D ROI", "先开启3D裁剪并调整边界。")
            return False
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = self.data_root / "roi_presets" / f"roi_3d_{stamp}.yaml"
        try:
            save_3d_roi(path, self.roi3d_mm, self.camera_serial, self.profile)
            set_default_roi(self.data_root, path, self.camera_serial, self.profile)
            self.committed_bounds = self.roi3d_mm
            self.saved_default = path
            self.status_label.setText(f"默认3D裁剪框已保存，下次同一相机及 profile 自动载入：{path}")
            print(f"[camera_workbench] 3D ROI 已保存：{path}", flush=True)
            return True
        except (OSError, ValueError) as error:
            self.message(QMessageBox.Critical, "保存失败", str(error))
            return False

    def save_and_return(self):
        if self.save_3d_roi():
            self.close()

    def update_roi_label(self):
        can_save = bool(self.roi3d_enabled and self.roi3d_mm and not self.archive_review)
        self.save_default.setEnabled(can_save)
        if self.use_roi is not None:
            self.use_roi.setEnabled(can_save)
        exporting = self.export_worker is not None and self.export_worker.isRunning()
        self.export_button.setEnabled(can_save and self.current_ply is not None and not exporting)
        if self.roi3d_enabled and self.roi3d_mm:
            limits = "   ".join(f"{axis.upper()} [{lo:g}, {hi:g}]" for axis, (lo, hi)
                                in self.roi3d_mm.items())
            self.roi_label.setText(f"当前 3D 裁剪框 · 相机系 mm   {limits}")
        else:
            self.roi_label.setText("显示整幅点云 · 3D 裁剪关闭")

    def restore_roi(self, path):
        try:
            self.roi3d_mm = load_3d_roi(path, self.camera_serial, self.profile)
        except (OSError, ValueError, yaml.YAMLError) as error:
            self.status_label.setText(f"无法载入3D裁剪框：{error}")
            return
        self.roi3d_enabled = True
        self.render_cloud()
        self.status_label.setText(f"已载入3D裁剪框：{path}")

    def view_config(self):
        try:
            content = self.config.read_text(encoding="utf-8")
        except OSError as error:
            self.message(QMessageBox.Warning, "无法读取相机参数", str(error))
            return
        dialog = QDialog(self)
        dialog.setWindowTitle("当前相机参数文件")
        layout = QVBoxLayout(dialog)
        path = QLabel(str(self.config))
        path.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(path)
        viewer = QPlainTextEdit(content)
        viewer.setReadOnly(True)
        layout.addWidget(viewer)
        buttons = QDialogButtonBox(QDialogButtonBox.Close)
        edit = buttons.addButton("用系统应用打开", QDialogButtonBox.ActionRole)
        edit.clicked.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)
        dialog.resize(780, 560)
        result = self.run_dialog(dialog)
        dialog.deleteLater()
        if result == QDialog.Accepted and not QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.config))):
            self.message(QMessageBox.Warning, "系统应用无法打开", str(self.config))

    def load_preset(self):
        path = self.choose_path("选择相机系3D裁剪框", self.data_root / "roi_presets", "ROI (*.yaml)")
        if path:
            self.restore_roi(Path(path))

    def export_current(self):
        if self.current_ply is None or not self.roi3d_enabled:
            self.status_label.setText("请先载入点云并开启3D裁剪。")
            return
        parent = self.current_ply.parent
        session = parent.parent if parent.name == "raw" else parent
        export = self.data_root / "roi_exports" / session.name / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.export_worker = ExportWorker(self.current_ply, export, self.roi3d_mm,
                                          self.camera_serial, self.profile)
        self.export_button.setEnabled(False)
        self.status_label.setText("正在按当前裁剪框导出完整分辨率点云…")
        self.export_worker.status.connect(self.status_label.setText)
        self.export_worker.status.connect(lambda message: print(f"[camera_workbench] {message}", flush=True))
        self.export_worker.finished.connect(self.update_roi_label)
        self.export_worker.start()

    def save_roi(self):
        if not self.image.roi:
            self.message(QMessageBox.Warning, "无ROI", "先在左侧2D图像上拖动框选。")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        path = self.data_root / "roi_presets" / f"roi_{stamp}.yaml"
        try:
            save_preview_roi(path, self.image.roi, self.camera_serial, self.profile)
            self.status_label.setText(f"已保存2D预览ROI：{path}；不能直接用于PLY裁剪。")
        except (OSError, ValueError) as error:
            self.message(QMessageBox.Critical, "保存失败", str(error))

    def closeEvent(self, event):
        if any(worker and worker.isRunning() for worker in (self.worker, self.export_worker)):
            event.ignore()
            self.message(QMessageBox.Warning, "正在保存", "请等待采集或导出完成后再关闭。")
            return
        if (self.parentWidget() is not None and not self.archive_review and self.roi3d_enabled
                and self.roi3d_mm != self.committed_bounds):
            box = QMessageBox(self)
            box.setWindowTitle("3D 裁剪框有未保存的修改")
            box.setText("是否将当前 3D 框用于工作台下一次拍照？")
            save = box.addButton("保存并返回", QMessageBox.AcceptRole)
            discard = box.addButton("放弃本次修改", QMessageBox.DestructiveRole)
            stay = box.addButton("继续调整", QMessageBox.RejectRole)
            box.setDefaultButton(stay)
            self.run_dialog(box)
            box.deleteLater()
            if box.clickedButton() != discard and not (box.clickedButton() == save and self.save_3d_roi()):
                event.ignore()
                return
        self.vtk_widget.Finalize()
        event.accept()
        self.returned.emit(self.saved_default)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", default="handeye", choices=("handeye", "welding_scan", "debug"))
    source_config = Path(sys.argv[0]).resolve().parents[1] / "config/mecheye_profiles.yaml"
    installed_config = Path(get_package_share_directory("autoweld_camera")) / "config/mecheye_profiles.yaml"
    parser.add_argument("--config", type=Path,
                        default=source_config if source_config.is_file() else installed_config)
    parser.add_argument("--offline", type=Path,
                        help="load an existing AutoWeld capture directory without ROS or camera")
    args = parser.parse_args()
    try:
        config = args.config.expanduser().resolve()
        profile = load_profile(config, args.profile)
        if args.offline is None:
            validate_capture_profile(profile)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print("[camera_workbench] 正在创建Qt/VTK窗口…", flush=True)
    app = QApplication(sys.argv[:1])
    window = Workbench(config, args.profile,
                       args.offline.expanduser().resolve() if args.offline else None)
    window.resize(1360, 720)
    window.showFullScreen()
    print("[camera_workbench] 窗口已显示；按按钮才会SDK拍照，不使用ROS点云话题。" if not args.offline
          else "[camera_workbench] 窗口已显示；正在读取离线文件…", flush=True)
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
