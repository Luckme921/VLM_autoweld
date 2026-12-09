"""Window controls shared by the operator and camera workbenches."""
from PyQt5.QtCore import QEvent, Qt
from PyQt5.QtWidgets import (QDialog, QFileDialog, QHBoxLayout, QMainWindow, QMessageBox,
                             QShortcut, QStyle, QToolButton, QWidget)
from PyQt5.QtGui import QKeySequence


class OperatorWindow(QMainWindow):
    def __init__(self, parent=None):
        super().__init__(parent, Qt.Window)
        self.menuBar().setNativeMenuBar(False)
        menu = self.menuBar().addMenu("窗口")
        fullscreen = menu.addAction("全屏 / 还原")
        fullscreen.setShortcut("F11")
        fullscreen.triggered.connect(self.toggle_fullscreen)
        menu.addAction("关闭窗口", self.close)
        escape = QShortcut(QKeySequence("Escape"), self)
        escape.activated.connect(self.leave_fullscreen)
        controls = QWidget()
        row = QHBoxLayout(controls)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(1)
        def button(label, icon, callback):
            item = QToolButton(controls)
            item.setIcon(self.style().standardIcon(icon))
            item.setToolTip(label)
            item.setAccessibleName(label)
            item.setFixedSize(38, 28)
            item.clicked.connect(callback)
            row.addWidget(item)
            return item
        button("最小化", QStyle.SP_TitleBarMinButton, self.showMinimized)
        self.zoom = button("最大化", QStyle.SP_TitleBarMaxButton, self.toggle_size)
        button("关闭窗口", QStyle.SP_TitleBarCloseButton, self.close)
        self.menuBar().setCornerWidget(controls, Qt.TopRightCorner)

    def run_dialog(self, dialog):
        """Keep the dialog transient for the workbench that received the click."""
        dialog.setWindowModality(Qt.WindowModal)
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()
        return dialog.exec_()

    def choose_path(self, title, start_dir, name_filter=None):
        picker = QFileDialog(self)
        picker.setOption(QFileDialog.DontUseNativeDialog, True)
        picker.setWindowTitle(title)
        picker.setDirectory(str(start_dir))
        if name_filter:
            picker.setFileMode(QFileDialog.ExistingFile)
            picker.setNameFilter(name_filter)
        else:
            picker.setFileMode(QFileDialog.Directory)
            picker.setOption(QFileDialog.ShowDirsOnly, True)
        try:
            if self.run_dialog(picker) == QDialog.Accepted:
                return picker.selectedFiles()[0]
            return None
        finally:
            picker.deleteLater()

    def message(self, icon, title, text, buttons=QMessageBox.Ok, default=QMessageBox.Ok):
        box = QMessageBox(icon, title, text, buttons, self)
        box.setDefaultButton(default)
        try:
            return self.run_dialog(box)
        finally:
            box.deleteLater()

    def toggle_size(self):
        if self.isFullScreen() or self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == QEvent.WindowStateChange and hasattr(self, "zoom"):
            large = self.isFullScreen() or self.isMaximized()
            label = "还原为小窗" if large else "最大化"
            icon = QStyle.SP_TitleBarNormalButton if large else QStyle.SP_TitleBarMaxButton
            self.zoom.setIcon(self.style().standardIcon(icon))
            self.zoom.setToolTip(label)
            self.zoom.setAccessibleName(label)

    def toggle_fullscreen(self):
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    def leave_fullscreen(self):
        if self.isFullScreen():
            self.showNormal()
