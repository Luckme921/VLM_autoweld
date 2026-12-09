"""Activate the existing local seam-review window for the workbench's ROS domain."""
import os
from pathlib import Path
import sys
import time


def is_review_process(pid, domain):
    if pid <= 0:
        return False
    proc = Path('/proc') / str(pid)
    try:
        if (proc / 'exe').readlink().name != 'rviz2':
            return False
        argv = (proc / 'cmdline').read_bytes().split(b'\0')
        sources = [value for key, value in zip(argv, argv[1:]) if key in (b'-d', b'--display-config')]
        if not any(Path(os.fsdecode(value)).name == 'seam_review.rviz' for value in sources):
            return False
        env = (proc / 'environ').read_bytes().split(b'\0')
        actual = next((entry.split(b'=', 1)[1] for entry in env if entry.startswith(b'ROS_DOMAIN_ID=')), b'0')
        return int(actual) == int(domain)
    except (OSError, ValueError):
        return False


def activate():
    # This helper is a separate process so GTK never shares the Qt event loop.
    os.environ['GDK_BACKEND'] = 'x11'
    import gi
    gi.require_version('Gdk', '3.0')
    gi.require_version('GdkX11', '3.0')
    gi.require_version('Wnck', '3.0')
    from gi.repository import Gdk, GdkX11, GLib, Wnck
    if not Gdk.init_check([])[0]:
        raise RuntimeError('当前桌面无法自动切换窗口，请用 Alt+Tab 选择 RViz。')
    screen = Wnck.Screen.get_default()
    if screen is None:
        raise RuntimeError('无法读取当前桌面的窗口列表，请用 Alt+Tab 选择 RViz。')
    screen.force_update()
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    windows = [w for w in screen.get_windows() if w.get_window_type() == Wnck.WindowType.NORMAL
               and is_review_process(w.get_pid(), domain)]
    if len(windows) != 1:
        raise RuntimeError('未找到唯一的本次 RViz 预览窗，请检查对应 launch，或用 Alt+Tab 选择 RViz。')
    window = windows[0]
    timestamp = GdkX11.x11_get_server_time(Gdk.get_default_root_window())
    if window.is_minimized():
        window.unminimize(timestamp)
    window.activate(timestamp)
    Gdk.Display.get_default().flush()
    deadline = time.monotonic() + 1.5
    context = GLib.MainContext.default()
    while time.monotonic() < deadline:
        while context.pending():
            context.iteration(False)
        screen.force_update()
        active = screen.get_active_window()
        if active and active.get_xid() == window.get_xid():
            return
        time.sleep(.04)
    raise RuntimeError('桌面未将 RViz 切到前台，请用 Alt+Tab 切换。')


if __name__ == '__main__':
    try:
        activate()
    except (RuntimeError, ImportError, ValueError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
