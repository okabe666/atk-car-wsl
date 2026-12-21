"""One-shot placement via X11. Moving the RAIL proxy alone leaves the canvas stale."""
import ctypes as ct
import re
import subprocess
import sys


def arrange():
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
    ids = []
    for name in ('Gazebo Sim', '仓库路径规划 · ATK'):
        found = re.findall(r'(0x[0-9a-f]+) "' + re.escape(name) + '"', tree)
        if len(found) != 1:
            return False
        ids.append(int(found[0], 16))
    x = ct.CDLL('libX11.so.6')
    x.XOpenDisplay.restype = ct.c_void_p
    display = ct.c_void_p(x.XOpenDisplay(None))
    if not display:
        return False
    try:
        screen = x.XDefaultScreen(display)
        width = x.XDisplayWidth(display, screen)
        height = x.XDisplayHeight(display, screen)
        if width < 1200 or height < 650:
            return False
        panel = min(width // 2, max(430, int(height * .54)))
        for wid, left, size in [(ids[0], 18, width-panel-74), (ids[1], width-panel-26, panel)]:
            x.XMoveResizeWindow(display, ct.c_ulong(wid), left, 38, size, height-126)
        x.XSync(display, False)
        return True
    finally:
        x.XCloseDisplay(display)


if __name__ == '__main__' and not arrange():
    sys.exit('Expected one ATK map and one Gazebo window on this desktop.')
