"""Scope gestures: freeze before navigation, rectangle zoom and explicit restore."""
import pyqtgraph as pg
from PyQt5.QtCore import Qt, pyqtSignal


class ScopeViewBox(pg.ViewBox):
    navigation_started = pyqtSignal(object)
    restore_requested = pyqtSignal()

    def __init__(self):
        super().__init__(enableMenu=False)
        self.setMouseMode(self.RectMode)

    def _begin_navigation(self, axis):
        enabled = self.state['mouseEnabled']
        self.navigation_started.emit([enabled[i] and axis in (None, i) for i in (0, 1)])

    def mouseDragEvent(self, ev, axis=None):
        if ev.button() == Qt.RightButton:
            ev.accept()
            if ev.isFinish():
                self.restore_requested.emit()
            return
        if ev.button() in (Qt.LeftButton, Qt.MiddleButton):
            if ev.isStart():
                self._begin_navigation(axis)
            # RectMode also maps middle drag to rectangles by default; use pan.
            mode = self.state['mouseMode']
            if ev.button() == Qt.MiddleButton:
                self.setMouseMode(self.PanMode)
            try:
                super().mouseDragEvent(ev, axis)
            finally:
                self.setMouseMode(mode)
            return
        super().mouseDragEvent(ev, axis)

    def wheelEvent(self, ev, axis=None):
        self._begin_navigation(axis)
        super().wheelEvent(ev, axis)

    def mouseClickEvent(self, ev):
        if ev.button() == Qt.RightButton:
            ev.accept()
            self.restore_requested.emit()
        else:
            super().mouseClickEvent(ev)
