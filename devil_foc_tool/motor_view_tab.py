"""Read-only QPainter motor view and local CSV playback.

The only outward signal requests telemetry configuration. No motor action,
transport, device discovery or network code is imported by this module.
"""
import csv
import math
from pathlib import Path
import threading
import time
from PyQt5.QtCore import Qt, QPointF, QRectF, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QWidget, QFrame, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox, QSlider, QFileDialog,
    QScrollArea, QSizePolicy)
from protocol_spec import MODE_NAMES, STATE_NAMES
from motor_view_model import MotorViewModel, VIEW_MASK, finite, shortest_angle
from motor_replay import load_replay, ReplayCancelled
import theme


def _text(value, unit='', precision=3):
    value = finite(value)
    if value is None:
        return '—'
    if abs(value) >= 1e6:
        return ('%.*g' % (max(3, precision), value)) + (' ' + unit if unit else '')
    return ('%.*f' % (precision, value)).rstrip('0').rstrip('.') + (' ' + unit if unit else '')


class RotorView(QWidget):
    """Geometry is a diagram, not a reconstruction of motor pole count."""
    def __init__(self, parent=None):
        super().__init__(parent)
        self.snapshot = {}
        self.setMinimumSize(300, 330)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.paint_count = 0

    def set_snapshot(self, value):
        self.snapshot = value
        self.update()

    @staticmethod
    def _point(center, radius, angle):
        return QPointF(center.x() + radius * math.cos(angle), center.y() - radius * math.sin(angle))

    def _arrow(self, painter, start, end, color, width=3):
        painter.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(start, end)
        angle = math.atan2(end.y()-start.y(), end.x()-start.x())
        points = [end, QPointF(end.x()-10*math.cos(angle-.5), end.y()-10*math.sin(angle-.5)),
                  QPointF(end.x()-10*math.cos(angle+.5), end.y()-10*math.sin(angle+.5))]
        painter.setPen(Qt.NoPen); painter.setBrush(QColor(color))
        painter.drawPolygon(QPolygonF(points))

    def paintEvent(self, event):
        self.paint_count += 1
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(theme.CARD))
        width, height = self.width(), self.height()
        center = QPointF(width*.5, height*.5-8)
        # Reserve space for the cardinal labels and direction caption so they
        # never overlap, including the compact scrollable layout.
        radius = max(45., min(width*.34, (height-210)*.5))
        angle = finite(self.snapshot.get('angle_mech'))
        target = finite(self.snapshot.get('target'))
        error = finite(self.snapshot.get('position_error'))
        # Keep Qt integer arc arguments bounded even if another caller supplies
        # a raw snapshot rather than the model's normalized shortest arc.
        error = shortest_angle(error) if error is not None else None
        p.setPen(QColor(theme.MUTED)); p.setFont(QFont('Microsoft YaHei UI', 9))
        p.drawText(QRectF(16, 12, width-32, 25), Qt.AlignLeft, '机械角与目标位置')
        faulted = self.snapshot.get('state') == 4 or bool(self.snapshot.get('faults'))
        p.setPen(QPen(QColor('#FECACA' if faulted else '#D7DFEB'), 14)); p.setBrush(QColor('#F8FAFC'))
        p.drawEllipse(center, radius, radius)
        for index in range(12):
            a = index * math.pi / 6
            p.setPen(QPen(QColor('#B8C4D6'), 2))
            p.drawLine(self._point(center, radius-10, a), self._point(center, radius+9, a))
            if index % 3 == 0:
                point = self._point(center, radius+29, a)
                p.setPen(QColor(theme.MUTED))
                p.drawText(QRectF(point.x()-22, point.y()-10, 44, 20), Qt.AlignCenter, '%d°' % (index*30))
        if target is not None:
            a = target % (2*math.pi)
            tip = self._point(center, radius+8, a)
            side1 = self._point(center, radius+22, a-.055)
            side2 = self._point(center, radius+22, a+.055)
            p.setPen(Qt.NoPen); p.setBrush(QColor('#D97706'))
            p.drawPolygon(QPolygonF([tip, side1, side2]))
            p.setPen(QPen(QColor('#D97706'), 1.5, Qt.DashLine))
            p.drawLine(center, self._point(center, radius-3, a))
        if angle is not None:
            a = angle % (2*math.pi)
            p.save(); p.translate(center); p.rotate(-math.degrees(a))
            p.setPen(Qt.NoPen); p.setBrush(QColor('#DBEAFE'))
            p.drawRoundedRect(QRectF(-radius*.68, -radius*.27, radius*1.36, radius*.54), 15, 15)
            p.setBrush(QColor(theme.ACCENT))
            p.drawRoundedRect(QRectF(0, -radius*.27, radius*.68, radius*.54), 12, 12)
            p.restore()
            self._arrow(p, center, self._point(center, radius*.83, a), theme.ACCENT, 3)
            p.setFont(QFont('Microsoft YaHei UI',11,QFont.Bold))
            for pole, offset, color in (('N',0,'#FFFFFF'),('S',math.pi,theme.ACCENT_DARK)):
                point=self._point(center,radius*.4,a+offset)
                p.setPen(QColor(color)); p.drawText(QRectF(point.x()-12,point.y()-12,24,24),Qt.AlignCenter,pole)
            if error is not None:
                p.setPen(QPen(QColor('#D97706'), 4, Qt.SolidLine, Qt.RoundCap)); p.setBrush(Qt.NoBrush)
                arc = radius*.8
                p.drawArc(QRectF(center.x()-arc,center.y()-arc,arc*2,arc*2),
                          int(math.degrees(a)*16), int(math.degrees(error)*16))
        else:
            p.setPen(QColor('#94A3B8')); p.setFont(QFont('Microsoft YaHei UI', 11))
            p.drawText(QRectF(center.x()-radius,center.y()-20,radius*2,40), Qt.AlignCenter, '角度不可用')
        if angle is not None:
            p.setBrush(QColor('#FFFFFF')); p.setPen(QPen(QColor('#64748B'),2)); p.drawEllipse(center,7,7)
        direction = self.snapshot.get('direction')
        label = {1:'正转  ↺', -1:'反转  ↻', 0:'静止'}.get(direction,'方向未知')
        p.setFont(QFont('Microsoft YaHei UI', 11, QFont.Bold)); p.setPen(QColor(theme.TEXT))
        p.drawText(QRectF(16,height-63,width-32,25),Qt.AlignCenter,label)
        p.setFont(QFont('Microsoft YaHei UI', 8)); p.setPen(QColor(theme.MUTED))
        p.drawText(QRectF(10,height-33,width-20,22),Qt.AlignCenter,'蓝色：反馈角   橙色：目标 / 最短误差弧')
        # Force arrows illustrate sign and relative magnitude only, not a load
        # sensor or a physical torque scale. Numeric estimates remain explicit.
        torque = finite(self.snapshot.get('estimate_torque'))
        if torque is not None and abs(torque)>1e-8:
            length = 14 + 32*(2/math.pi)*math.atan(abs(torque)/.1)
            y = 48
            self._arrow(p,QPointF(center.x(),y),QPointF(center.x()+math.copysign(length,torque),y),theme.SUCCESS,3)
            p.setFont(QFont('Microsoft YaHei UI',7)); p.setPen(QColor(theme.SUCCESS))
            p.drawText(QRectF(8,y-12,center.x()-16,25),Qt.AlignRight|Qt.AlignVCenter,'估算力矩方向')
        p.end()


class ReplayLoader(QThread):
    loaded = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, path, parent=None):
        super().__init__(parent)
        self.path = path
        self.cancel = threading.Event()

    def run(self):
        try:
            # Imports are for local captures; UNC paths can block indefinitely
            # in the OS before a cancellation check can run.
            if str(self.path).startswith(('\\\\', '//')):
                raise ValueError('请先把网络路径中的采集文件复制到本地')
            self.loaded.emit(load_replay(self.path, cancel=self.cancel))
        except ReplayCancelled:
            self.failed.emit('回放导入已取消')
        except (OSError, ValueError, MemoryError, UnicodeError, csv.Error) as exc:
            self.failed.emit(str(exc))


class MotorViewTab(QWidget):
    telem_config_requested = pyqtSignal(int, int, int)

    def __init__(self, motor_count=2, parent=None):
        super().__init__(parent)
        self.live_model = MotorViewModel(motor_count)
        self.replay_model = MotorViewModel(2)
        self.replay_model.set_connected(True)
        self.motor_count = max(1,min(2,int(motor_count)))
        self._connected = False
        self._subscribed_motor = None
        self._render_active = True
        self._replay = None
        self._replay_when = 0.
        self._playing = False
        self._play_anchor = 0.
        self._time_anchor = 0.
        self._rate = 1.
        self._loader = None
        self._closed = False
        self._building = True
        root = QVBoxLayout(self); root.setContentsMargins(0,0,0,0)
        scroll = QScrollArea(); scroll.setWidgetResizable(True); scroll.setFrameShape(QFrame.NoFrame)
        content=QWidget(); self.content=content
        layout=QVBoxLayout(content); layout.setContentsMargins(18,16,18,16); layout.setSpacing(12)
        heading=QHBoxLayout()
        title=QLabel('电机视图'); title.setObjectName('ScopeTitle'); heading.addWidget(title)
        heading.addStretch(); self.source_badge=QLabel('实时 · 未连接'); self.source_badge.setObjectName('Badge')
        heading.addWidget(self.source_badge); layout.addLayout(heading)
        subtitle=QLabel('用反馈角度观察转子，用目标与误差理解控制；示意图不代表电机实际磁极数量。')
        subtitle.setObjectName('Caption'); subtitle.setWordWrap(True); layout.addWidget(subtitle)
        controls=QHBoxLayout()
        self.motor_combo=QComboBox(); self.motor_combo.setMinimumWidth(75)
        self.motor_combo.currentIndexChanged.connect(self._axis_changed)
        self.source_combo=QComboBox(); self.source_combo.addItem('实时反馈','live'); self.source_combo.addItem('CSV 回放','replay')
        self.source_combo.currentIndexChanged.connect(self._source_changed)
        self.live_button=QPushButton('开始显示'); self.live_button.setObjectName('Primary'); self.live_button.clicked.connect(self._toggle_live)
        self.load_button=QPushButton('载入 CSV'); self.load_button.clicked.connect(self._choose_file)
        controls.addWidget(QLabel('电机')); controls.addWidget(self.motor_combo)
        controls.addWidget(self.source_combo); controls.addWidget(self.live_button); controls.addWidget(self.load_button); controls.addStretch()
        layout.addLayout(controls)
        self.notice=QLabel('只订阅反馈，不启动或停止电机。'); self.notice.setWordWrap(True); self.notice.setObjectName('Caption'); layout.addWidget(self.notice)
        self.timeline=QFrame(); self.timeline.setObjectName('Card'); timeline=QVBoxLayout(self.timeline)
        playback=QHBoxLayout(); self.play_button=QPushButton('播放'); self.play_button.clicked.connect(self._toggle_play)
        self.rate_combo=QComboBox()
        for value in (.25,.5,1.,2.,4.): self.rate_combo.addItem('%g×'%value,value)
        self.rate_combo.setCurrentIndex(2); self.rate_combo.currentIndexChanged.connect(self._rate_changed)
        self.replay_label=QLabel('尚未载入文件'); self.replay_label.setWordWrap(True)
        playback.addWidget(self.play_button); playback.addWidget(self.rate_combo); playback.addWidget(self.replay_label,1)
        timeline.addLayout(playback)
        self.seek_slider=QSlider(Qt.Horizontal); self.seek_slider.setRange(0,1000); self.seek_slider.valueChanged.connect(self._seek)
        timeline.addWidget(self.seek_slider); layout.addWidget(self.timeline)
        body=QHBoxLayout(); body.setSpacing(12)
        diagram=QFrame(); diagram.setObjectName('Card'); diagram_layout=QVBoxLayout(diagram); diagram_layout.setContentsMargins(0,0,0,0)
        self.rotor=RotorView(); diagram_layout.addWidget(self.rotor); body.addWidget(diagram,3)
        right=QFrame(); right.setObjectName('Card'); right.setMinimumWidth(270)
        grid=QGridLayout(right); grid.setContentsMargins(16,16,16,16); grid.setSpacing(12)
        self.values={}
        for index,(key,label) in enumerate((('angle','机械角'),('speed','速度'),('iq','Iq 电流'),
            ('bus','母线'),('estimate','估算力矩 · Kt × Iq'),('command','阻抗指令力矩'))):
            tile=QFrame(); tile.setObjectName('Tile'); tile_layout=QVBoxLayout(tile)
            caption=QLabel(label); caption.setObjectName('Caption'); tile_layout.addWidget(caption)
            value=QLabel('—'); value.setObjectName('Value'); value.setWordWrap(True); tile_layout.addWidget(value)
            self.values[key]=value; grid.addWidget(tile,index//2,index%2)
        self.details=QLabel(); self.details.setWordWrap(True); grid.addWidget(self.details,3,0,1,2)
        body.addWidget(right,2); layout.addLayout(body,1)
        self.footnote=QLabel('角度按反馈更新，转向依据速度符号。高速时画面可能跳角；这里不推算未采集的转动轨迹。\n'
                            '力矩为电流与 Kt 推算值；Kt 未读取时显示不可用。数据超过 1.5 s 未更新时灰显。')
        self.footnote.setObjectName('Caption'); self.footnote.setWordWrap(True); layout.addWidget(self.footnote)
        scroll.setWidget(content); root.addWidget(scroll)
        self.render_timer=QTimer(self); self.render_timer.setInterval(34); self.render_timer.timeout.connect(self._tick)
        self.render_timer.start()
        self._building=False
        self._populate_axes(); self._source_changed(); self._refresh()

    def current_motor(self):
        value=self.motor_combo.currentData()
        return 0 if value is None else value

    def _populate_axes(self):
        previous=self.current_motor()
        axes=sorted(self._replay.axes) if self.source_combo.currentData()=='replay' and self._replay else list(range(self.motor_count))
        self.motor_combo.blockSignals(True); self.motor_combo.clear()
        for motor in axes: self.motor_combo.addItem('M%d'%motor,motor)
        index=self.motor_combo.findData(previous); self.motor_combo.setCurrentIndex(max(0,index))
        self.motor_combo.blockSignals(False)

    def apply_motor_count(self, count):
        self.motor_count=max(1,min(2,int(count))); self.live_model.set_motor_count(self.motor_count)
        if self._subscribed_motor is not None and self._subscribed_motor>=self.motor_count:
            self._subscribed_motor=None
        self._populate_axes(); self._refresh()

    def set_connected(self, connected):
        self._connected=bool(connected); self.live_model.set_connected(connected)
        if not connected:
            self._subscribed_motor=None
            self.notice.setText('连接断开；实时数据已失效，回放不受影响。')
        self._refresh()

    def set_render_active(self, active):
        self._render_active=bool(active)
        if active and not self._closed:
            self.render_timer.start(); self._tick()
        else:
            self.render_timer.stop()

    def on_telemetry_batch(self, samples):
        for sample in samples: self.live_model.ingest_telemetry(sample)

    def on_status(self, data): self.live_model.ingest_status(data)
    def on_feedback(self, data): self.live_model.ingest_feedback(data)
    def on_impedance(self, data): self.live_model.ingest_impedance(data)
    def on_current_impedance(self, data): self.live_model.ingest_current_impedance(data)
    def on_parameter(self, motor, pid, value): self.live_model.set_parameter(motor,pid,value)

    def telem_config_result(self, motor, mask, divider, ok, reason=''):
        if motor==self._subscribed_motor and mask==VIEW_MASK and divider==20:
            self.notice.setText('M%d 遥测已确认 · 约 %g Hz 请求 · 不改变电机启停'%(motor,1000/max(1,divider)) if ok
                                else 'M%d 遥测未确认：'%motor+str(reason))
        elif mask==0 and self._subscribed_motor is None:
            self.notice.setText('已取消本视图订阅；其他页面采集保持独立。' if ok else '取消订阅未确认：'+str(reason))

    def _toggle_live(self):
        if not self._connected or self.source_combo.currentData()!='live': return
        if self._subscribed_motor is None:
            self._subscribed_motor=self.current_motor()
            self.notice.setText('正在请求遥测；等待确认。')
            self.telem_config_requested.emit(self._subscribed_motor,VIEW_MASK,20)
        else:
            old=self._subscribed_motor; self._subscribed_motor=None
            self.notice.setText('正在取消本视图订阅；等待确认。')
            self.telem_config_requested.emit(old,0,20)
        self._refresh()

    def _axis_changed(self, *_args):
        if self._building: return
        if self.source_combo.currentData()=='live' and self._subscribed_motor is not None:
            old=self._subscribed_motor; new=self.current_motor()
            if new!=old:
                self._subscribed_motor=new
                self.notice.setText('M%d 正在请求遥测；等待确认。'%new)
                self.telem_config_requested.emit(old,0,20)
                self.telem_config_requested.emit(new,VIEW_MASK,20)
        self._refresh()

    def _source_changed(self, *_args):
        if self._building: return
        self._playing=False; self.play_button.setText('播放')
        self._populate_axes()
        if self.source_combo.currentData()=='live' and self._subscribed_motor is not None:
            self.motor_combo.blockSignals(True)
            self.motor_combo.setCurrentIndex(self.motor_combo.findData(self._subscribed_motor))
            self.motor_combo.blockSignals(False)
        self._refresh()

    def _choose_file(self):
        if self._loader is not None:
            self._loader.cancel.set(); self.notice.setText('正在取消导入…'); return
        path,_=QFileDialog.getOpenFileName(self,'选择本地采集 CSV','','CSV (*.csv)')
        if path: self.load_csv(path)

    def load_csv(self, path):
        if self._closed or self._loader is not None: return False
        worker=ReplayLoader(path,self); self._loader=worker
        self.load_button.setText('取消导入'); self.notice.setText('后台读取 CSV；上限 100 万行 / 128 MiB。')
        worker.loaded.connect(lambda data: self._loaded(worker,data))
        worker.failed.connect(lambda message: self.notice.setText(message) if not self._closed else None)
        worker.finished.connect(lambda: self._loader_finished(worker))
        worker.start(); return True

    def _loaded(self, worker, data):
        if not self._closed and self._loader is worker and not worker.cancel.is_set():
            self.set_replay_data(data,Path(worker.path).name)

    def _loader_finished(self, worker):
        if self._loader is worker: self._loader=None
        if not self._closed: self.load_button.setText('载入 CSV')
        worker.deleteLater()

    def set_replay_data(self, data, label='CSV'):
        self._replay=data; self._replay_when=0.; self._playing=False
        self._replay_label=label
        self.source_combo.setCurrentIndex(self.source_combo.findData('replay'))
        self._populate_axes(); self.play_button.setText('播放')
        self.seek_slider.blockSignals(True); self.seek_slider.setValue(0); self.seek_slider.blockSignals(False)
        self.notice.setText('回放仅更新画面；时间重置/会话切换已分段，缺失字段显示未知。')
        self._refresh()

    def _advance(self):
        if self._playing and self._replay:
            self._replay_when=min(self._replay.duration,self._time_anchor+(time.perf_counter()-self._play_anchor)*self._rate)
            if self._replay_when>=self._replay.duration:
                self._playing=False; self.play_button.setText('播放')

    def _toggle_play(self):
        if not self._replay: return
        self._advance()
        self._playing=not self._playing
        if self._playing:
            if self._replay_when>=self._replay.duration: self._replay_when=0.
            self._play_anchor=time.perf_counter(); self._time_anchor=self._replay_when
        self.play_button.setText('暂停' if self._playing else '播放'); self._refresh()

    def _seek(self, value):
        if self._replay:
            self._replay_when=self._replay.duration*value/1000.
            self._time_anchor=self._replay_when; self._play_anchor=time.perf_counter()
            self._refresh()

    def _rate_changed(self, *_args):
        self._advance(); self._rate=float(self.rate_combo.currentData() or 1.)
        self._time_anchor=self._replay_when; self._play_anchor=time.perf_counter()

    def current_snapshot(self):
        motor=self.current_motor()
        if self.source_combo.currentData()!='replay': return self.live_model.snapshot(motor)
        self.replay_model.reset()
        row=self._replay.sample_at(self._replay_when,motor) if self._replay else None
        if row: self.replay_model.ingest_telemetry(row)
        value=self.replay_model.snapshot(motor,now=self._replay_when)
        value['segment']=row['segment']+1 if row else None
        return value

    def _tick(self):
        if not self._render_active or self._closed: return
        self._advance(); self._refresh()

    def _refresh(self):
        if self._building or self._closed: return
        replay=self.source_combo.currentData()=='replay'
        self.timeline.setVisible(replay)
        self.live_button.setEnabled(self._connected and not replay)
        self.live_button.setText('停止显示' if self._subscribed_motor is not None else '开始显示')
        self.play_button.setEnabled(replay and self._replay is not None)
        self.seek_slider.setEnabled(replay and self._replay is not None)
        self.rate_combo.setEnabled(replay and self._replay is not None)
        if not self._render_active: return
        value=self.current_snapshot(); self.rotor.set_snapshot(value)
        self.values['angle'].setText(_text(value['angle_mech'],'rad')+'\n'+_text(value['angle_degrees'],'°',1))
        self.values['speed'].setText(_text(value['speed'],'rad/s')+'\n'+_text(value['rpm'],'RPM',1))
        self.values['iq'].setText(_text(value['iq_a'],'A'))
        self.values['bus'].setText(_text(value['vbus'],'V',2))
        self.values['estimate'].setText(_text(value['estimate_torque'],'Nm',4))
        self.values['command'].setText(_text(value['command_torque'],'Nm',4))
        source={0:'编码器角度',1:'编码器角度 / 观测对比',2:'无感相对角度'}.get(value['source'],'反馈来源未知')
        mode=MODE_NAMES.get(value['mode'],'未知'); state=STATE_NAMES.get(value['state'],'未知')
        fault='未知' if value['faults'] is None else '无' if value['faults']==0 else '0x%X'%value['faults']
        target=_text(value['target'],'rad') if value['target_valid'] else '无有效目标'
        age='未知' if value['age'] is None else '%.2f s'%value['age']
        self.details.setText('模式：%s    状态：%s\n故障：%s\n%s\n目标：%s\n最短角误差：%s\n数据年龄：%s'%(mode,state,fault,source,target,_text(value['position_error'],'rad'),age))
        if replay:
            badge='CSV 回放 · 段 %s'%(value.get('segment') or '—')
            self.source_badge.setStyleSheet(theme.badge_qss('idle'))
            if self._replay:
                self.replay_label.setText('%s · %.3f / %.3f s · %d 行 / %d 段'%(self._replay_label,self._replay_when,self._replay.duration,self._replay.rows,self._replay.segments))
                self.seek_slider.blockSignals(True)
                self.seek_slider.setValue(int(1000*self._replay_when/self._replay.duration) if self._replay.duration else 0)
                self.seek_slider.blockSignals(False)
        else:
            faulted=value['state']==4 or bool(value['faults'])
            badge=('实时 · 未连接' if not self._connected else '实时 · 数据过期 / 未收到' if value['stale']
                   else '实时 · 故障' if faulted else '实时 · 反馈更新')
            self.source_badge.setStyleSheet(theme.badge_qss('stop' if value['stale'] else 'fault' if faulted else 'run'))
        self.source_badge.setText(badge)
        muted=value['stale']
        for label in self.values.values(): label.setStyleSheet('color: %s;'% (theme.MUTED if muted else theme.TEXT))

    def shutdown(self):
        """Return False if a cancelled local-file worker has not exited yet."""
        self._closed=True; self._playing=False; self.render_timer.stop()
        worker=self._loader
        if worker is not None:
            worker.cancel.set()
            return worker.wait(1500)
        return True

    def closeEvent(self, event):
        if self.shutdown(): event.accept()
        else: event.ignore()
