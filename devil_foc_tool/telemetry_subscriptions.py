"""GUI-thread telemetry demand arbitration, independent of motor actions.

Only a matching wire ACK confirms the effective mask/rate. An uncertain
configuration stops automatic dispatch until an explicit consumer request.
Local command-window pressure may defer an unsent request for a bounded time.
"""
import time
from PyQt5.QtCore import QObject,QTimer,pyqtSignal
import protocol


class TelemetrySubscriptions(QObject):
    result=pyqtSignal(str,int,int,int,bool,str)
    DEFERRED=object()  # send callback guarantees no command was submitted
    DEFER_TIMEOUT_S=3.0
    def __init__(self,send,parent=None):
        super().__init__(parent)
        self.send=send; self._requests={}; self._pending={}; self._applied={}
        self._blocked=set(); self._dispatching=set()
        self._deferred={}; self._invalidated_pending=set()
        self._retry_timer=QTimer(self)
        self._retry_timer.setInterval(50)
        self._retry_timer.timeout.connect(self._retry_deferred)

    def reset(self):
        self._retry_timer.stop()
        self._requests.clear(); self._pending.clear(); self._applied.clear()
        self._blocked.clear(); self._dispatching.clear()
        self._deferred.clear(); self._invalidated_pending.clear()

    def invalidate_applied(self):
        """A verified USB reset discarded firmware streams in this session.

        Keep live owner demands, but do not trust an earlier pending ACK to
        confirm the post-reset configuration. Wait for that command to finish
        before dispatching the current demand; a later cancellation still wins.
        """
        axes={axis for _owner,axis in self._requests} | set(self._applied)
        self._applied.clear()
        self._invalidated_pending.update(self._pending)
        for motor in sorted(axes):
            if self.desired(motor)[0] or motor in self._pending:
                self._pump(motor)

    def _retry_deferred(self):
        now=time.monotonic()
        for motor,deadline in list(self._deferred.items()):
            if now>=deadline:
                self._deferred.pop(motor,None); self._blocked.add(motor)
                self._notify(motor,False,'本机命令窗口持续繁忙；遥测请求未发送')
            else:
                self._pump(motor)
        if not self._deferred: self._retry_timer.stop()

    def desired(self,motor):
        items=[(mask,divider) for (owner,axis),(mask,divider) in self._requests.items() if axis==motor and mask]
        mask=0
        for value,_ in items: mask|=value
        return mask,min((rate for _,rate in items),default=1)

    def request(self,owner,motor,mask,divider):
        if (not isinstance(owner,str) or not owner or motor not in (0,1)
            or not isinstance(mask,int) or mask<0 or mask&~protocol.TELEM_MASK_ALL
            or not isinstance(divider,int) or not 1<=divider<=255):
            raise ValueError('非法遥测订阅')
        self._requests[(owner,motor)]=(mask,divider)
        self._blocked.discard(motor)
        self._pump(motor)

    def _notify(self,motor,ok,reason):
        applied=self._applied.get(motor)
        for (owner,axis),(mask,divider) in list(self._requests.items()):
            if axis!=motor: continue
            # Removal is confirmed only once the current shared demand is
            # applied; an older start ACK cannot confirm a pending stop.
            if not ok or (applied is not None and
                (applied==self.desired(motor) if not mask else
                 (mask&applied[0]==mask and applied[1]<=divider))):
                self.result.emit(owner,motor,mask,divider,ok,reason)

    def _pump(self,motor):
        if motor in self._dispatching or motor in self._pending or motor in self._blocked: return
        self._dispatching.add(motor)
        try:
            desired=self.desired(motor)
            if self._applied.get(motor)==desired:
                self._deferred.pop(motor,None)
                self._notify(motor,True,'已确认的共享遥测配置')
                return
            self._pending[motor]=desired
            outcome=self.send(motor,*desired)
            if self._pending.get(motor)==desired:
                if outcome is self.DEFERRED:
                    self._pending.pop(motor,None)
                    self._deferred.setdefault(motor,time.monotonic()+self.DEFER_TIMEOUT_S)
                    self._retry_timer.start()
                else:
                    self._deferred.pop(motor,None)
                    if outcome is None:
                        self._pending.pop(motor,None); self._blocked.add(motor)
                        self._notify(motor,False,'遥测请求未发送；设备状态未确认')
        finally: self._dispatching.discard(motor)
        # A consumer may explicitly withdraw its demand from a synchronous
        # failure callback. Service that changed demand after leaving the
        # reentrancy guard; unchanged failed requests remain blocked.
        if desired!=self.desired(motor):
            self._pump(motor)

    def on_result(self,motor,mask,divider,ok,reason=''):
        if self._pending.get(motor)!=(mask,divider): return
        self._pending.pop(motor)
        if motor in self._invalidated_pending:
            self._invalidated_pending.discard(motor)
            self._applied.pop(motor,None)
            self._pump(motor)
            return
        self._dispatching.add(motor)
        try:
            if ok: self._applied[motor]=(mask,divider)
            else:
                self._applied.pop(motor,None); self._blocked.add(motor)
            self._notify(motor,ok,reason)
        finally: self._dispatching.discard(motor)
        # A failure still blocks automatic retries. An explicit request made
        # in _notify (e.g. recording cleanup) clears the block and must run.
        self._pump(motor)
