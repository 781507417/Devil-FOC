"""Pure value-only job identity and results, shared by GUI and CLI."""
import protocol as p

TERMINAL = frozenset((3, 4, 5))


class JobSession:
    """Value-only state used by both CLI and GUI, independent of Qt timers."""
    def __init__(self, boot, request_id, kind=1):
        self.boot, self.request_id, self.kind = boot, request_id, kind
        self.status = None
        self.pages = {}
        self.outcome = 'pending'
        self.message = '已发送，等待确认；动作不会自动重发'
        self.cancel_sent = False

    @property
    def active(self):
        return self.outcome in ('pending', 'running', 'unknown')

    def unknown(self, reason):
        self.outcome = 'unknown'
        self.message = '结果未知：' + reason

    def accept(self, status):
        if status['boot'] != self.boot or status['request_id'] != self.request_id:
            return False
        self.status = dict(status)
        self.kind = status['kind']
        state, flags = status['state'], status['result_flags']
        self.outcome = {3: 'succeeded', 4: 'failed', 5: 'cancelled'}.get(state, 'running')
        self.message = '%s · %s · %s' % (p.JOB_STATE_NAMES.get(state, '?'),
            p.JOB_STAGE_NAMES.get(status['stage'], '?'), p.JOB_REASON_NAMES.get(status['reason'], str(status['reason'])))
        if flags & 1:
            self.message += '；RAM 已应用'
        if flags & 2:
            self.message += '；Flash 已保存'
        elif state in TERMINAL and flags & 1:
            self.message += '；Flash 未保存' + ('（保存失败）' if status['reason'] == 17 else '')
        if flags & 4:
            self.message += '；原配置已恢复'
        return True

    def report(self):
        return dict(boot=self.boot, request_id=self.request_id, kind=self.kind,
                    outcome=self.outcome, message=self.message, status=self.status,
                    summary=self.pages.get(0), candidates=[self.pages[k] for k in sorted(self.pages) if k])
