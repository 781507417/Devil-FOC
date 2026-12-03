"""Latest-value motor visualization model. No device commands or physical prediction.

Each field keeps its own receive timestamp: a sparse frame cannot freshen an
older angle. The model treats torque from Kt/Iq as an estimate, never a sensor.
"""
import math
import time
from protocol_spec import CHANNELS

VIEW_KEYS = ('angle_mech', 'speed', 'iq_a', 'vbus', 'torque', 'iq_target',
             'pos_target', 'pos_error')
VIEW_BITS = {c.key: c.bit for c in CHANNELS if c.key in VIEW_KEYS}
VIEW_MASK = sum(1 << bit for bit in VIEW_BITS.values())
FRESHNESS_S = 1.5


def finite(value):
    try:
        value = float(value)
        return value if math.isfinite(value) else None
    except (ValueError, TypeError, OverflowError):
        return None


def shortest_angle(value):
    return (value + math.pi) % (2 * math.pi) - math.pi


class MotorViewModel:
    def __init__(self, motor_count=2, clock=time.perf_counter):
        self.clock = clock
        self.connected = False
        self.generation = None
        self.boot = None
        self.axes = {}
        self.set_motor_count(motor_count)

    @staticmethod
    def _axis():
        return dict(values={}, kt=None, last_time=None, barrier=-math.inf)

    def set_motor_count(self, count):
        count = max(1, min(2, int(count)))
        self.axes = {i: self.axes.get(i, self._axis()) for i in range(count)}

    def reset(self):
        self.axes = {i: self._axis() for i in self.axes}
        self.generation = self.boot = None

    def set_connected(self, connected):
        connected = bool(connected)
        if not connected or connected != self.connected:
            self.reset()
        self.connected = connected

    def _accept(self, data):
        motor = data.get('motor')
        if motor not in self.axes or not self.connected:
            return None
        generation = data.get('generation')
        if isinstance(generation, int):
            if self.generation is not None and generation < self.generation:
                return None
            if self.generation is not None and generation != self.generation:
                self.reset()
            self.generation = generation
        boot = data.get('boot')
        if isinstance(boot, int):
            if self.boot is not None and boot != self.boot:
                retained_generation = self.generation
                self.reset()
                self.generation = retained_generation
            self.boot = boot
        axis = self.axes[motor]
        return axis if self._stamp(data) >= axis['barrier'] else None

    def _stamp(self, data):
        stamp = finite(data.get('rx_monotonic', data.get('_received_at')))
        return self.clock() if stamp is None else stamp

    @staticmethod
    def _put(axis, key, value, stamp):
        previous = axis['values'].get(key)
        if previous is None or stamp >= previous[1]:
            axis['values'][key] = (value, stamp)

    def _context(self, axis, data, stamp):
        previous_mode = axis['values'].get('mode')
        previous_state = axis['values'].get('state')
        mode_changed = (previous_mode is not None and stamp >= previous_mode[1]
                        and 'mode' in data and data['mode'] != previous_mode[0])
        stopped = (previous_state is not None and stamp >= previous_state[1]
                   and data.get('state') == 0 and previous_state[0] != 0)
        invalid = data.get('state') in (1, 2, 4) or bool(data.get('faults', 0))
        if mode_changed or stopped or invalid:
            for key in ('pos_target', 'pos_error', 'impedance_position', 'command_torque'):
                self._put(axis, key, None, stamp)
            self._put(axis, 'impedance_valid', False, stamp)
        for key, maximum in (('mode', 5), ('state', 4), ('faults', 0xffffffff)):
            if key not in data:
                continue
            value = finite(data[key])
            value = int(value) if value is not None and value.is_integer() and 0 <= value <= maximum else None
            self._put(axis, key, value, stamp)
        axis['last_time'] = max(stamp, axis['last_time'] or stamp)

    def ingest_telemetry(self, data):
        axis = self._accept(data)
        if axis is None:
            return
        stamp = self._stamp(data)
        self._context(axis, data, stamp)
        mask = data.get('mask')
        for key, bit in VIEW_BITS.items():
            if key in data and (mask is None or isinstance(mask, int) and mask & (1 << bit)):
                self._put(axis, key, finite(data[key]), stamp)

    def ingest_status(self, data):
        axis = self._accept(data)
        if axis is None:
            return
        if data.get('_valid') is False:
            stamp = self._stamp(data)
            if axis['last_time'] is None or stamp >= axis['last_time']:
                self.axes[data['motor']] = self._axis()
                self.axes[data['motor']]['barrier'] = stamp
            return
        self.ingest_telemetry({key: value for key, value in data.items() if key != 'mask'})

    def ingest_feedback(self, data):
        axis = self._accept(data)
        if axis is None:
            return
        stamp = self._stamp(data)
        source = data.get('source')
        previous = axis['values'].get('source')
        if previous is not None and stamp < previous[1]:
            return
        if previous is not None and source != previous[0]:
            # An encoder reference and a sensorless integrated angle are not
            # points on one continuous trajectory. Wait for the next sample.
            axis['values'].clear()
            axis['last_time'] = None
            axis['barrier'] = stamp
        self._put(axis, 'source', source if source in (0, 1, 2) else None, stamp)

    def ingest_impedance(self, data):
        axis = self._accept(data)
        if axis is None:
            return
        stamp = self._stamp(data)
        self._context(axis, data, stamp)
        flags = data.get('flags', 0)
        flags = flags if isinstance(flags, int) else 0
        valid = bool(flags & 1)
        self._put(axis, 'impedance_valid', valid, stamp)
        self._put(axis, 'impedance_position', finite(data.get('position_rad')) if valid else None, stamp)
        self._put(axis, 'command_torque', finite(data.get('torque_command_nm')) if flags & 2 else None, stamp)

    def set_parameter(self, motor, pid, value):
        if motor in self.axes and pid == 0x0108:
            value = finite(value)
            self.axes[motor]['kt'] = value if value is not None and value > 0 else None

    def ingest_current_impedance(self, data):
        # Position metadata is shared; a current command is never torque in Nm.
        self.ingest_impedance(dict(data, torque_command_nm=None))

    def snapshot(self, motor, now=None):
        now = self.clock() if now is None else now
        axis = self.axes.get(motor, self._axis())
        def get(key):
            value = axis['values'].get(key)
            return value[0] if self.connected and value and 0 <= now - value[1] <= FRESHNESS_S else None
        result = {key: get(key) for key in VIEW_KEYS}
        mode, state, faults, source = (get(key) for key in ('mode', 'state', 'faults', 'source'))
        target = None
        if source != 2 and faults in (None, 0):
            if mode == 3 and state == 3:
                target = result['pos_target']
            elif mode in (4, 5) and state in (0, 3):
                valid = get('impedance_valid')
                receipt = axis['values'].get('impedance_valid')
                context = axis['values'].get('state')
                # Running telemetry can prove a newly active target after a
                # cleared older receipt; stopped mode needs an explicit receipt.
                newer_running = state == 3 and context and (not receipt or context[1] >= receipt[1])
                if newer_running:
                    telemetry_target = axis['values'].get('pos_target')
                    receipt_target = axis['values'].get('impedance_position')
                    # Both paths carry targets; select the latest receipt of a
                    # value rather than pinning the view to an old command ACK.
                    use_receipt = valid and receipt_target and (not telemetry_target
                        or receipt_target[1] >= telemetry_target[1])
                    target = get('impedance_position') if use_receipt else result['pos_target']
                elif valid:
                    target = get('impedance_position')
        angle, speed, iq = (result[k] for k in ('angle_mech', 'speed', 'iq_a'))
        kt = axis['kt']
        estimate = iq * kt if iq is not None and kt is not None and mode != 5 else None
        if estimate is not None and not math.isfinite(estimate):
            estimate = None
        age = None if axis['last_time'] is None else max(0., now - axis['last_time'])
        result.update(motor=motor, mode=mode, state=state, faults=faults, source=source,
                      connected=self.connected, age=age,
                      stale=not self.connected or age is None or age > FRESHNESS_S,
                      target=target, target_valid=target is not None,
                      # Reduce operands before subtraction: two finite CSV
                      # angles can otherwise overflow into a NaN error arc.
                      position_error=shortest_angle(target % (2*math.pi) - angle % (2*math.pi))
                      if target is not None and angle is not None else None,
                      angle_degrees=finite(math.degrees(angle)) if angle is not None else None,
                      rpm=finite(speed * (60 / (2*math.pi))) if speed is not None else None,
                      direction=None if speed is None else (1 if speed > 1e-5 else -1 if speed < -1e-5 else 0),
                      estimate_torque=estimate,
                      command_torque=get('command_torque') if mode == 4 and state == 3 and faults in (None, 0) else None,
                      kt=kt)
        return result
