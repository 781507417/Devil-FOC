"""Current impedance 1.9 wire contract shared by GUI and CLI (little-endian float32).

Targets live in RAM only. SET never starts the motor and must never be retried
automatically; GET reconciles a lost reply by boot, request ID and exact values.
"""
from dataclasses import dataclass, asdict
import math
import struct

CAP_CURRENT_IMPEDANCE = 1 << 12
TARGET_KEYS = ('position_rad', 'velocity_rad_s', 'current_ff_a', 'stiffness_a_rad',
               'damping_a_s_rad', 'velocity_limit_rad_s', 'current_limit_a')
RUNTIME_KEYS = ('position_error_rad', 'q_target_a', 'current_command_a', 'speed_rad_s')

@dataclass(frozen=True)
class CurrentImpedanceTarget:
    position_rad: float = 0.
    velocity_rad_s: float = 0.
    current_ff_a: float = 0.
    stiffness_a_rad: float = 0.
    damping_a_s_rad: float = 0.
    velocity_limit_rad_s: float = 1.
    current_limit_a: float = .01

    def pack(self):
        try:
            result = struct.pack('<7f', *(getattr(self, key) for key in TARGET_KEYS))
        except (OverflowError, struct.error) as exc:
            raise ValueError('目标超出 float32 范围') from exc
        if not all(math.isfinite(value) for value in struct.unpack('<7f', result)):
            raise ValueError('目标必须是有限数值')
        return result

    def to_dict(self):
        return asdict(self)

    def normalized(self):
        """Canonicalize before sending, making firmware's wrap a no-op.

        Both the position input and TWO_PI are float32, matching the core.
        Rounding a value just below the upper endpoint may produce TWO_PI;
        map that result to zero so the stored target stays bitwise identical.
        """
        values=list(struct.unpack('<7f',self.pack()))
        two_pi=struct.unpack('<f',struct.pack('<f',2*math.pi))[0]
        position=math.fmod(values[0],two_pi)
        if position<0: position+=two_pi
        position=struct.unpack('<f',struct.pack('<f',position))[0]
        values[0]=0. if position>=two_pi or position==0 else position
        return CurrentImpedanceTarget(*values)

    def validate(self, current_limit=None, speed_limit=None):
        # Validate the actual wire values so GUI decimal rounding cannot change
        # the result after a successful local check.
        v = CurrentImpedanceTarget(*struct.unpack('<7f', self.pack()))
        if not 0 <= v.stiffness_a_rad <= 10000 or not 0 <= v.damping_a_s_rad <= 10000:
            raise ValueError('刚度与阻尼须在 0..10000 内')
        if v.velocity_limit_rad_s <= 0 or abs(v.velocity_rad_s) > v.velocity_limit_rad_s:
            raise ValueError('速度限幅须 >0，且不小于速度前馈的绝对值')
        if v.current_limit_a <= 0 or abs(v.current_ff_a) > v.current_limit_a:
            raise ValueError('电流限幅须 >0，且不小于电流前馈的绝对值')
        if current_limit is not None or speed_limit is not None:
            if any(x is None or not math.isfinite(x) or x <= 0 for x in (current_limit,speed_limit)):
                raise ValueError('先读取有效的电流限幅和速度限幅')
            cap = struct.unpack('<f', struct.pack('<f', current_limit))[0]
            if v.current_limit_a > cap:
                raise ValueError('电流限幅超过 设备电流限幅 (%.6g A)' % cap)
            if v.velocity_limit_rad_s > speed_limit:
                raise ValueError('速度限幅超过设备配置 (%.6g rad/s)' % speed_limit)
        return self

def _identity(boot, motor):
    if not isinstance(boot, int) or not 0 < boot <= 0xffffffff or motor not in (0,1):
        raise ValueError('启动会话或轴号非法')

def set_payload(boot, request_id, revision, motor, target):
    _identity(boot,motor)
    if not 0 < request_id <= 0xffffffff or not 0 <= revision <= 0xffffffff:
        raise ValueError('请求号或修订号非法')
    target.validate()
    return struct.pack('<IIIB',boot,request_id,revision,motor) + target.normalized().pack()

def get_payload(boot,motor):
    _identity(boot,motor)
    return struct.pack('<IB',boot,motor)

def parse_snapshot(payload):
    if len(payload) != 60:
        raise ValueError('电流保持/阻尼快照须为 60 字节')
    fields = ('boot','revision','last_request','motor','mode','state','flags') + TARGET_KEYS + RUNTIME_KEYS
    result = dict(zip(fields,struct.unpack('<IIIBBBB11f',payload)))
    _identity(result['boot'],result['motor'])
    flags=result['flags']
    if result['mode'] not in range(6) or result['state'] not in range(5) or flags & ~15:
        raise ValueError('电流保持/阻尼快照枚举或标志非法')
    if not all(math.isfinite(result[key]) for key in TARGET_KEYS+RUNTIME_KEYS):
        raise ValueError('电流保持/阻尼快照含非法浮点')
    valid,active=bool(flags & 1),bool(flags & 2)
    if valid and (result['mode'] != 5 or result['state'] not in (0, 3)):
        raise ValueError('有效电流目标与设备模式 / 状态矛盾')
    if active != (result['mode']==5 and result['state']==3):
        raise ValueError('电流保持/阻尼运行标志矛盾')
    if active and (not valid or flags & 12 != 12):
        raise ValueError('电流保持/阻尼运行缺少有效目标/校准/对齐')
    if valid:
        CurrentImpedanceTarget(**{key:result[key] for key in TARGET_KEYS}).validate()
        if result['last_request']==0:
            raise ValueError('有效目标缺少请求号')
    elif any(result[key] != 0 for key in TARGET_KEYS):
        raise ValueError('无效目标快照应清零')
    if not active and any(result[key] != 0 for key in RUNTIME_KEYS):
        raise ValueError('未运行的实时计算字段应清零')
    return result

def reply_matches(request_cmd,request,response_cmd,payload):
    try:
        if response_cmd!=0x92 or request_cmd not in (0x1f,0x20): return False
        if len(request)!=(41 if request_cmd==0x1f else 5): return False
        result=parse_snapshot(payload)
        motor=request[12] if request_cmd==0x1f else request[4]
        return (result['boot']==int.from_bytes(request[:4],'little') and result['motor']==motor
            and (request_cmd==0x20 or result['last_request']==int.from_bytes(request[4:8],'little')))
    except (ValueError,struct.error,IndexError):
        return False

def classify_snapshot(result,boot,request_id,target):
    """A retained request ID after STOP is a cleared target, never applied."""
    if result['boot']!=boot or result['last_request']!=request_id:
        return 'unknown'
    if not result['flags'] & 1:
        return 'cleared'
    actual=CurrentImpedanceTarget(**{key:result[key] for key in TARGET_KEYS})
    return 'applied' if actual.pack()==target.normalized().pack() and result['mode']==5 else 'unknown'
