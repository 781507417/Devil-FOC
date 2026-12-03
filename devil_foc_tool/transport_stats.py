"""Protocol1.7 transport diagnostics, counters are modulo2**32 per boot."""
import struct

CAP_TRANSPORT_STATS=1<<10
LAYOUT=struct.Struct('<IBBHIIIIIHHII')
KEYS=('boot','backend','flags','reserved','rx_bytes','tx_completed_bytes',
      'rx_overflow_bytes','control_rejected','telemetry_dropped','queue_high_water',
      'queue_depth','completed_batches','usb_reset_count')


def parse_stats(payload):
    if len(payload)!=LAYOUT.size: raise ValueError('传输诊断必须为40字节')
    value=dict(zip(KEYS,LAYOUT.unpack(payload)))
    if not value['boot'] or value['backend'] not in (0,1) or value['flags']&~1 or value['reserved']:
        raise ValueError('传输诊断身份或标志非法')
    if value['queue_depth']>value['queue_high_water']: raise ValueError('队列深度超出历史峰值')
    return value


def reply_matches(request_cmd,request,response_cmd,payload):
    if request_cmd!=0x1c or response_cmd!=0x90 or len(request)!=4: return False
    try: return parse_stats(payload)['boot']==struct.unpack('<I',request)[0]
    except (ValueError,struct.error): return False
