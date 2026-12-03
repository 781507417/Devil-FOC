# -*- coding: utf-8 -*-
"""协议数据表（protocol_spec）自检 + 表驱动编解码往返测试。

数据与逻辑分离后，新增消息/参数/通道只需在 protocol_spec.py 加行，
本文件用通用断言自动覆盖新增内容，无需为每条消息手写测试。
"""
import struct
import sys

import protocol
import protocol_spec as spec


def test_message_table_consistency():
    """消息码唯一、名称唯一、字段格式合法、载荷尺寸与布局一致。"""
    codes = [m.code for m in spec.MESSAGES]
    names = [m.name for m in spec.MESSAGES]
    assert len(codes) == len(set(codes)), '消息码重复'
    assert len(names) == len(set(names)), '消息名重复'
    for m in spec.MESSAGES:
        for field in m.fields:
            assert field.fmt in ('B', 'b', 'H', 'I', 'f'), (m.name, field)
        if not m.variadic:
            size = struct.calcsize('<' + ''.join(f.fmt for f in m.fields))
            assert size <= (spec.MAX_TX_PAYLOAD if m.to_device
                            else spec.MAX_RX_PAYLOAD), m.name


def test_generated_constants_match_codes():
    """protocol.py 由表生成的 CMD_*/RSP_*/ACTION_*/TARGET_* 与表一致。"""
    for m in spec.MESSAGES:
        prefix = 'CMD_' if m.to_device else 'RSP_'
        assert getattr(protocol, prefix + m.name) == m.code
    for name, code in spec.ACTIONS.items():
        assert getattr(protocol, 'ACTION_' + name) == code
    for name, code in spec.TARGET_MODES.items():
        assert getattr(protocol, 'TARGET_' + name) == code
    assert protocol.MESSAGES_BY_NAME['DIAG'].code == 0x87
    assert protocol.message('SET_TARGET').name == 'SET_TARGET'


def test_fixed_messages_roundtrip():
    """所有定长消息 encode -> decode 无损往返（含边界值）。"""
    samples = {
        'PING': {},
        'GET_STATUS': {'motor': 1},
        'MOTOR_ACTION': {'motor': 0, 'action': 5},
        'SET_TARGET': {'motor': 1, 'mode': 3, 'value': -5.5},
        'TELEM_CONFIG': {'motor': 0, 'mask': 0x0003FFFF, 'divider': 10},
        'PARAM_GET': {'motor': 2, 'param': 0x0130},
        'PARAM_SET': {'motor': 0, 'param': 0x010A, 'value': -1.0},
        'GET_DIAG': {'motor': 0},
        'INFO': {'proto': 1, 'motors': 2, 'fw_major': 1,
                 'fw_minor': 1, 'fw_patch': 0},
        'ACK': {'seq': 255, 'code': 0},
        'NAK': {'seq': 7, 'code': 6},
        'PARAM_VALUE': {'motor': 1, 'param': 0x0128, 'value': 1e-7},
    }
    for name, values in samples.items():
        payload = protocol.encode(name, values)
        # 按码值解码（设备侧真实路径）
        decoded = protocol.decode(protocol.message(name).code, payload)
        for key, value in values.items():
            got = decoded[key]
            if isinstance(value, float):
                # f32 精度容差（1e-7 这类值无法被 float32 精确表示）
                import math
                assert math.isclose(got, value, rel_tol=1e-6), \
                    (name, key, got, value)
            else:
                assert got == value, (name, key, got, value)
    # encode 也能按码值寻址
    assert protocol.encode(0x02, {'motor': 0}) == b'\x00'


def test_status_message_size_is_88():
    """STATUS 载荷必须仍是 88 字节（与固件 reply_status 一致）。"""
    message = protocol.message('STATUS')
    fmt = '<' + ''.join(f.fmt for f in message.fields)
    assert struct.calcsize(fmt) == 88


def test_diag_message_size_is_47():
    message = protocol.message('DIAG')
    fmt = '<' + ''.join(f.fmt for f in message.fields)
    assert struct.calcsize(fmt) == 47


def test_channels_table():
    """通道位 0..N-1 连续唯一；掩码全 1 展开与通道数一致。"""
    bits = [c.bit for c in spec.CHANNELS]
    assert bits == list(range(len(spec.CHANNELS)))
    keys = [c.key for c in spec.CHANNELS]
    assert len(keys) == len(set(keys))
    assert protocol.TELEM_MASK_ALL == (1 << len(spec.CHANNELS)) - 1
    # 全通道遥测往返
    mask = protocol.TELEM_MASK_ALL
    header = struct.pack('<BHBBHI', 0, 9, 3, 2, 0, mask)
    values = [float(i + 1) for i in range(len(spec.CHANNELS))]
    data = protocol.decode(protocol.RSP_TELEMETRY,
                           header + struct.pack('<%df' % len(values), *values))
    for channel, value in zip(spec.CHANNELS, values):
        assert data[channel.key] == value, channel.key


def test_status_float_keys_match_firmware_order():
    """STATUS 的 18 个 float 键序与固件 foc_telemetry_t 字段序一致。"""
    assert list(spec.STATUS_FLOAT_KEYS)[:6] == \
        ['ia_a', 'ib_a', 'ic_a', 'id_a', 'iq_a', 'iq_target']
    assert len(spec.STATUS_FLOAT_KEYS) == 18
    assert len(set(spec.STATUS_FLOAT_KEYS)) == 18


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    failed = 0
    for test in tests:
        try:
            test()
            print('PASS: %s' % test.__name__)
        except AssertionError as exc:
            failed += 1
            print('FAIL: %s -> %s' % (test.__name__, exc))
    if failed:
        sys.exit(1)
    print('全部 %d 项数据表测试通过。' % len(tests))


if __name__ == '__main__':
    main()
