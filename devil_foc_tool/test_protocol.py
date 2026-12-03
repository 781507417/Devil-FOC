# -*- coding: utf-8 -*-
"""协议一致性测试（无需设备）。

用法:  python test_protocol.py
部分断言向量取自固件 motor_protocol.c 在主机端单元测试中的实际输出帧，
用于保证 Python 与 C 两侧编解码完全一致。
"""
import struct
import sys

import protocol


def test_crc_matches_binascii():
    # binascii.crc_hqx 即 CRC-16/XMODEM；与固件 motor_protocol_crc 相同
    assert protocol.crc_hqx(b'123456789', 0) == 0x31C3
    body = bytes([0x81, 0x05, 1, 2, 1, 1, 0])
    assert protocol.crc_hqx(body, 0) == 0x13A1


def test_frame_build_matches_firmware():
    # 固件对 PING 的实际响应帧: AA 55 00 81 05 01 02 01 01 00 A1 13
    frame = protocol.build_frame(protocol.RSP_INFO, bytes([1, 2, 1, 1, 0]), 0)
    expect = bytes.fromhex('AA550081050102010100') + b'\xA1\x13'
    assert frame == expect, frame.hex().upper()

    # 固件 ACK 帧: AA 55 00 83 02 03 00 D7 7D
    frame = protocol.build_frame(protocol.RSP_ACK, bytes([3, 0]), 0)
    assert frame == bytes.fromhex('AA550083020300D77D'), frame.hex().upper()

    # 固件 NAK 帧: AA 55 00 84 02 05 03 3F B6
    frame = protocol.build_frame(protocol.RSP_NAK, bytes([5, 3]), 0)
    assert frame == bytes.fromhex('AA5500840205033FB6'), frame.hex().upper()


def test_parser_roundtrip_and_resync():
    parser = protocol.FrameParser()
    frames = []
    stream = b'garbage\xAA\x55'                       # 垃圾 + 半个帧头
    stream += protocol.build_frame(protocol.RSP_ACK, b'\x01\x00', 9)
    stream += b'\xAA\x55\x99\x99\x99'                 # 坏帧头
    stream += protocol.build_frame(protocol.RSP_INFO, bytes([1, 2, 1, 1, 0]), 4)
    frames = parser.feed(stream)
    assert len(frames) == 2
    assert frames[0] == (9, protocol.RSP_ACK, b'\x01\x00')
    assert frames[1][1] == protocol.RSP_INFO
    assert protocol.parse_info(frames[1][2])['fw'] == '1.1.0'

    # 分片到达
    parser2 = protocol.FrameParser()
    f = protocol.build_frame(protocol.RSP_PARAM_VALUE,
                             struct.pack('<BHf', 1, 0x0101, 3.25), 2)
    assert parser2.feed(f[:5]) == []
    got = parser2.feed(f[5:])
    assert len(got) == 1
    motor, pid, value = protocol.parse_param_value(got[0][2])
    assert (motor, pid, value) == (1, 0x0101, 3.25)


def test_status_layout():
    # 构造与固件 reply_status 相同布局的 88 字节载荷
    floats = [0.0, 0.0, 0.0, 0.0,        # ia, ib, ic, id
              1.5, 0.5, 0.0, 0.0,        # iq, iq_target, vd, vq
              24.0, 2.5, 12.0, 3.25,     # vbus, angle_mech, speed, pos_target
              0.0, 0.0, 0.0,             # pos_error, angle_elec, torque
              0.05, 0.4, 0.5]            # duty_a, duty_b, duty_c
    payload = struct.pack('<BBBIBI', 0, 3, 2, 0, 7, 42)
    payload += struct.pack('<18f', *floats)
    payload += struct.pack('<I', 9)
    assert len(payload) == 88
    s = protocol.parse_status(payload)
    assert s['state'] == 3 and s['mode'] == 2
    assert s['calibrated'] and s['aligned'] and s['last_command_ok']
    assert s['iq_a'] == 1.5 and s['iq_target'] == 0.5
    assert s['vbus'] == 24.0 and s['speed'] == 12.0
    assert s['angle_mech'] == 2.5 and s['pos_target'] == 3.25
    assert s['saturation_count'] == 9 and s['command_count'] == 42


def test_telemetry_layout():
    mask = (1 << 0) | (1 << 3) | (1 << 16)   # iq, speed, pos_target
    payload = struct.pack('<BHBBHI', 1, 7, 3, 2, 0, mask)
    payload += struct.pack('<3f', 1.5, 12.0, 3.25)
    data = protocol.parse_telemetry(payload)
    assert data['motor'] == 1 and data['tseq'] == 7
    assert data['iq_a'] == 1.5 and data['speed'] == 12.0
    assert data['pos_target'] == 3.25
    assert 'id_a' not in data


def test_payload_builders():
    assert protocol.payload_get_status(1) == b'\x01'
    assert protocol.payload_motor_action(0, 3) == b'\x00\x03'
    p = protocol.payload_set_target(1, protocol.TARGET_POSITION, 5.5)
    assert struct.unpack('<BBf', p) == (1, 3, 5.5)
    p = protocol.payload_telem_config(1, 0x00040009, 5)
    assert struct.unpack('<BIB', p) == (1, 0x00040009, 5)
    p = protocol.payload_param_set(0, 0x0101, 0.5)
    assert struct.unpack('<BHf', p) == (0, 0x0101, 0.5)
    assert len(protocol.payload_param_get(0, 0x0112)) == 3


def test_parser_byte_by_byte():
    """逐字节到达（read(1)）时不能丢帧，尤其是 AA 55 拆成两包的情况。"""
    frame = protocol.build_frame(protocol.RSP_INFO, bytes([1, 1, 1, 1, 0]), 0)
    parser = protocol.FrameParser()
    frames = []
    for byte in frame:
        frames.extend(parser.feed(bytes([byte])))
    assert len(frames) == 1, frames
    assert frames[0][1] == protocol.RSP_INFO
    assert protocol.parse_info(frames[0][2])['motors'] == 1

    # 半帧头 + 噪声 + 完整帧
    parser2 = protocol.FrameParser()
    stream = b'\xAA' + b'\x12\x34' + frame
    got = []
    for byte in stream:
        got.extend(parser2.feed(bytes([byte])))
    assert len(got) == 1 and got[0][1] == protocol.RSP_INFO


def test_text_of_extracts_lines():
    from serial_link import text_of
    mixed = protocol.build_frame(protocol.RSP_ACK, b'\x01\x00', 1)
    mixed += b'm0 state=STOPPED\r\n'
    text = text_of(mixed)
    assert 'STOPPED' in text
    assert '\xAA' not in text and '\xaa' not in text


def test_diag_layout():
    """DIAG 47 字节载荷布局与固件 handle_get_diag 一致。"""
    payload = struct.pack('<BIIIIHHBB5fHH', 1,
                          0x12, 3560, 3540, 400000,
                          0x0111, 0x0082, 2, 0,
                          7.0, 0.5, 1.25, 2047.0, 2048.0,
                          2050, 2044)
    assert len(payload) == 47
    d = protocol.parse_diag(payload)
    assert d['motor'] == 1 and d['board_fault'] == 0x12
    assert d['isr_max_cycles'] == 3560 and d['isr_max_steady'] == 3540
    assert d['sample_count'] == 400000
    assert d['driver_status1'] == 0x0111 and d['driver_status2'] == 0x0082
    assert d['ident_state'] == 2 and d['ident_reason'] == 0
    assert d['ident_pole_pairs'] == 7.0 and d['ident_offset_rad'] == 0.5
    assert d['elec_offset_rad'] == 1.25
    assert d['offset_b'] == 2047.0 and d['offset_c'] == 2048.0
    assert d['raw_b'] == 2050 and d['raw_c'] == 2044
    assert protocol.payload_get_diag(0) == b'\x00'
    # 截断帧必须抛 ValueError 而不是崩溃
    try:
        protocol.parse_diag(payload[:20])
        assert False, '应当抛出 ValueError'
    except ValueError:
        pass


def test_params_metadata():
    """参数表覆盖 0x0101~当前最大 ID 且元数据自洽。"""
    ids = sorted(protocol.PARAMS)
    assert ids[0] == 0x0101
    # 固件当前定义的全部参数 ID（连续编号，新增参数只需在 spec 加行）
    expected = list(range(0x0101, ids[-1] + 1))
    assert ids == expected, [hex(i) for i in set(expected) - set(ids)]
    for pid, spec in protocol.PARAMS.items():
        assert spec['lo'] <= spec['hi'], pid
        assert spec['group'] in protocol.PARAM_GROUP_ORDER, pid
        if spec['enum']:
            for value in spec['enum']:
                assert spec['lo'] <= value <= spec['hi'], (pid, value)
    # 只读集合与元数据一致
    assert protocol.PARAM_READONLY == {
        pid for pid, p in protocol.PARAMS.items() if p['readonly']}
    # PARAMS_SORTED 覆盖全部且按分组排序
    assert sorted(protocol.PARAMS_SORTED) == ids


def test_param_display_and_parse():
    assert protocol.param_display(0x0116, 1.0) == 'LADRC (1)'
    assert protocol.param_display(0x0109, 7.0) == '7'
    assert protocol.param_display(0x0101, 0.45) == '0.45'
    # 枚举输入：标签或数值均可
    assert protocol.param_parse_input(0x0116, 'SMC') == 2.0
    assert protocol.param_parse_input(0x0116, ' 1 ') == 1.0
    assert protocol.param_parse_input(0x010A, '-1') == -1.0
    # 非法枚举 / 非整数
    for bad in ('PID (0)', 'xx', '3'):
        try:
            protocol.param_parse_input(0x0116, bad)
            assert False, bad
        except ValueError:
            pass
    try:
        protocol.param_parse_input(0x0109, '7.5')
        assert False
    except ValueError:
        pass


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
    print('全部 %d 项协议测试通过。' % len(tests))


if __name__ == '__main__':
    main()
