"""Offline sensorless wire and missing-data regressions; no Qt or transport."""
import math
import struct
import unittest
import protocol as p
from scope_analysis import waveform_stats

class SensorlessProtocolTests(unittest.TestCase):
    def test_all_28_channels_have_123_bytes(self):
        self.assertEqual(len(p.CHANNELS), 28, 'sensorless telemetry channels missing')
        packet = struct.pack('<BHBBHI28f', 0, 7, 3, 2, 0, (1 << 28)-1, *range(28))
        self.assertEqual(len(packet), 123)
        values = p.parse_telemetry(packet)
        self.assertEqual(values['observer_angle'], 18)
        self.assertEqual(values['observer_v_beta'], 25)
        self.assertEqual(values['sensorless_control_angle'], 26)
        self.assertEqual(values['sensorless_handover_error'], 27)

    def test_nan_is_gap_only_on_new_channels_and_inf_always_rejected(self):
        self.assertEqual(len(p.CHANNELS), 28, 'new telemetry NaN policy missing')
        packet = lambda bit, value: struct.pack('<BHBBHIf', 0, 7, 3, 2, 0, 1 << bit, value)
        self.assertTrue(math.isnan(p.parse_telemetry(packet(18, float('nan')))['observer_angle']))
        self.assertTrue(math.isnan(p.parse_telemetry(packet(26, float('nan')))['sensorless_control_angle']))
        self.assertTrue(math.isnan(p.parse_telemetry(packet(27, float('nan')))['sensorless_handover_error']))
        for bit, value in ((0, float('nan')), (18, float('inf')), (26, float('inf')), (28, 1.0)):
            with self.subTest(bit=bit, value=value), self.assertRaises(ValueError):
                p.parse_telemetry(packet(bit, value))
        with self.assertRaises(ValueError):
            p.parse_telemetry(packet(18, 1.0) + b'\0')
        stats = waveform_stats([0, 1, 2], [1, float('nan'), 3])
        self.assertEqual((stats['count'], stats['total'], stats['mean']), (2, 3, 2))

    def test_typed_config_codec_exists(self):
        import importlib.util
        self.assertIsNotNone(importlib.util.find_spec('sensorless_codec'), 'typed sensorless codec missing')

    def test_canonical_golden_and_typed_field_bits(self):
        from sensorless_codec import FeedbackConfig
        c=FeedbackConfig(2,1,tuple(range(1,31)))
        self.assertEqual(c.crc,0x07aeb28b)
        self.assertEqual(c.pack()[:12],bytes.fromhex('01020100800000000000803f'))
        self.assertEqual(FeedbackConfig().crc,0x477b8b4f)
        self.assertEqual(list(c.fields())[:3],[(1,2),(2,1),(3,0x3f800000)])
        self.assertEqual(FeedbackConfig.unpack(c.pack()),c)
        for bad in (c.pack()[:-1],c.pack()+b'0',c.pack()[:3]+b'1'+c.pack()[4:]):
            with self.assertRaises(ValueError):FeedbackConfig.unpack(bad)
        with self.assertRaises(ValueError):FeedbackConfig(values=(float('nan'),)*30)

    def test_exact_requests_and_coherent_pages(self):
        from sensorless_codec import ConfigPages,FeedbackConfig,parse_page,start_payload
        self.assertEqual(p.encode('FEEDBACK_CFG_BEGIN',(0x12345678,9,3,0,1)),bytes.fromhex('7856341209000000030000000001'))
        self.assertEqual(len(start_payload(7,3,0,2,-30,-1,True)),15)
        self.assertEqual(start_payload(7,3,0,2,-30,-1,True)[-1],3)
        c=FeedbackConfig();pages=ConfigPages(7,3,0)
        page=lambda rev,n:parse_page(struct.pack('<IIBBBBBB',7,rev,0,1,n,2,96 if n==0 else 32,0)+c.pack()[n*96:(n+1)*96])
        self.assertIsNone(pages.add(page(3,0)))
        with self.assertRaises(ValueError):pages.add(page(4,1))
        self.assertEqual(pages.add(page(3,1)),c)
        for direction,target in ((1,-20),(-1,20),(0,20),(1,1e300)):
            with self.assertRaises(ValueError):start_payload(7,3,0,2,target,direction,False)

    def test_status_finite_and_reserved_and_enum_validation(self):
        from sensorless_codec import parse_status,parse_receipt
        packet=struct.pack('<III12BII13f',7,2,1,0,2,0,6,3,0,2,7,3,0,0,0,100,20,*([0.]*13))
        self.assertEqual(parse_status(packet)['phase'],6)
        for bad in (packet[:-1],packet+b'0',packet[:21]+b'1'+packet[22:],packet[:32]+struct.pack('<f',float('nan'))+packet[36:]):
            with self.assertRaises(ValueError):parse_status(bad)
        with self.assertRaises(ValueError):parse_receipt(struct.pack('<IIIIIQBBBB',7,9,2,2,0,1<<40,1,0,0,1))

    def test_quality_gates_flux_helpers_and_summary(self):
        import importlib.util
        self.assertIsNotNone(importlib.util.find_spec('sensorless_codec'))
        from sensorless_codec import (FeedbackConfig, quality_gates, status_summary,
            flux_from_torque_constant, flux_from_bemf)
        config=FeedbackConfig(2,1,(0.5,0.001,0.01,10.0,1.0,500.0,20.0,100.0,0.707,0.5,0.5,2.0,
            1.0,200.0,150.0,80.0,0.1,0.2,5.0,0.02,0.2,0.25,0.2,0.3,1.2,0.35,0.3,10.0,30.0,0.2))
        status=dict(flags=1,phase=6,reason=0,run_id=3,elapsed_ms=100,locked_ms=50,
            observer_angle=1.0,observer_speed=150.0,observer_emf=1.4,observer_flux=0.0102,
            observer_phase_error=0.03,observer_residual=0.02,observer_v_alpha=-1.0,
            observer_v_beta=1.0,reference_angle=0.98,reference_speed=149.0,
            angle_error=0.02,speed_error=1.0,relative_angle=0.2)
        available,rows=quality_gates(status,config)
        self.assertTrue(available)
        self.assertEqual([row[4] for row in rows],[True,True,True,True,True])
        failing=dict(status,observer_phase_error=0.4,observer_speed=10.0,observer_emf=0.1)
        _,rows=quality_gates(failing,config)
        self.assertEqual([row[4] for row in rows],[False,False,True,True,False])
        self.assertFalse(quality_gates(status,None)[0])
        self.assertAlmostEqual(flux_from_torque_constant(0.105,7),0.01,places=6)
        self.assertAlmostEqual(flux_from_bemf(math.sqrt(3.0)*0.01*7*100/math.sqrt(2.0),100,7),0.01,places=6)
        for bad in ((0,7),(0.1,0),(-1,7)):
            with self.assertRaises(ValueError):flux_from_torque_constant(*bad)
        lines=status_summary(status,config)
        self.assertTrue(any('闭环' in line for line in lines))
        self.assertTrue(any('质量门' in line for line in lines))
        self.assertTrue(any('✓' in line for line in lines))

if __name__ == '__main__':
    unittest.main()
