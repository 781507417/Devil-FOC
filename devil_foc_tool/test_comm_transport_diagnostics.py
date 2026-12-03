"""Offline transport diagnostic rendering, including independent uint32 wraps."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import unittest
from PyQt5.QtWidgets import QApplication
from comm_tab import CommTab

APP = QApplication.instance() or QApplication([])


class Tests(unittest.TestCase):
    def setUp(self):
        self.tab = CommTab()
        self.tab.timer.stop()

    def tearDown(self):
        self.tab.close()

    def update(self, byte_count, batches, *, received_at=1., generation=1,
               boot=7, backend=1, resets=0, connected=True):
        self.tab.update_health({'generation': generation}, {}, connected=connected,
            device_transport=dict(boot=boot, backend=backend, flags=1, reserved=0,
                rx_bytes=0, tx_completed_bytes=byte_count, completed_batches=batches,
                rx_overflow_bytes=0, control_rejected=0, telemetry_dropped=0,
                queue_depth=0, queue_high_water=2, usb_reset_count=resets,
                received_at=received_at))
        return self.tab.device_transport_label.text()

    def test_first_sample_has_no_interval_average(self):
        self.assertIn('平均批量 -- B', self.update(1024, 2))

    def test_average_uses_interval_instead_of_lifetime_totals(self):
        self.update(1024, 2)
        self.assertIn('平均批量 128.0 B', self.update(1280, 4, received_at=2.))

    def test_independent_uint32_rollovers(self):
        for before_bytes, before_batches, after_bytes, after_batches in (
            (0xfffffe00, 8388607, 512, 8388609),
            (1000, 0xffffffff, 2024, 1),
            (0xfffffe00, 0xffffffff, 512, 1),
        ):
            with self.subTest(before_bytes=before_bytes, before_batches=before_batches):
                self.tab.update_health({}, {})
                self.update(before_bytes, before_batches)
                self.assertIn('平均批量 512.0 B',
                              self.update(after_bytes, after_batches, received_at=2.))

    def test_new_session_boot_backend_or_usb_reset_starts_new_interval(self):
        for change in ({'generation': 2}, {'boot': 8}, {'backend': 0}, {'resets': 1}):
            with self.subTest(change=change):
                self.tab.update_health({}, {})
                self.update(1024, 2)
                self.update(2048, 4, received_at=2.)
                self.assertIn('平均批量 -- B', self.update(128, 1, received_at=3., **change))
                self.assertIn('平均批量 64.0 B', self.update(256, 3, received_at=4., **change))

    def test_duplicate_health_refresh_retains_latest_interval_average(self):
        self.update(1024, 2)
        self.update(1280, 4, received_at=2.)
        self.assertIn('平均批量 128.0 B', self.update(1280, 4, received_at=2.))

    def test_interval_without_completed_batches_is_unknown(self):
        self.update(1024, 2)
        self.assertIn('平均批量 -- B', self.update(1024, 2, received_at=2.))

    def test_disconnect_or_missing_stats_clears_baseline(self):
        self.update(1024, 2)
        self.assertIn('平均批量 -- B', self.update(2048, 4, received_at=2., connected=False))
        self.assertIn('平均批量 -- B', self.update(3072, 6, received_at=3.))
        self.tab.update_health({'generation': 1}, {}, connected=True)
        self.assertIn('平均批量 -- B', self.update(4096, 8, received_at=4.))


if __name__ == '__main__':
    unittest.main()
