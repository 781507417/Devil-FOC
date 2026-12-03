"""Offline layout behavior of the compact recording controls."""
import os
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PyQt5.QtWidgets import QApplication, QToolButton
from recording_panel import RecordingPanel
from recording_session import RecordingSession

APP = QApplication.instance() or QApplication([])


class RecordingPanelLayoutTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.session = RecordingSession()
        self.addCleanup(self.session.stop, 2)
        self.panel = RecordingPanel(self.session, lambda: {0: (1, 10)}, compact=True)
        self.addCleanup(self.panel.close)
        self.path = str(Path(self.folder.name) / 'record.csv')
        self.panel.path_edit.setText(self.path)

    def disclosure(self):
        buttons = [button for button in self.panel.findChildren(QToolButton)
                   if '文件' in button.text() and '路径' in button.text()]
        self.assertEqual(len(buttons), 1, 'compact panel needs one explicit file/path disclosure')
        return buttons[0]

    def test_path_is_collapsed_by_default_and_can_be_edited_when_open(self):
        self.assertFalse(self.panel.path_edit.isVisibleTo(self.panel))
        button = self.disclosure()
        button.click()
        self.assertTrue(self.panel.path_edit.isVisibleTo(self.panel))
        self.assertTrue(self.panel.choose_btn.isVisibleTo(self.panel))
        self.assertTrue(self.panel.path_edit.isEnabled())
        self.assertEqual(self.panel.path_edit.text(), self.path)
        button.click()
        self.assertFalse(self.panel.path_edit.isVisibleTo(self.panel))

    def test_only_relevant_action_is_visible_through_recording_lifecycle(self):
        self.assertTrue(self.panel.start_btn.isVisibleTo(self.panel))
        self.assertFalse(self.panel.stop_btn.isVisibleTo(self.panel))
        self.assertFalse(self.panel.start_btn.isEnabled())
        self.session.set_connected(True, generation=7)
        self.panel.start_btn.click()
        self.assertEqual(self.session.snapshot()['state'], 'waiting')
        self.assertFalse(self.panel.start_btn.isVisibleTo(self.panel))
        self.assertTrue(self.panel.stop_btn.isVisibleTo(self.panel))
        self.assertTrue(self.panel.stop_btn.isEnabled())
        self.assertFalse(self.panel.path_edit.isEnabled())
        self.assertIn(self.path, self.panel.status_label.toolTip())
        self.disclosure().click()
        self.assertEqual(self.panel.path_edit.text(), self.path)
        self.assertTrue(self.panel.profile_label.isVisibleTo(self.panel))
        self.assertIn('M0', self.panel.profile_label.text())
        self.session.on_subscription_result(0, 1, 10, True)
        self.assertFalse(self.panel.start_btn.isVisibleTo(self.panel))
        self.assertTrue(self.panel.stop_btn.isVisibleTo(self.panel))
        self.panel.stop_btn.click()
        self.session.stop(2)
        self.assertTrue(self.panel.start_btn.isVisibleTo(self.panel))
        self.assertFalse(self.panel.stop_btn.isVisibleTo(self.panel))
        self.assertTrue(self.panel.start_btn.isEnabled())

    def test_file_errors_remain_visible_with_disclosure_closed(self):
        self.session.set_connected(True, generation=7)
        Path(self.path).write_text('keep', encoding='utf-8')
        self.panel.start_btn.click()
        self.assertFalse(self.panel.path_edit.isVisibleTo(self.panel))
        self.assertTrue(self.panel.error_label.isVisibleTo(self.panel))
        self.assertTrue(self.panel.error_label.text())
        self.assertEqual(Path(self.path).read_text(encoding='utf-8'), 'keep')

    def test_noncompact_panel_keeps_path_and_both_actions_visible(self):
        panel = RecordingPanel(self.session)
        self.addCleanup(panel.close)
        self.assertTrue(panel.path_edit.isVisibleTo(panel))
        self.assertTrue(panel.start_btn.isVisibleTo(panel))
        self.assertTrue(panel.stop_btn.isVisibleTo(panel))
        self.assertTrue(panel.profile_label.isVisibleTo(panel))


if __name__ == '__main__':
    unittest.main()
