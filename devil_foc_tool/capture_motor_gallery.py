"""Render the README motor-view gallery with synthetic feedback and no device."""

import argparse
import os
from pathlib import Path
import sys

if sys.platform != "win32":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication

from motor_view_tab import MotorViewTab, VIEW_MASK
import theme


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).resolve().parents[1] / "docs" / "images")
    output = parser.parse_args().output
    output.mkdir(parents=True, exist_ok=True)

    app = QApplication(["Devil FOC"])
    theme.apply(app)
    view = MotorViewTab()
    view.resize(1100, 760)
    view.set_connected(True)
    view.render_timer.stop()
    view.source_combo.setItemText(0, "合成遥测")
    view.live_button.setEnabled(False)
    view.notice.setText("离线演示 · 所有数值由截图脚本生成，未连接设备。")
    view.show()

    # Name, mode, mechanical angle, speed, Iq, position target.
    cases = (
        ("current", 0, 0.82, 3.8, 0.45, None),
        ("torque", 1, 2.20, 2.3, 0.60, None),
        ("speed", 2, 4.05, 8.0, 0.22, None),
        ("position", 3, 1.55, 0.6, 0.31, 1.85),
        ("impedance", 4, 2.22, -0.2, 0.18, 1.80),
        ("current-hold", 5, 5.58, 0.02, -0.34, 5.40),
    )
    for index, (name, mode, angle, speed, iq, target) in enumerate(cases):
        now = 100.0 + index
        view.live_model.clock = lambda value=now: value
        view.live_model.reset()
        view.on_feedback(dict(motor=0, source=0, _received_at=now))
        view.on_parameter(0, 0x0108, 0.12)
        view.on_telemetry_batch([dict(
            motor=0, mode=mode, state=3, faults=0, mask=VIEW_MASK,
            rx_monotonic=now, angle_mech=angle, speed=speed, iq_a=iq, vbus=12.1,
            pos_target=target, pos_error=None if target is None else target - angle,
        )])
        if mode == 4:
            view.on_impedance(dict(motor=0, flags=3, position_rad=target,
                                   torque_command_nm=0.022, _received_at=now))
        view._refresh()
        view.live_button.setEnabled(False)
        view.source_badge.setText("离线演示")
        view.source_badge.setStyleSheet(theme.badge_qss("idle"))
        app.processEvents()
        path = output / f"motor-{name}.png"
        if not view.grab().save(str(path)):
            raise OSError(f"无法保存截图 {path}")
        print(path)
    view.close()


if __name__ == "__main__":
    main()
