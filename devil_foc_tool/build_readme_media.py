"""Render README GIFs from recorded telemetry and labeled synthetic mode demos."""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

if sys.platform != "win32":
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from motor_view_model import MotorViewModel, VIEW_MASK
from motor_view_tab import MotorViewTab, RotorView
from protocol_spec import MODE_NAMES
from scope_tab import ScopeTab
import theme


ROOT = Path(__file__).resolve().parents[1]
MEDIA = ROOT / "docs" / "images"
FPS = 10
PLAYBACK_RATE = 0.25
RECORDS = (
    ("position", "fw19_position_plus_035_final_profile", "位置阶跃 · +0.35 rad"),
    ("speed", "fw19_speed_plus_3_final_profile", "速度跟踪 · 3 rad/s"),
    ("damping", "fw19_damping_from_speed", "速度运行 → 电流阻尼"),
)
FIELDS = ("t", "motor", "tseq", "state", "mode", "faults", "mask",
          "angle_mech", "speed", "iq_a", "iq_target", "vbus", "pos_target", "pos_error")
INTEGER_FIELDS = {"motor", "tseq", "state", "mode", "faults", "mask"}


def import_records(folder, media):
    """Keep original values, timestamps and row order for the displayed channels."""
    data = media / "data"
    data.mkdir(parents=True, exist_ok=True)
    provenance = []
    for name, source, _title in RECORDS:
        path = folder / (source + ".json")
        raw = path.read_bytes()
        report = json.loads(raw)
        if not report.get("completed") or report.get("error"):
            raise ValueError(f"Incomplete recording: {path}")
        samples = report["samples"]
        with (data / (name + ".csv")).open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS, extrasaction="ignore",
                                    lineterminator="\n")
            writer.writeheader()
            writer.writerows(samples)
        provenance.append(dict(file=name + ".csv", source=path.name,
                               source_sha256=hashlib.sha256(raw).hexdigest(),
                               rows=len(samples), info=report["info"]))
    with (data / "sources.json").open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(provenance, stream, ensure_ascii=False, indent=2)
        stream.write("\n")


def save_frame(app, widget, folder, index):
    app.processEvents()
    if not widget.grab().save(str(folder / f"{index:04d}.png")):
        raise OSError(f"Could not save frame {index} in {folder}")


def encode(ffmpeg, folder, destination):
    filters = ("split[a][b];[a]palettegen=max_colors=128:reserve_transparent=0[p];"
               "[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle")
    rendered = folder / "animation.gif"
    subprocess.run([ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
                    "-framerate", str(FPS), "-i", str(folder / "%04d.png"),
                    "-filter_complex", filters, "-loop", "0", "-final_delay", "100",
                    str(rendered)], check=True)
    shutil.copyfile(rendered, destination)
    print(f"{destination.name}: {destination.stat().st_size / 1024:.0f} KiB", flush=True)


def render_recording(app, name, title, folder, media):
    with (media / "data" / (name + ".csv")).open(encoding="utf-8", newline="") as stream:
        rows = [{key: int(value) if key in INTEGER_FIELDS else float(value)
                 for key, value in row.items()} for row in csv.DictReader(stream)]
    origin, last = rows[0]["t"], rows[-1]["t"]
    duration = last - origin
    if duration <= 0 or any(b["t"] < a["t"] for a, b in zip(rows, rows[1:])):
        raise ValueError(f"Invalid recording timestamps: {name}")
    window = QWidget()
    window.resize(1360, 820)
    layout = QVBoxLayout(window)
    heading = QLabel("Devil FOC  /  " + title)
    heading.setObjectName("ScopeTitle")
    layout.addWidget(heading)
    subtitle = QLabel("单轴实测回放 · 2026-11-22 · 固件 1.9.0 · 0.25× 慢放")
    subtitle.setObjectName("Caption")
    layout.addWidget(subtitle)
    body = QHBoxLayout()
    scope = ScopeTab(1)
    for timer in scope.findChildren(QTimer):
        timer.stop()
    scope.sidebar_toggle.setChecked(False)
    keys = ["iq_a", "iq_target", "speed"]
    if name == "position":
        keys += ["angle_mech", "pos_target"]
    scope.set_visible_channels(keys)
    scope.window_spin.setValue(len(rows))
    scope.auto_y.setChecked(False)
    scope._time_origin = origin
    # Fixed axes keep the original transient and noise comparable across frames.
    for unit, plot in zip(scope._axis_signature, scope._plots):
        values = [row[key] for row in rows for key in keys
                  if scope.channel_boxes[key].property("unit") == unit
                  and (key != "pos_target" or row["state"] == 3)]
        low, high = min(values), max(values)
        margin = max((high - low) * 0.12, 0.03)
        # Leave a clear band above the data for the in-plot legend.
        plot.setYRange(low - margin, high + max((high - low) * 0.4, 0.1), padding=0)
    scope._new_y_plots = []
    scope._manual_x = (0, duration)
    scope._set_x_range(0, duration)
    # Export the plot component without inactive acquisition controls.
    scope.graph_scroll.takeWidget()
    body.addWidget(scope.graphics, 3)
    side = QVBoxLayout()
    rotor = RotorView()
    rotor.setMinimumWidth(380)
    side.addWidget(rotor, 1)
    readout = QLabel()
    readout.setWordWrap(True)
    side.addWidget(readout)
    body.addLayout(side, 1)
    layout.addLayout(body, 1)
    progress = QLabel()
    progress.setObjectName("Caption")
    layout.addWidget(progress)
    model = MotorViewModel(1)
    model.set_connected(True)
    model.ingest_feedback(dict(motor=0, source=0, rx_monotonic=origin))
    window.show()
    cursor = 0
    frame_count = math.ceil(duration / PLAYBACK_RATE * FPS) + 1
    try:
        for frame in range(frame_count):
            when = min(last, origin + frame * PLAYBACK_RATE / FPS)
            end = cursor
            while end < len(rows) and rows[end]["t"] <= when:
                end += 1
            batch = [dict(row, rx_monotonic=row["t"]) for row in rows[cursor:end]]
            if batch:
                # Stopped telemetry has no active position target.
                scope.on_telemetry_batch([
                    dict(row, pos_target=row["pos_target"] if row["state"] == 3 else math.nan)
                    for row in batch])
                for row in batch:
                    model.ingest_telemetry(row)
            cursor = end
            value = model.snapshot(0, now=when)
            rotor.set_snapshot(value)
            latest = rows[max(0, cursor - 1)]
            readout.setText(f"{MODE_NAMES.get(latest['mode'], '未知')}\n"
                            f"机械角  {latest['angle_mech']:.3f} rad\n"
                            f"速度     {latest['speed']:.3f} rad/s\n"
                            f"Iq        {latest['iq_a']:.3f} A\n"
                            f"母线     {latest['vbus']:.2f} V")
            scope._redraw()
            progress.setText(f"记录时间 {when - origin:.3f} / {duration:.3f} s"
                             f"    已显示 {cursor} / {len(rows)} 个样本    0.25× 慢放")
            save_frame(app, window, folder, frame)
    finally:
        window.close()
        scope.close()


def render_mode(app, name, mode, folder):
    view = MotorViewTab(1)
    view.resize(1360, 900)
    view.set_connected(True)
    view.render_timer.stop()
    view.source_combo.setItemText(0, "合成遥测")
    view.notice.setText("离线演示 · 合成轨迹 · " + MODE_NAMES[mode])
    view.on_parameter(0, 0x0108, 0.12)
    view.show()
    try:
        for frame in range(40):
            t = frame / FPS
            phase = 2 * math.pi * t / 4
            target = None
            angle, speed, iq = phase, math.pi / 2, 0.45
            if mode == 1:
                iq = 0.6
            elif mode == 2:
                angle, speed, iq = 2 * phase, math.pi, 0.22
            elif mode == 3:
                target = 1.85
                error = 0.9 * (1 - math.cos(phase)) / 2
                angle = target - error
                speed = -0.9 * math.pi / 4 * math.sin(phase)
                iq = 0.4 * error - 0.1 * speed
            elif mode in (4, 5):
                target = 1.8
                angle = target + 0.55 * math.sin(phase)
                speed = 0.55 * math.pi / 2 * math.cos(phase)
                iq = 0.6 * (target - angle) - 0.12 * speed
            view.live_model.clock = lambda value=t: value
            view.live_model.ingest_feedback(dict(motor=0, source=0, rx_monotonic=t))
            view.on_telemetry_batch([dict(
                motor=0, mode=mode, state=3, faults=0, mask=VIEW_MASK,
                rx_monotonic=t, angle_mech=angle, speed=speed, iq_a=iq,
                iq_target=iq, vbus=12.1, pos_target=target,
                pos_error=None if target is None else target - angle)])
            if mode == 4:
                view.on_impedance(dict(motor=0, flags=3, position_rad=target,
                                       torque_command_nm=iq * 0.12, rx_monotonic=t))
            view._refresh()
            view.live_button.setEnabled(False)
            view.source_badge.setText("离线演示 · " + MODE_NAMES[mode])
            view.source_badge.setStyleSheet(theme.badge_qss("idle"))
            save_frame(app, view, folder, frame)
    finally:
        view.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ffmpeg", default="ffmpeg")
    parser.add_argument("--output", type=Path, default=MEDIA)
    parser.add_argument("--records", type=Path, help="Import original live_modes JSON files")
    parser.add_argument("--work", type=Path, help="Parent for temporary rendered frames")
    parser.add_argument("--group", choices=("all", "recordings", "modes"), default="all")
    args = parser.parse_args()
    if not shutil.which(args.ffmpeg):
        parser.error("FFmpeg executable not found")
    args.output.mkdir(parents=True, exist_ok=True)
    if args.records:
        import_records(args.records, args.output)
    elif args.output.resolve() != MEDIA.resolve() and args.group in ("all", "recordings"):
        shutil.copytree(MEDIA / "data", args.output / "data", dirs_exist_ok=True)
    if args.work:
        args.work.mkdir(parents=True, exist_ok=True)
    app = QApplication(["Devil FOC README"])
    theme.apply(app)
    with tempfile.TemporaryDirectory(prefix="readme-motion-", dir=args.work) as temporary:
        work = Path(temporary)
        if args.group in ("all", "recordings"):
            for name, _source, title in RECORDS:
                folder = work / name
                folder.mkdir()
                render_recording(app, name, title, folder, args.output)
                encode(args.ffmpeg, folder, args.output / ("replay-" + name + ".gif"))
        if args.group in ("all", "modes"):
            for mode, name in enumerate(("current", "torque", "speed", "position",
                                         "impedance", "current-hold")):
                folder = work / ("motor-" + name)
                folder.mkdir()
                render_mode(app, name, mode, folder)
                encode(args.ffmpeg, folder, args.output / ("motor-" + name + ".gif"))


if __name__ == "__main__":
    main()
