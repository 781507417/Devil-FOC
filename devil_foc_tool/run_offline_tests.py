"""Explicit safe offline suite; each script gets its own Qt process.

No live test is discovered or imported. No device port is opened.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

SCRIPTS = (
    'test_protocol.py', 'test_spec.py', 'test_param_transactions.py',
    'test_serial_stream.py', 'test_command_tracker.py',
    'test_capture_scope_console.py', 'test_gui_pipeline.py',
    'test_host_diagnostics.py', 'test_integration_review_regressions.py',
    'test_scope_analysis.py', 'test_tune_loop.py', 'test_loopback.py',
    'test_jobs_protocol.py', 'test_job_client.py', 'test_jobs_gui.py',
    'test_jobs_cli.py',
    'test_sensorless_protocol.py', 'test_sensorless_client.py',
    'test_sensorless_gui.py', 'test_sensorless_cli.py',
    'test_runtime_controls.py',
    'test_impedance.py', 'test_impedance_gui.py', 'test_impedance_cli.py',
    'test_pipeline_performance.py', 'test_motor_view.py',
    'test_winusb_transport.py', 'test_winusb_native.py',
    'test_transport_stats.py', 'test_transport_cli.py',
    'test_telemetry_subscriptions.py', 'test_twin_transport_integration.py',
    'test_comm_transport_diagnostics.py',
    'test_scope_workflow.py', 'test_recording_session.py',
    'test_recording_integration.py',
    'test_scope_buffer_mouse.py',
    'test_scope_navigation.py', 'test_recording_panel_layout.py',
    'test_scope_live_usability.py', 'test_telemetry_recovery.py',
    'test_live_tuning_panel.py', 'test_live_tuning_integration.py', 'test_runtime_gains.py',
    'test_current_impedance.py', 'test_current_haptics_gui.py', 'test_current_impedance_ki.py',
)


def main():
    root = Path(__file__).resolve().parent
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen',
               QT_QPA_FONTDIR='C:/Windows/Fonts', PYTHONIOENCODING='utf-8')
    results = []
    for script in SCRIPTS:
        start = time.perf_counter()
        result = subprocess.run([sys.executable, str(root / script)], cwd=root,
            env=env, capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=90)
        # Qt slot exceptions can reach stderr without changing the process exit code.
        failed = result.returncode != 0 or 'Traceback (most recent call last)' in result.stderr
        item = dict(script=script, returncode=result.returncode, failed=failed,
                    elapsed_s=round(time.perf_counter() - start, 3),
                    stdout=result.stdout, stderr=result.stderr)
        results.append(item)
        print('%s %s (%.3fs)' % ('FAIL' if failed else 'PASS', script, item['elapsed_s']), flush=True)
        if failed:
            print(result.stdout + result.stderr, flush=True)
    (root / 'offline_verification_scope_recording.json').write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding='utf-8')
    return int(any(item['failed'] for item in results))


if __name__ == '__main__':
    sys.exit(main())
