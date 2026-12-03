"""Stacked before/after animation built from YJFL's own GUI widgets.

Flies the default aircraft hands-off to a settled state, then from that one
state flies the same elevator doublet twice - default, and with Cm_q scaled -
and renders each frame as two stacked instrument panels (YJFL GaugeRow plus a
YJFL StripChart of pitch rate), saved as PNG frames for ffmpeg.

Usage: python tools/media/pitch_damping_compare.py <repo> <frames dir> [factor]
Then: ffmpeg -framerate 30 -i <frames dir>/f%04d.png ... (see docs/media/README.md)
"""
import copy
import sys
from pathlib import Path

FPS = 30
SETTLE = 240.0
T_PRE, T_POST = 1.5, 9.0
AMP, HALF, RAMP = 0.2, 1.0, 0.15
RATE = 200.0
H = 1.0 / RATE


def smooth_pulse(t, t0, t1, ramp):
    import numpy as np
    if t <= t0 or t >= t1 + ramp:
        return 0.0
    if t < t0 + ramp:
        return 0.5 * (1 - np.cos(np.pi * (t - t0) / ramp))
    if t <= t1:
        return 1.0
    return 0.5 * (1 + np.cos(np.pi * (t - t1) / ramp))


def doublet(tau):
    return AMP * (smooth_pulse(tau, 0.0, HALF - RAMP, RAMP)
                  - smooth_pulse(tau, HALF, 2 * HALF - RAMP, RAMP))


def fly_runs(factor):
    from yjfl import FlightModel, Params, PilotCommands, AutopilotConfig, AutoStopConfig
    from yjfl import tuning
    from yjfl.replay import TRIM_THROTTLE

    runs = {}
    for name, f in (("default", 1.0), ("modified", factor)):
        m = FlightModel(params=Params.load(), autopilot=AutopilotConfig(False, False),
                        autostop=AutoStopConfig(enabled=False))
        s = m.reset()
        n = int(round(SETTLE / H))
        for k in range(n):
            s = m.step(k * H, s, H, PilotCommands(0, 0, 0, TRIM_THROTTLE))
        t0 = n * H
        if f != 1.0:
            key = "aero.Cm_q"
            tuning.apply(m.p, key, tuning.tunable_for(key, m.p).get(m.p) * f)
        frames, every = [], int(round(RATE / FPS))
        n = int(round((T_PRE + T_POST) / H))
        for k in range(n + 1):
            tau = k * H - T_PRE
            pilot = PilotCommands(0, doublet(tau), 0, TRIM_THROTTLE)
            m.derivative(t0 + k * H, s, pilot, record=True)
            if k % every == 0:
                frames.append((tau, pilot.pitch, copy.copy(m.out)))
            if k < n:
                s = m.step(t0 + k * H, s, H, pilot)
        runs[name] = frames
    return runs


def main():
    repo, outdir = Path(sys.argv[1]), Path(sys.argv[2])
    factor = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
    outdir.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(repo))

    import numpy as np
    import pyqtgraph as pg
    from PyQt6.QtCore import Qt
    from PyQt6.QtGui import QFont
    from PyQt6.QtWidgets import QApplication, QHBoxLayout, QLabel, QVBoxLayout, QWidget

    runs = fly_runs(factor)
    print("flown:", {k: len(v) for k, v in runs.items()}, flush=True)

    app = QApplication(sys.argv)
    from yjfl.gui.app import GaugeRow, StripChart
    from yjfl.gui.gauges import BG, pt

    COLORS = {"default": "#68b4ff", "modified": "#ff8a3d"}
    TITLES = {"default": "DEFAULT AIRCRAFT",
              "modified": f"PITCH DAMPING  Cm_q × {factor:g}"}

    root = QWidget()
    root.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen, True)
    root.setStyleSheet(f"background: rgb({BG.red()},{BG.green()},{BG.blue()});")
    col = QVBoxLayout(root)
    col.setContentsMargins(24, 18, 24, 18)
    col.setSpacing(14)

    panels = {}
    qmin = min(min(o.q_dps for _, _, o in fr) for fr in runs.values())
    qmax = max(max(o.q_dps for _, _, o in fr) for fr in runs.values())
    yr = (np.floor(qmin / 5) * 5 - 2, np.ceil(qmax / 5) * 5 + 2)
    for name in ("default", "modified"):
        title = QLabel(TITLES[name])
        title.setFont(QFont("Segoe UI", pt(9), QFont.Weight.DemiBold))
        title.setStyleSheet(f"color: {COLORS[name]};")
        col.addWidget(title)
        row = QHBoxLayout()
        row.setSpacing(18)
        gauges = GaugeRow()
        gauges.setFixedWidth(1150)
        chart = StripChart("pitch rate q [deg/s]", ["q", "stick ×50"], y_range=yr)
        chart.setXRange(-T_PRE, T_POST, padding=0)
        chart.curves["q"].setPen(pg.mkPen(COLORS[name], width=3.5))
        chart.curves["stick ×50"].setPen(pg.mkPen("#8a93a3", width=2,
                                                  style=Qt.PenStyle.DashLine))
        row.addWidget(gauges)
        row.addWidget(chart, 1)
        col.addLayout(row)
        panels[name] = (gauges, chart)

    root.resize(2100, 760)
    root.show()
    app.processEvents()

    n = min(len(v) for v in runs.values())
    hold = int(1.5 * FPS)
    for i in range(n + hold):
        j = min(i, n - 1)
        for name, (gauges, chart) in panels.items():
            fr = runs[name]
            gauges.refresh(fr[j][2])
            tau = np.array([f[0] for f in fr[: j + 1]])
            chart.curves["q"].setData(tau, [f[2].q_dps for f in fr[: j + 1]])
            chart.curves["stick ×50"].setData(tau, [50 * f[1] for f in fr[: j + 1]])
        app.processEvents()
        root.grab().save(str(outdir / f"f{i:04d}.png"))
    print("frames:", n + hold, flush=True)


if __name__ == "__main__":
    main()
