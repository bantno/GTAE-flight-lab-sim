"""One clip per flight-test mode, built from YJFL's own GUI widgets
(Instrument gauges + StripChart) and the sim's own responses. Each mode gets
its own accent color so the four read as distinct figures.

Usage: python tools/media/flight_modes.py <repo> <frames root>
Writes <frames root>/<mode>/f0000.png ... (see docs/media/README.md)
"""
import sys
from pathlib import Path

FPS = 30
HOLD_S = 1.5
W, H = 720, 540
VIDEO_S = {"short_period": 8.0, "phugoid": 15.0, "dutch_roll": 15.0, "roll_mode": 8.0}
ACCENT = {"short_period": "#68b4ff", "phugoid": "#5fd68a",
          "dutch_roll": "#ff8a3d", "roll_mode": "#c792ff"}
SECOND = "#aab2bf"


def main():
    repo, root_dir = Path(sys.argv[1]), Path(sys.argv[2])
    sdir = Path(__file__).resolve().parent
    sys.path.insert(0, str(repo))
    sys.path.insert(0, str(sdir))

    import numpy as np
    import pyqtgraph as pg
    from PyQt6.QtCore import Qt
    from PyQt6.QtGui import QFont
    from PyQt6.QtWidgets import QApplication, QHBoxLayout, QLabel, QVBoxLayout, QWidget
    from maneuvers import MANEUVERS, fly, series, fit_damped

    PRE = 1.0
    runs = {k: fly(k, pre=PRE) for k in MANEUVERS}
    sp = fit_damped(runs["short_period"][0], series(runs["short_period"][1], "q_dps"), 2.15, 7.0)
    ph = fit_damped(runs["phugoid"][0], series(runs["phugoid"][1], "U"), 4.0, 90.0)
    dr = fit_damped(runs["dutch_roll"][0], series(runs["dutch_roll"][1], "r_dps"), 2.0, 14.0)
    speed = {"phugoid": (PRE + MANEUVERS["phugoid"][1]) / VIDEO_S["phugoid"]}

    app = QApplication(sys.argv)
    from yjfl.gui.app import StripChart
    from yjfl.gui.gauges import (AirspeedIndicator, Altimeter, AttitudeIndicator,
                                 BG, ClimbIndicator, HeadingIndicator)

    SPECS = {
        "short_period": dict(
            sub=f"elevator doublet  ·  ζ {sp['zeta']:.2f}  ·  ωn {sp['wn']:.1f} rad/s",
            gauges=("adi", "vsi"), chart="pitch rate q [deg/s]",
            ch=(("q", "q_dps"),)),
        "phugoid": dict(
            sub=f"elevator pulse  ·  period {ph['period']:.0f} s  ·  {speed['phugoid']:.0f}× speed",
            gauges=("asi", "alt"), chart="airspeed [m/s]",
            ch=(("U", "U"),)),
        "dutch_roll": dict(
            sub=f"rudder doublet  ·  period {dr['period']:.1f} s  ·  ζ {dr['zeta']:.2f}",
            gauges=("hdg", "adi"), chart="yaw rate r [deg/s],  sideslip β [deg]",
            ch=(("r", "r_dps"), ("β", "beta_deg"))),
        "roll_mode": dict(
            sub="aileron pulse",
            gauges=("adi", "hdg"), chart="roll rate p [deg/s],  bank φ [deg]",
            ch=(("p", "p_dps"), ("φ", "phi_deg"))),
    }
    MAKE = {"adi": AttitudeIndicator, "asi": AirspeedIndicator, "alt": Altimeter,
            "hdg": HeadingIndicator, "vsi": ClimbIndicator}

    def set_gauge(g, kind, o):
        if kind == "adi":
            g.pitch, g.roll = o.theta_deg, o.phi_deg
        elif kind == "asi":
            g.value = o.U
        elif kind == "alt":
            g.alt_ft, g.alt_m = o.alt_ft, o.alt_m
        elif kind == "hdg":
            g.heading = o.psi_deg
        elif kind == "vsi":
            g.rate = o.hdot_ft_min
        g.update()

    def px_font(px, weight=QFont.Weight.Normal):
        f = QFont("Segoe UI")
        f.setPixelSize(px)
        f.setWeight(weight)
        return f

    for name, spec in SPECS.items():
        acc = ACCENT[name]
        outdir = root_dir / name
        outdir.mkdir(parents=True, exist_ok=True)

        win = QWidget()
        win.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen, True)
        win.setStyleSheet(f"background: rgb({BG.red()},{BG.green()},{BG.blue()});")
        col = QVBoxLayout(win)
        col.setContentsMargins(18, 12, 18, 12)
        col.setSpacing(4)

        title = QLabel(MANEUVERS[name][0].upper())
        title.setFont(px_font(32, QFont.Weight.DemiBold))
        title.setStyleSheet(f"color: {acc}; letter-spacing: 2px;")
        sub = QLabel(spec["sub"])
        sub.setFont(px_font(22))
        sub.setStyleSheet("color: #9aa2ae;")
        bar = QWidget()
        bar.setFixedHeight(4)
        bar.setStyleSheet(f"background: {acc}; border-radius: 2px;")
        col.addWidget(title)
        col.addWidget(sub)
        col.addSpacing(6)
        col.addWidget(bar)
        col.addSpacing(10)

        row = QHBoxLayout()
        row.setSpacing(14)
        gcol = QVBoxLayout()
        gcol.setSpacing(6)
        gauges = []
        for kind in spec["gauges"]:
            g = MAKE[kind]()
            g.setFixedSize(196, 196)
            gcol.addWidget(g)
            gauges.append((kind, g))
        row.addLayout(gcol)

        tau, outs = runs[name]
        ys = [series(outs, a) for _, a in spec["ch"]]
        lo = min(y.min() for y in ys)
        hi = max(y.max() for y in ys)
        pad = 0.12 * (hi - lo)
        chart = StripChart(spec["chart"], [c for c, _ in spec["ch"]], y_range=(lo - pad, hi + 2.6 * pad))
        chart.setTitle(spec["chart"], color="#c3c9d4", size="18px")
        chart.setXRange(tau[0], tau[-1], padding=0)
        if name == "dutch_roll":
            chart.getAxis("bottom").setTickSpacing(2, 1)
        for ax in ("left", "bottom"):
            chart.getAxis(ax).setStyle(tickFont=px_font(18))
            chart.getAxis(ax).setTextPen("#9aa2ae")
        colors = (acc, SECOND)
        for (c, _), color in zip(spec["ch"], colors):
            chart.curves[c].setPen(pg.mkPen(color, width=5 if color == acc else 3.5))
        row.addWidget(chart, 1)
        col.addLayout(row, 1)

        win.setScreen(app.primaryScreen())
        win.move(0, 0)
        win.resize(W, H)
        win.show()
        app.processEvents()

        n = int(VIDEO_S[name] * FPS)
        for i in range(n + int(HOLD_S * FPS)):
            wall = min(i, n) / FPS
            sim_t = tau[0] + wall * speed.get(name, 1.0)
            j = int(np.searchsorted(tau, sim_t, side="right")) - 1
            j = max(0, min(j, len(tau) - 1))
            o = outs[j]
            for kind, g in gauges:
                set_gauge(g, kind, o)
            step = max(1, (j + 1) // 600)
            for (c, _), y in zip(spec["ch"], ys):
                chart.curves[c].setData(tau[: j + 1: step], y[: j + 1: step])
            app.processEvents()
            img = win.grab()
            img.save(str(outdir / f"f{i:04d}.png"))
        print(name, "frames", n + int(HOLD_S * FPS), "size", img.width(), img.height(), flush=True)
        win.close()
        win.deleteLater()


if __name__ == "__main__":
    main()
