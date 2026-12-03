"""Close-up of the in-flight derivative edit, recorded from the real YJFL
Derivatives panel while the sim runs: Pause -> type 0.5 into Cm_q's x factor
-> Update params -> Resume.

The panel is driven through its own widgets (button clicks, key presses into
the spin box). Frames are the panel's top bar + Damping table, with the
panel's status line beneath, plus a drawn cursor, click ripples and a step
caption band. Output: PNG frames at FPS for ffmpeg.

Usage: python tools/media/derivative_edit.py <repo> <frames dir>
Needs Pillow (pip install pillow) in addition to requirements.txt.
Then: ffmpeg -framerate 24 -i <frames dir>/f%04d.png ... (see docs/media/README.md)
"""
import os
import sys
import time
import types
from pathlib import Path

FPS = 24


def main():
    repo, outdir = Path(sys.argv[1]), Path(sys.argv[2])
    outdir.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(repo))
    os.chdir(repo)

    import numpy as np
    from PIL import Image, ImageDraw, ImageFont
    import run_sim
    from yjfl import FlightModel, Params, PilotCommands, AutopilotConfig, AutoStopConfig
    from yjfl.replay import TRIM_THROTTLE

    # start from a settled trim so nothing alarming is on screen
    m = FlightModel(params=Params.load(), autopilot=AutopilotConfig(False, False),
                    autostop=AutoStopConfig(enabled=False))
    s, h = m.reset(), 1.0 / 200.0
    for k in range(int(120.0 / h)):
        s = m.step(k * h, s, h, PilotCommands(0, 0, 0, TRIM_THROTTLE))
    settled = s.copy()

    run_sim.replay.profile = lambda t: PilotCommands(0, 0, 0, TRIM_THROTTLE)
    args = types.SimpleNamespace(scripted=True, no_log=True, no_xplane=True,
                                 rate=None, no_autostop=True)
    model, source, logger, sender, loop = run_sim.build(cfg := run_sim.load_config(), args)
    model.initial_state = lambda: settled.copy()
    loop.state = settled.copy()

    from PyQt6.QtCore import QPoint, Qt
    from PyQt6.QtTest import QTest
    from PyQt6.QtWidgets import QApplication
    import yjfl.gui.app as gui
    from yjfl.gui.gauges import BG

    app = QApplication(sys.argv)
    win = gui.MainWindow(loop, joystick=source, logger=None, on_quit=lambda: None)
    win.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen, True)
    win.show()
    win.resize(2400, 1100)
    panel = win.params_panel
    win.right_tabs.setCurrentWidget(panel)
    damping = next(i for i, t in enumerate(panel.tables) if "aero.Cm_q" in t.keys)
    panel.tabs.setCurrentIndex(damping)
    tbl = panel.tables[damping]
    box = tbl._scales["aero.Cm_q"]
    loop.start()

    def settle(sec=0.35):
        end = time.perf_counter() + sec
        while time.perf_counter() < end:
            app.processEvents()
            time.sleep(0.01)

    settle(1.0)

    # --- geometry, in panel logical coords ---
    def center(w):
        p = w.mapTo(panel, QPoint(w.width() // 2, w.height() // 2))
        return np.array([p.x(), p.y()], float)

    last_row = len(tbl.keys) - 1
    rect = tbl.visualRect(tbl.model().index(last_row, 0))
    table_bottom = tbl.viewport().mapTo(panel, QPoint(0, rect.bottom())).y() + 10
    st = panel.status

    def shot():
        pm = panel.grab()
        dpr = pm.devicePixelRatio()
        img = Image.fromqpixmap(pm) if hasattr(Image, "fromqpixmap") else None
        if img is None:
            from PIL.ImageQt import fromqpixmap
            img = fromqpixmap(pm)
        img = img.convert("RGB")
        W = img.width
        top = img.crop((0, 0, W, int(table_bottom * dpr)))
        st_top = st.mapTo(panel, QPoint(0, 0)).y() - 6
        bot = img.crop((0, int(st_top * dpr), W, int((st_top + st.height() + 12) * dpr)))
        return top, bot, dpr

    # --- compositing ---
    font = ImageFont.truetype("C:/Windows/Fonts/seguisb.ttf", 46)
    small = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 34)
    bg = (BG.red(), BG.green(), BG.blue())
    ACCENT = (104, 180, 255)
    STEPS = ["Pause the flight", "Halve pitch damping", "Update params", "Resume flying"]
    frames = []
    state = {"cursor": None, "step": 0}

    def compose(base, cursor, ripple=None):
        frames.append((base, cursor, ripple, state["step"]))

    def render(base, cursor, ripple, step, slot):
        top, bot, dpr = base
        band = 110
        W = top.width
        H = top.height + slot + band
        out = Image.new("RGB", (W, H), bg)
        out.paste(top, (0, 0))
        out.paste(bot.crop((0, 0, W, min(bot.height, slot))), (0, top.height))
        d = ImageDraw.Draw(out, "RGBA")
        y0 = top.height + slot
        d.line((0, y0, W, y0), fill=(52, 58, 68), width=2)
        # step dots + caption
        x = 40
        for i in range(len(STEPS)):
            on = i == step
            col = ACCENT if on else (90, 98, 110)
            d.ellipse((x, y0 + 40, x + 30, y0 + 70), fill=col if on else None,
                      outline=col, width=3)
            d.text((x + 15, y0 + 55), str(i + 1), font=small,
                   fill=(22, 24, 28) if on else col, anchor="mm")
            x += 50
        d.text((x + 20, y0 + 55), STEPS[step], font=font,
               fill=(226, 230, 236), anchor="lm")
        if cursor is not None:
            cx, cy = cursor * dpr
            if ripple is not None:
                r = 18 + 60 * ripple
                a = int(200 * (1 - ripple))
                d.ellipse((cx - r, cy - r, cx + r, cy + r),
                          outline=ACCENT + (a,), width=6)
            s = 1.6
            arrow = [(0, 0), (0, 34), (9, 26), (15, 40), (21, 37), (15, 24), (27, 24)]
            pts = [(cx + px * s, cy + py * s) for px, py in arrow]
            d.polygon(pts, fill=(255, 255, 255), outline=(10, 10, 10))
        return out

    def hold(sec, base):
        for _ in range(int(sec * FPS)):
            compose(base, state["cursor"])

    def move(to, sec, base):
        start = state["cursor"] if state["cursor"] is not None else to + np.array([180, 140])
        n = max(1, int(sec * FPS))
        for i in range(1, n + 1):
            u = i / n
            e = u * u * (3 - 2 * u)
            state["cursor"] = start + (to - start) * e
            compose(base, state["cursor"])

    def click(base, action, ripple_sec=0.3):
        n = int(ripple_sec * FPS)
        for i in range(n):
            compose(base, state["cursor"], ripple=i / n)
        action()
        settle()
        return shot()

    base = shot()
    # 1 - pause
    state["step"] = 0
    hold(0.6, base)
    move(center(panel.btn_pause), 0.6, base)
    base = click(base, lambda: panel.btn_pause.setChecked(True))
    hold(0.6, base)
    # 2 - type 0.5 into the x factor
    state["step"] = 1
    hold(0.4, base)
    move(center(box), 0.6, base)

    def focus_and_select():
        box.setFocus()
        box.lineEdit().selectAll()
    base = click(base, focus_and_select)
    hold(0.2, base)
    box.lineEdit().clear()
    settle(0.1)
    base = shot()
    for ch in "0.5":
        QTest.keyClicks(box.lineEdit(), ch)
        settle(0.1)
        base = shot()
        hold(0.18, base)
    QTest.keyClick(box.lineEdit(), Qt.Key.Key_Return)
    box.interpretText()
    settle()
    base = shot()
    hold(0.9, base)
    # 3 - update params
    state["step"] = 2
    move(center(panel.btn_apply), 0.6, base)
    base = click(base, panel.btn_apply.click)
    hold(1.2, base)
    # 4 - resume
    state["step"] = 3
    move(center(panel.btn_pause), 0.6, base)
    base = click(base, lambda: panel.btn_pause.setChecked(False))
    hold(1.3, base)

    print("applied Cm_q =", model.p.aero.Cm_q, flush=True)
    loop.stop("capture done")
    slot = max(f[0][1].height for f in frames)
    for i, (base, cursor, ripple, step) in enumerate(frames):
        render(base, cursor, ripple, step, slot).save(outdir / f"f{i:04d}.png")
    print("frames:", len(frames), "slot:", slot, flush=True)


if __name__ == "__main__":
    main()
