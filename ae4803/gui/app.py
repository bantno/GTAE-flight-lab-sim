"""Main window: cockpit gauges, numeric readouts, strip charts, controls.

The strip charts mirror the Simulink 'Analysis Pane' (SID 653): two dashboard
scopes with a 60 s span, one at +/-30 (attitude and flow angles) and one at
+/-1 (pilot commands), plus the two slider switches that toggle the autopilots.
Three further charts are added because they are what students actually want to
see: airspeed, altitude and body rates.

The GUI never touches the integrator. It reads an immutable Outputs snapshot
published by the physics thread, on a QTimer at a modest rate, so rendering
cannot stall the sim.
"""
from __future__ import annotations

import collections
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PyQt6.QtCore import QSize, Qt, QTimer
from PyQt6.QtGui import QFont, QFontMetricsF, QKeySequence, QShortcut
from PyQt6.QtWidgets import (QApplication, QCheckBox, QFrame, QGridLayout,
                             QGroupBox, QHBoxLayout, QLabel, QMainWindow,
                             QPushButton, QScrollArea, QSizePolicy, QStyle,
                             QTabWidget, QVBoxLayout, QWidget)

from .gauges import (AirspeedIndicator, Altimeter, AttitudeIndicator,
                     ClimbIndicator, HeadingIndicator, ACCENT, AMBER, BG,
                     DIM, FG, GREEN, RED, UI_SCALE, pt)

pg.setConfigOption("background", (22, 24, 28))
pg.setConfigOption("foreground", (170, 176, 186))
# Antialiased curves cost a lot of CPU in the GUI thread for no real benefit
# on strip charts, and that CPU is held against the physics thread by the GIL.
pg.setConfigOption("antialias", False)

TIME_SPAN = 60.0          # Dashboard Scope TimeSpan

#: Gauges and numeric readouts are cheap: repaint them often.
GAUGE_RATE_HZ = 25.0
#: Strip charts are expensive - every repaint runs Python in the GUI thread and
#: therefore holds the GIL against the physics thread. Updating them at 10 Hz
#: and downsampling to CHART_POINTS keeps the physics loop's worst-case
#: lateness roughly an order of magnitude lower, with no visible loss.
CHART_RATE_HZ = 10.0
CHART_POINTS = 600

CURVE_COLORS = ["#68b4ff", "#49c17e", "#e8a33c", "#d9534f", "#b57ae0", "#4ec9c0"]


class Readout(QWidget):
    """Label + value, monospaced so digits do not jiggle."""

    def __init__(self, label: str, unit: str = "", width: int = 9, parent=None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 3, 8, 3)
        lay.setSpacing(6)
        self.name = QLabel(label)
        self.name.setStyleSheet(f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});")
        self.name.setFont(QFont("Segoe UI", pt(9)))
        self.value = QLabel("-")
        self.value.setFont(QFont("Consolas", pt(11), QFont.Weight.Bold))
        self.value.setStyleSheet(f"color: rgb({FG.red()},{FG.green()},{FG.blue()});")
        self.value.setAlignment(Qt.AlignmentFlag.AlignRight
                                | Qt.AlignmentFlag.AlignVCenter)
        # Measured from the actual font, not a per-character guess: at 24 pt
        # the old `width * 7.5 * UI_SCALE` came up short and the longitude
        # readout lost its MINUS SIGN off the left edge - a clipped sign is a
        # wrong number, not an ugly one.
        _fm = QFontMetricsF(self.value.font())
        self.value.setMinimumWidth(
            int(_fm.horizontalAdvance("-" + "0" * width)) + 6)
        self.unit = QLabel(unit)
        self.unit.setFont(QFont("Segoe UI", pt(8)))
        self.unit.setStyleSheet(f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});")
        self.unit.setMinimumWidth(int(32 * UI_SCALE))
        lay.addWidget(self.name)
        lay.addStretch(1)
        lay.addWidget(self.value)
        lay.addWidget(self.unit)

    def set(self, text: str, color=None) -> None:
        self.value.setText(text)
        c = color or FG
        self.value.setStyleSheet(f"color: rgb({c.red()},{c.green()},{c.blue()});")


class StripChart(pg.PlotWidget):
    #: Charts are read from across a desk while flying, so everything here is
    #: a size up from Qt's defaults: bigger title, bigger tick labels, thicker
    #: traces, and a floor tall enough that five of them still have room to
    #: show a shape rather than a smear.
    TITLE_PT = f"{pt(9)}pt"
    LEGEND_PT = f"{pt(7)}pt"
    TICK_PT = pt(7)
    MIN_HEIGHT = int(120 * UI_SCALE)
    #: Gap pyqtgraph leaves between legend entries, and the width of the
    #: colour sample it draws before each label. Needed as numbers, not just
    #: as style, because _fit_legend has to predict how wide a row will be.
    LEGEND_HSPACE = 18
    LEGEND_SAMPLE = 26
    #: How far the legend is anchored in from the plot edge - the x of the
    #: offset= passed to addLegend. Budgeted at both ends so the last entry
    #: does not end up flush against the border.
    LEGEND_INSET = 6
    #: The legend is always ONE ROW, so when the labels will not fit at the
    #: standard size the font gives way instead of the layout. This is the one
    #: place in the interface allowed below gauges.MIN_PT: a legend is read
    #: once to learn which colour is which, not continuously like a readout,
    #: and a single row of small text beats a wrapped row of large text.
    #: Deliberately not unbounded - past this the label stops being legible
    #: at all, and _fit_legend accepts a slightly wide row instead.
    LEGEND_MIN_PT = 11

    def __init__(self, title: str, channels: list[str], y_range=None, parent=None):
        super().__init__(parent)
        self.setTitle(title, color="#c3c9d4", size=self.TITLE_PT)
        self.showGrid(x=True, y=True, alpha=0.22)
        self.setMouseEnabled(x=False, y=False)
        self.setMenuEnabled(False)
        self.setXRange(-TIME_SPAN, 0.0, padding=0)
        if y_range is not None:
            self.setYRange(*y_range, padding=0)
            self._autoscale = False
        else:
            self._autoscale = True
        # The legend is an overlay inside the plot, so it runs off any edge it
        # outgrows - and with five charts sharing the height it does. A single
        # column was as tall as it had entries and dropped beta (attitude) and
        # throttle (commands) off the bottom. One row is what reads best, so
        # the row is fixed and _fit_legend shrinks the FONT to make the labels
        # fit it, re-measuring on every resize.
        self._channels = tuple(channels)
        self._legend_pt = 0
        self._legend_cols = 0
        self._legend_avail = -1
        self._legend = self.addLegend(offset=(6, 4),
                                      labelTextSize=self.LEGEND_PT,
                                      horSpacing=self.LEGEND_HSPACE)
        tick_font = QFont("Segoe UI", self.TICK_PT)
        for side in ("left", "bottom"):
            ax = self.getAxis(side)
            ax.setStyle(tickFont=tick_font, tickTextOffset=6)
            ax.setTextPen("#aab0ba")
        self.getAxis("left").setWidth(int(44 * UI_SCALE))
        self.curves = {}
        for i, ch in enumerate(channels):
            self.curves[ch] = self.plot(
                pen=pg.mkPen(CURVE_COLORS[i % len(CURVE_COLORS)], width=2.0), name=ch)
        self.setMinimumHeight(self.MIN_HEIGHT)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._fit_legend()

    def _fit_legend(self) -> None:
        """Keep the legend on ONE ROW, shrinking the font until it fits.

        Widest-label arithmetic rather than per-label packing: pyqtgraph's
        legend columns are uniform, so a row of n entries is `n * widest`, not
        the sum of the individual labels. 'stick_long' is what decides the
        commands chart, and sizing off the average would overflow it.

        The largest size that fits wins, so a wide window gets the full
        LEGEND_PT back - this shrinks only where it has to.
        """
        # getattr, not a plain attribute read: pyqtgraph's setCentralWidget
        # calls resizeEvent from inside PlotWidget.__init__, before our
        # __init__ has run, and PlotWidget.__getattr__ turns the missing name
        # into an AttributeError rather than returning None.
        legend = getattr(self, "_legend", None)
        if legend is None:
            return
        vb = self.getPlotItem().getViewBox()
        avail = int(vb.width())
        n = len(self._channels)
        if avail <= 0 or not n:                               # pragma: no cover
            return
        if n != self._legend_cols:
            self._legend_cols = n
            legend.setColumnCount(n)                 # the single row
        # Nothing to redo if the width has not moved - this runs on every
        # resize step while the window is being dragged.
        if avail == self._legend_avail:
            return
        self._legend_avail = avail

        # Measure the real legend rather than predicting it. Estimating the
        # row as n * (widest label + sample + spacing) looked reasonable and
        # was wrong: pyqtgraph's per-entry overhead is about 70 px, not the
        # 44 that the sample and spacing account for, so the estimate picked
        # 15 pt for the commands chart and still overflowed by 84 px. Asking
        # the laid-out item how wide it actually is has no such model to be
        # wrong about.
        # The legend is anchored 6 px in from the left, so a row exactly as
        # wide as the plot overhangs the right edge by that much - 'throttle'
        # sat flush against the border. Budget for the inset at both ends.
        budget = avail - 2 * self.LEGEND_INSET
        size = self.LEGEND_MIN_PT
        for trial in range(pt(7), self.LEGEND_MIN_PT - 1, -1):
            self._apply_legend_size(legend, trial)
            if legend.boundingRect().width() <= budget:
                size = trial
                break
        if size != trial:
            self._apply_legend_size(legend, size)
        self._legend_pt = size

    @staticmethod
    def _apply_legend_size(legend, size: int) -> None:
        """Re-render the legend labels at `size`, then re-measure the legend.

        LegendItem.setLabelTextSize is not enough on its own, and silently so:
        it stores the attribute and calls update(), which is a repaint, but
        never updateSize() - so the item's geometry, and boundingRect with it,
        keeps the width it was first laid out at. Measured on pyqtgraph 0.14,
        the commands legend reported 623 px at every size from 20 pt to 11 pt,
        which made a measure-and-shrink loop run all the way to the floor and
        still overflow.

        Re-setting each label's TEXT is what makes LabelItem re-render at the
        new size; setAttr alone does not. updateSize then recomputes the row
        from the new item widths. Same four labels, same call order: 623 px at
        20 pt, 539 at 16, 488 at 13, 460 at 11.
        """
        legend.opts["labelTextSize"] = f"{size}pt"
        for _, label in legend.items:
            label.setAttr("size", f"{size}pt")
            label.setText(label.text)
        legend.updateSize()

    def update_data(self, t: np.ndarray, data: dict[str, np.ndarray]) -> None:
        if len(t) == 0:
            return
        # Downsample before handing points to pyqtgraph; drawing thousands of
        # vertices per curve is what makes the GUI thread hold the GIL.
        step = max(1, len(t) // CHART_POINTS)
        rel = t[::step] - t[-1]
        for ch, curve in self.curves.items():
            y = data.get(ch)
            if y is not None and len(y) == len(t):
                curve.setData(rel, y[::step])


class ChartColumn(QScrollArea):
    """The strip charts, sized so they all fit vertically without scrolling.

    StripChart.MIN_HEIGHT is a fixed floor, and five of them at 264 px wanted
    1352 px against a 1181 px viewport - so the fifth chart (body rates) was
    permanently below the fold and you had to scroll to see it.

    A smaller fixed floor would only be right at one window size. Instead the
    floor is recomputed from the viewport on every resize, so the charts
    divide whatever height there is: taller window, taller charts. Scrolling
    is kept, but only as the fallback below ABS_MIN - at some point dividing
    the space further stops being a chart and becomes a smear, and scrolling
    a readable chart beats showing five unreadable ones.
    """

    #: The point below which a chart stops being worth drawing. Title and
    #: bottom axis cost ~70 px of chrome between them at this font, so this
    #: leaves roughly that much again for the trace itself.
    ABS_MIN = int(70 * UI_SCALE)

    def __init__(self, charts: tuple, spacing: int = 8, parent=None):
        super().__init__(parent)
        self._charts = charts
        self._spacing = spacing
        inner = QWidget()
        lay = QVBoxLayout(inner)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(spacing)
        for c in charts:
            lay.addWidget(c)
        self.setWidget(inner)
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self._refit()

    def _refit(self) -> None:
        n = len(self._charts)
        if not n:                                             # pragma: no cover
            return
        share = (self.viewport().height() - self._spacing * (n - 1)) // n
        share = max(self.ABS_MIN, share)
        for c in self._charts:
            # Only on a real change. Setting it unconditionally re-triggers the
            # layout on every resize step while the window is being dragged.
            if c.minimumHeight() != share:
                c.setMinimumHeight(share)


class GaugeRow(QWidget):
    """The five instruments in a single row.

    One row rather than a 3x2 block so the strip can sit over the X-Plane
    window like a real panel. Each Instrument draws square and centered
    (side = min(w, h)), so the row stays correct at any width - it just gets
    shorter, and 150 px is the floor each gauge enforces for itself.
    """

    def __init__(self, parent=None):
        super().__init__(parent)
        self._min_side = self.DOCKED_MIN_SIDE
        self.setSizePolicy(QSizePolicy.Policy.Expanding,
                           QSizePolicy.Policy.Fixed)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)
        self.asi = AirspeedIndicator()
        self.adi = AttitudeIndicator()
        self.alt = Altimeter()
        self.hdg = HeadingIndicator()
        self.vsi = ClimbIndicator()
        for g in self.gauges:
            g.setSizePolicy(QSizePolicy.Policy.Expanding,
                            QSizePolicy.Policy.Expanding)
            lay.addWidget(g, 1)
        # Apply our floor to the children too - each Instrument sets its own
        # 150 px minimum, which would otherwise win.
        self.set_min_side(self._min_side)

    #: Layout spacing between the five dials, total.
    _GAPS = 6 * 4
    #: Smallest dial the row will ask for. Docked this is the Instrument class
    #: default; floated it is relaxed, because over the X-Plane view a small
    #: unobtrusive strip is often what you want and every dial scales its ticks
    #: and captions off the radius anyway (with a 7 pt font floor).
    #: 120, not the Instrument class's own 150: five of those put a 774 px
    #: floor under the left column and so under the whole window, which is
    #: more than a 1366-wide laptop can show. The dials read fine smaller -
    #: floated they go to 92.
    DOCKED_MIN_SIDE = 120
    FLOATING_MIN_SIDE = 92

    @property
    def gauges(self) -> tuple:
        return (self.asi, self.adi, self.alt, self.hdg, self.vsi)

    # Each Instrument draws at side = min(w, h) and centers itself, so a row
    # taller than one gauge is wide is just dead space - 320 px of it at the
    # default window size, stolen from the readouts and charts below. So the
    # row asks for exactly the height its width implies.
    #
    # This is sizeHint rather than heightForWidth because the dock widget
    # between this row and the column layout does not propagate
    # heightForWidth, and the row collapses to zero height when it tries.
    # resizeEvent calls updateGeometry() so the layout re-asks after a width
    # change; that converges in one pass, since the answer depends only on the
    # width and the width does not depend on the answer.
    def _side(self) -> int:
        w = self.width() or (180 * 5 + self._GAPS)
        return max(self._min_side, int((w - self._GAPS) / 5.0))

    def sizeHint(self) -> QSize:
        return QSize(self._side() * 5 + self._GAPS, self._side())

    def minimumSizeHint(self) -> QSize:
        return QSize(self._min_side * 5 + self._GAPS, self._min_side)

    def set_min_side(self, n: int) -> None:
        """Change the floor on dial size (see DOCKED/FLOATING_MIN_SIDE)."""
        self._min_side = int(n)
        for g in self.gauges:
            g.setMinimumSize(self._min_side, self._min_side)
        self.updateGeometry()

    def height_for_width(self, w: int) -> int:
        """Height this row wants at width `w` - the dial diameter."""
        return max(self._min_side, int((w - self._GAPS) / 5.0))

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        if ev.oldSize().width() != self.width():
            self.updateGeometry()

    def refresh(self, o) -> None:
        self.asi.value = o.U
        self.adi.pitch, self.adi.roll = o.theta_deg, o.phi_deg
        self.alt.alt_ft, self.alt.alt_m = o.alt_ft, o.alt_m
        self.hdg.heading = o.psi_deg
        self.vsi.rate = o.hdot_ft_min
        for g in self.gauges:
            g.update()


class GaugeOverlay(QWidget):
    """Frameless, always-on-top window holding the gauge row.

    For flying with X-Plane on the same screen: pop the gauges out, drag the
    strip over the bottom of the X-Plane view, and the panel reads our model's
    numbers rather than whatever X-Plane managed to derive.

    Frameless means no title bar to drag, so the whole widget is the handle.
    Esc, or closing it, docks the gauges back in the main window.
    """

    #: Semi-transparent so the scenery still shows through behind the dials.
    OPACITY = 0.92
    #: Width of the border band that resizes instead of moving. Also the
    #: layout margin, so the band is the window's own territory rather than
    #: part of a gauge.
    EDGE = 8
    #: Fixed so the chrome is a constant. The hint's natural height changes
    #: with its text, which the strip shortens as it narrows - letting that
    #: feed into the layout maths made the dials a few pixels wrong at some
    #: widths and right at others.
    HINT_H = 13
    SPACING = 2

    def __init__(self, on_close, parent=None):
        super().__init__(parent, Qt.WindowType.Window
                         | Qt.WindowType.FramelessWindowHint
                         | Qt.WindowType.WindowStaysOnTopHint)
        self._on_close = on_close
        self._row: QWidget | None = None
        self._drag_from = None
        self._zone = ""
        self._press_geom = None
        self._press_global = None
        self.setWindowTitle("AE4803 gauges")
        self.setWindowOpacity(self.OPACITY)
        self.setStyleSheet(
            f"background: rgb({BG.red()},{BG.green()},{BG.blue()});")
        # Needed for the hover cursor to change over the resize band without a
        # button held down.
        self.setMouseTracking(True)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(self.EDGE, self.EDGE, self.EDGE, 2)
        lay.setSpacing(self.SPACING)
        self.hint = QLabel()
        self.hint.setFixedHeight(self.HINT_H)
        self.hint.setFont(QFont("Segoe UI", pt(7)))
        self.hint.setStyleSheet(
            f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});")
        self.hint.setAlignment(Qt.AlignmentFlag.AlignRight)
        # Ignored, or the hint's own text width becomes the window's minimum
        # width - the full string is ~600 px at 7 pt, which stopped the strip
        # shrinking anywhere near the size the dials can actually manage.
        self.hint.setSizePolicy(QSizePolicy.Policy.Ignored,
                                QSizePolicy.Policy.Preferred)
        self._body = QVBoxLayout()
        lay.addLayout(self._body, 1)
        lay.addWidget(self.hint)

    def hold(self, row) -> None:
        self._row = row
        row.set_min_side(row.FLOATING_MIN_SIDE)
        # Docked, the row reports a Fixed height so it cannot steal space from
        # the readouts. Floated, that same Fixed height makes the row dictate
        # the window's height from whatever width it happened to have a moment
        # ago - which is the docked width right after a pop-out, forcing the
        # window far taller than asked. Here the window height is computed
        # (height_for_width), so let the row simply fill whatever it is given.
        row.setSizePolicy(QSizePolicy.Policy.Expanding,
                          QSizePolicy.Policy.Expanding)
        self._body.addWidget(row)
        # Children would otherwise swallow hover moves and the cursor would
        # never change over the band.
        for w in row.gauges:
            w.setMouseTracking(True)
        row.setMouseTracking(True)

    def release(self):
        """Hand the row back, restoring its docked floor and size policy."""
        row = self._row
        if row is not None:
            row.set_min_side(row.DOCKED_MIN_SIDE)
            row.setSizePolicy(QSizePolicy.Policy.Expanding,
                              QSizePolicy.Policy.Fixed)
        self._row = None
        return row

    # --- aspect -----------------------------------------------------------
    def _chrome(self) -> tuple[int, int]:
        """Space the window needs beyond the row: margins and the hint line.

        Derived from the layout, NOT from (window size - row size). The row has
        a fixed height, so if the window is ever a few pixels too tall that
        slack shows up as "chrome", which makes the next height-for-width a few
        pixels taller again - the strip grew about 30 px per resize session
        before this was computed honestly.
        """
        # Constant, and deliberately NOT measured from current sizes: deriving
        # it from (window - row) fed any momentary slack back into the next
        # height-for-width, and the strip grew ~30 px every time it was
        # resized. The row fills the body (see hold), so the chrome is just the
        # margins, the spacing, and the hint line.
        # The LAYOUT's margins, not the widget's - they are separate, and the
        # widget's are zero here, which is how this came out 10 px short.
        lay = self.layout()
        m = lay.contentsMargins() if lay is not None else self.contentsMargins()
        return (m.left() + m.right(),
                m.top() + m.bottom() + self.SPACING + self.HINT_H)

    def height_for_width(self, w: int) -> int:
        """Window height that makes the strip exactly one dial tall.

        The dials draw at side = min(w, h), so a window of any other height is
        letterboxed - dead background above and below. Locking the aspect on
        resize means the strip can only ever be the right shape.
        """
        if self._row is None:
            return max(120, int(w / 5.0))
        cw, ch = self._chrome()
        return self._row.height_for_width(max(1, w - cw)) + ch

    def min_width(self) -> int:
        row_min = (self._row.FLOATING_MIN_SIDE * 5 + self._row._GAPS
                   if self._row is not None else 500)
        # Take the layout's word for it as well: if some child insists on more
        # room, Qt will enforce that minimum whatever we compute here, and a
        # set_strip_width that silently lands somewhere else is a bug.
        lay = self.layout()
        floor = lay.minimumSize().width() if lay is not None else 0
        return max(row_min + self._chrome()[0], floor)

    def set_strip_width(self, w: int) -> None:
        w = max(self.min_width(), int(w))
        h = self.height_for_width(w)
        if self._row is not None:
            # Let the row adopt the new width BEFORE resizing the window. Its
            # vertical policy is Fixed, so the layout takes its height from the
            # sizeHint it reports for whatever width it has right now - and
            # straight after a pop-out that is still the wider docked width,
            # which would force the window taller than asked for.
            cw, ch = self._chrome()
            self._row.resize(max(1, w - cw), max(1, h - ch))
            self._row.updateGeometry()
        self.resize(w, h)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        # Shorten the hint rather than let it clip when the strip is small.
        w = self.width()
        self.hint.setText(
            "drag to move  ·  edges to resize  ·  wheel to scale  ·  Esc to dock"
            if w >= 760 else
            "drag · wheel to scale · Esc" if w >= 430 else "")

    # --- move and resize, since there is no title bar or frame ------------
    def _zone_at(self, pos) -> str:
        x, y, w, h, m = pos.x(), pos.y(), self.width(), self.height(), self.EDGE
        z = ""
        if y <= m:
            z += "t"
        elif y >= h - m:
            z += "b"
        if x <= m:
            z += "l"
        elif x >= w - m:
            z += "r"
        return z

    _CURSORS = {
        "l": Qt.CursorShape.SizeHorCursor, "r": Qt.CursorShape.SizeHorCursor,
        "t": Qt.CursorShape.SizeVerCursor, "b": Qt.CursorShape.SizeVerCursor,
        "tl": Qt.CursorShape.SizeFDiagCursor, "br": Qt.CursorShape.SizeFDiagCursor,
        "tr": Qt.CursorShape.SizeBDiagCursor, "bl": Qt.CursorShape.SizeBDiagCursor,
    }

    def mousePressEvent(self, ev):
        if ev.button() != Qt.MouseButton.LeftButton:
            return
        self._zone = self._zone_at(ev.position().toPoint())
        self._press_geom = self.geometry()
        self._press_global = ev.globalPosition().toPoint()
        if not self._zone:
            self._drag_from = (self._press_global
                               - self.frameGeometry().topLeft())
        ev.accept()

    def mouseMoveEvent(self, ev):
        if not (ev.buttons() & Qt.MouseButton.LeftButton):
            self.setCursor(self._CURSORS.get(self._zone_at(ev.position().toPoint()),
                                             Qt.CursorShape.ArrowCursor))
            return
        if self._zone:
            self._resize_to(ev.globalPosition().toPoint())
        elif self._drag_from is not None:
            self.move(ev.globalPosition().toPoint() - self._drag_from)
        ev.accept()

    def _resize_to(self, g) -> None:
        start, z = self._press_geom, self._zone
        dx = g.x() - self._press_global.x()
        dy = g.y() - self._press_global.y()

        if "r" in z:
            width = start.width() + dx
        elif "l" in z:
            width = start.width() - dx
        else:
            # A pure top/bottom drag still scales the strip: height is not
            # independent, so turn the vertical movement into a width.
            dh = dy if "b" in z else -dy
            width = start.width() + dh * 5

        width = max(self.min_width(), width)
        height = self.height_for_width(width)
        # Anchor the edge the user is NOT dragging, so the strip grows away
        # from the hand rather than sliding under it.
        x = start.right() - width + 1 if "l" in z else start.x()
        y = start.bottom() - height + 1 if "t" in z else start.y()
        self.setGeometry(x, y, width, height)

    def mouseReleaseEvent(self, ev):
        self._drag_from = None
        self._zone = ""

    def wheelEvent(self, ev):
        step = 1.1 if ev.angleDelta().y() > 0 else 1 / 1.1
        self.set_strip_width(self.width() * step)
        ev.accept()

    def keyPressEvent(self, ev):
        if ev.key() == Qt.Key.Key_Escape:
            self.close()
        elif ev.key() in (Qt.Key.Key_Plus, Qt.Key.Key_Equal):
            self.set_strip_width(self.width() * 1.1)
        elif ev.key() == Qt.Key.Key_Minus:
            self.set_strip_width(self.width() / 1.1)
        else:
            super().keyPressEvent(ev)

    def closeEvent(self, ev):
        # Dock rather than destroy, or the gauges vanish with the window.
        self._on_close()
        super().closeEvent(ev)


class MainWindow(QMainWindow):
    def __init__(self, loop, joystick=None, xplane=None, logger=None,
                 on_quit=None, parent=None):
        super().__init__(parent)
        self.loop = loop
        self.joystick = joystick
        self.xplane = xplane
        self.logger = logger
        self.on_quit = on_quit

        self.setWindowTitle("AE4803 Flight Simulator - Python")
        # Roomy by default: five strip charts and a 7-column
        # derivative table both want width, and the previous
        # 1480x900 left them cramped.
        #
        # Clamped to the work area, and to the FRAME rather than the client
        # area - a maximized-size client plus the title bar is taller than the
        # screen, which is how the window used to end up with its bottom edge
        # under the taskbar. The clamp is also the only honest signal when the
        # layout's own minimum will not fit: resize() cannot shrink a window
        # below minimumSizeHint, so without the check below a layout that
        # outgrows the screen does so silently (this window asked for 1000 px
        # and was being forced to 1462 by its minimum).
        self.resize(self._fit_to_screen(1680, 1000))

        # Measured, not guessed: how tall a group-box title actually is at the
        # current font, so the box can leave room for it.
        _tm = QFontMetricsF(QFont("Segoe UI", pt(9)))
        self._title_h = int(_tm.height()) + 4
        self._title_pad = max(6, int(_tm.height() * 0.35))
        #: checkbox indicator side, kept in step with the label text
        #: checkbox indicator side. Deliberately well under the text
        #: height - at 0.8 of it the white squares were chunky enough
        #: to dominate the row.
        self._box = max(12, int(pt(9) * 0.7))
        self._ring = max(2, self._box // 6)

        self.setStyleSheet(
            f"QMainWindow, QWidget {{ background: rgb({BG.red()},{BG.green()},{BG.blue()}); }}"
            # The title sits in the box's TOP MARGIN, so that margin has to be
            # at least as tall as the title. It was a fixed 10 px, which was
            # fine at 9 pt and clipped the title against the border and the
            # first row once the text scaled up. Both the margin and the
            # content's top padding follow the font now.
            f"QGroupBox {{ color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});"
            f"  border: 1px solid #343a44; border-radius: 4px;"
            f"  margin-top: {self._title_h}px; padding-top: {self._title_pad}px;"
            f"  font-size: {pt(9)}pt; }}"
            f"QGroupBox::title {{ subcontrol-origin: margin;"
            f"  subcontrol-position: top left; left: 8px; padding: 0 6px; }}"
            f"QCheckBox, QPushButton {{ color: rgb({FG.red()},{FG.green()},{FG.blue()});"
            f"  font-size: {pt(9)}pt; }}"
            # White boxes: the default indicator is dark on a dark panel and
            # all but invisible. Styling ::indicator at all makes Qt stop
            # drawing the native tick, so the checked state needs its own
            # look - a white ring round an accent center, which also reads at
            # a glance from across the desk.
            # Same border WIDTH in both states, or the checked box is
            # physically bigger than the unchecked ones and the row jumps
            # as you tick it - Qt lays the CSS border outside the content.
            f"QCheckBox::indicator {{ width:{self._box}px; height:{self._box}px;"
            f"  border:{self._ring}px solid #ffffff; border-radius:3px;"
            f"  background:#ffffff; }}"
            f"QCheckBox::indicator:unchecked:hover {{ border-color:#cfe4ff;"
            f"  background:#cfe4ff; }}"
            f"QCheckBox::indicator:checked {{ background:#2f7fd0; }}"
            f"QCheckBox::indicator:checked:hover {{ background:#4596e4; }}"
            f"QCheckBox::indicator:disabled {{ background:#8c929b;"
            f"  border-color:#8c929b; }}"
            f"QPushButton {{ background:#2b303a; border:1px solid #434a56;"
            f"  border-radius:3px; padding:5px 12px; }}"
            f"QPushButton:hover {{ background:#353c48; }}"
            # Tab labels: white, and readable whether selected or not. Without
            # this they inherit the dark palette and the unselected tab is
            # effectively invisible against the background.
            f"QTabWidget::pane {{ border:1px solid #343a44; top:-1px; }}"
            f"QTabBar::tab {{ background:#2b303a; color:#ffffff;"
            f"  padding:6px 16px; margin-right:2px;"
            f"  border:1px solid #434a56; border-bottom:none;"
            f"  border-top-left-radius:3px; border-top-right-radius:3px;"
            f"  font-size:{pt(9)}pt; }}"
            f"QTabBar::tab:selected {{ background:#3d4756; color:#ffffff;"
            f"  border-color:#5a6578; }}"
            f"QTabBar::tab:!selected {{ color:#ffffff; }}"
            f"QTabBar::tab:hover {{ background:#353c48; }}"
        )

        # Pre-allocated ring buffers - no per-frame allocation, no fromiter().
        self._cap = int(TIME_SPAN * GAUGE_RATE_HZ) + 4
        self._keys = ("phi", "theta", "alpha", "beta", "psi",
                      "stick_lat", "stick_long", "pedal", "throttle",
                      "U", "alt_m", "p", "q", "r", "hdot")
        self._buf_t = np.zeros(self._cap)
        self._buf = {k: np.zeros(self._cap) for k in self._keys}
        self._head = 0          # next write index
        self._count = 0

        #: (text, ok) shown in the banner after a log dump; cleared on a timer
        self._log_msg: tuple[str, bool] = ("", True)

        self._build()
        self._warn_if_oversize()

        self._log_msg_timer = QTimer(self)
        self._log_msg_timer.setSingleShot(True)
        self._log_msg_timer.timeout.connect(
            lambda: setattr(self, "_log_msg", ("", True)))

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(int(1000.0 / GAUGE_RATE_HZ))

        self.chart_timer = QTimer(self)
        self.chart_timer.timeout.connect(self._refresh_charts)
        self.chart_timer.start(int(1000.0 / CHART_RATE_HZ))

    # --- geometry ----------------------------------------------------------
    def _frame_reserve(self) -> int:
        """Height the title bar and border take on top of the client area.

        Queried from the style rather than hard-coded: it is 31 px of title
        plus a 1 px border on Windows 11 at 100%, and more under display
        scaling or a different theme. Before show() there is no frame to
        measure, so the style metric is the only thing available.
        """
        st = self.style()
        return (st.pixelMetric(QStyle.PixelMetric.PM_TitleBarHeight)
                + 2 * st.pixelMetric(QStyle.PixelMetric.PM_DefaultFrameWidth)
                + 2)

    def _fit_to_screen(self, w: int, h: int) -> QSize:
        """`w` x `h`, shrunk to whatever the current screen can actually show."""
        scr = self.screen() or QApplication.primaryScreen()
        if scr is None:                                       # pragma: no cover
            return QSize(w, h)
        avail = scr.availableGeometry()
        return QSize(min(w, avail.width()),
                     min(h, avail.height() - self._frame_reserve()))

    def showEvent(self, ev):
        super().showEvent(ev)
        self._place_on_screen()

    def resizeEvent(self, ev):
        """Re-clamp the position whenever the size changes.

        Sizing the window correctly is not enough - Qt places it before the
        layout has settled. Measured here: show() left a 1159 px frame at
        y = 165, which fits; the layout then grew it to 1278 px and the bottom
        edge landed at 1442 on a work area ending at 1391, putting Stop & save
        and the trim row under the taskbar.

        Hooking the resize rather than guessing a settling delay is what makes
        this reliable: a deferred one-shot at show + 0 ms read the pre-settle
        1159 px, correctly concluded nothing needed moving, and then the growth
        happened after it had already run.
        """
        super().resizeEvent(ev)
        self._place_on_screen()

    def _place_on_screen(self) -> None:
        """Shift the frame just far enough to sit inside the work area.

        Minimal shift, not a recenter: the desktop may span several monitors
        (10320 px wide on the rig this was written for), and centering on that
        span would cut the window down the bezel between two of them.
        """
        # Reentrancy guard: move() does not resize, but moving across a
        # monitor boundary with different DPI makes Windows rescale the
        # window, which does - and that would call straight back in here.
        if getattr(self, "_placing", False):
            return
        scr = self.screen() or QApplication.primaryScreen()
        if scr is None:                                       # pragma: no cover
            return
        avail, fg = scr.availableGeometry(), self.frameGeometry()
        x = min(max(fg.x(), avail.x()),
                max(avail.x(), avail.right() - fg.width() + 1))
        y = min(max(fg.y(), avail.y()),
                max(avail.y(), avail.bottom() - fg.height() + 1))
        if (x, y) != (fg.x(), fg.y()):
            self._placing = True
            try:
                self.move(x, y)
            finally:
                self._placing = False

    def _warn_if_oversize(self) -> None:
        """Say so if the layout's own minimum cannot fit on this screen.

        resize() cannot shrink a window below minimumSizeHint, so an oversized
        layout does not fail - it just hangs off the bottom of the screen with
        the controls under the taskbar. Printing the numbers turns that into
        something findable: lower UI_SCALE / MIN_PT in gauges.py, or pop the
        gauge strip out to reclaim its row.
        """
        scr = self.screen() or QApplication.primaryScreen()
        if scr is None:                                       # pragma: no cover
            return
        avail = scr.availableGeometry()
        need = self.minimumSizeHint()
        budget = avail.height() - self._frame_reserve()
        if need.height() > budget or need.width() > avail.width():
            print(f"GUI: layout minimum is {need.width()}x{need.height()} px "
                  f"but this screen offers {avail.width()}x{budget} - the "
                  f"window will not fit. Lower UI_SCALE / MIN_PT in "
                  f"ae4803/gui/gauges.py.")

    # --- layout -----------------------------------------------------------
    def _build(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QHBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        # ---- left: gauges + readouts ----
        left = QVBoxLayout()
        left.setSpacing(8)

        # The gauges live in their own container so popping them out can empty
        # it without disturbing anything else in the column.
        self.gauge_row = GaugeRow()
        self.gauge_dock = QWidget()
        dock = QVBoxLayout(self.gauge_dock)
        dock.setContentsMargins(0, 0, 0, 0)
        dock.addWidget(self.gauge_row)
        self.gauge_placeholder = QLabel(
            "gauges are in the pop-out window - close it, or press Esc there, "
            "to dock them again")
        self.gauge_placeholder.setFont(QFont("Segoe UI", pt(9)))
        self.gauge_placeholder.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.gauge_placeholder.setStyleSheet(
            f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});"
            f"border:1px dashed #343a44; border-radius:4px; padding:18px;")
        self.gauge_placeholder.setVisible(False)
        dock.addWidget(self.gauge_placeholder)
        # Stretch 0: the row caps its own height (see GaugeRow.resizeEvent), so
        # the slack belongs to the readouts and charts below it.
        left.addWidget(self.gauge_dock, 0)
        self.overlay: GaugeOverlay | None = None
        #: last floated position and size, restored on the next pop-out
        self._overlay_geom = None

        status = QGroupBox("STATUS")
        sv = QVBoxLayout(status)
        sv.setSpacing(1)
        self.r_time = Readout("sim time", "s")
        self.r_rtf = Readout("real-time", "x")
        self.r_over = Readout("overruns", "")
        self.r_late = Readout("late p99", "us")
        self.r_state = Readout("state", "")
        for w in (self.r_time, self.r_rtf, self.r_over, self.r_late, self.r_state):
            sv.addWidget(w)
        sv.addStretch(1)
        status.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding)

        ro = QGroupBox("FLIGHT DATA")
        grid = QGridLayout(ro)
        grid.setSpacing(1)
        self.readouts: dict[str, Readout] = {}
        spec = [
            ("U", "airspeed", "m/s"), ("alpha", "alpha", "deg"), ("beta", "beta", "deg"),
            ("phi", "roll", "deg"), ("theta", "pitch", "deg"), ("psi", "heading", "deg"),
            ("p", "roll rate", "deg/s"), ("q", "pitch rate", "deg/s"), ("r", "yaw rate", "deg/s"),
            ("alt_m", "altitude", "m"), ("hdot", "climb", "ft/min"), ("rpm", "engine", "rpm"),
            ("elev", "elevator", "deg"), ("ail", "aileron", "deg"), ("rud", "rudder", "deg"),
            ("lat", "latitude", "deg"), ("lon", "longitude", "deg"), ("qbar", "q-bar", "Pa"),
        ]
        for i, (key, label, unit) in enumerate(spec):
            w = Readout(label, unit)
            self.readouts[key] = w
            grid.addWidget(w, i % 9, i // 9)
        # Two columns of nine, not three of six: at the larger font three
        # columns demanded 973 px, which pushed the window's minimum width to
        # 2054 - wider than a 1920x1080 screen. Nine rows also fill the column
        # the fixed-height gauge strip no longer uses.
        grid.setRowStretch(9, 1)

        # STATUS moved alongside FLIGHT DATA now that the gauges occupy a full
        # row of their own and no longer leave a spare grid cell for it.
        #
        # SIDE BY SIDE, not stacked. Stacked, these two are 14 rows of readout
        # in one column and wanted 766 px of the left column's 1446 - which put
        # the window's minimum height at 1462 px, taller than a 1440p screen's
        # 1392 px work area, so `self.resize(1680, 1000)` above was silently
        # overridden and the window would not fit at all. Side by side the pair
        # is max(9, 5) = 9 rows instead of 14 and costs ~250 px less height, at
        # the price of ~962 px of width - which the left column has, and height
        # is the scarce axis on every 16:9 screen.
        mid = QHBoxLayout()
        mid.setSpacing(8)
        mid.addWidget(ro)
        mid.addWidget(status)
        # Stretch 0 plus a spacer below: the gauge strip is a fixed height now,
        # so something in this column has to absorb the slack. Letting these
        # two boxes do it just draws a border around a lot of empty space, so
        # give it to the spacer instead and let them be their natural size.
        left.addLayout(mid, 0)
        left.addStretch(1)

        # ---- controls ----
        # Two rows, not one. Three checkboxes and five buttons side by side
        # need 1260 px, which by itself pushed the window's minimum width past
        # what a 1920x1080 screen can show. Stacking them halves that.
        ctrl = QGroupBox("CONTROLS")
        ctrl_rows = QVBoxLayout(ctrl)
        ctrl_rows.setSpacing(6)
        cl_top = QHBoxLayout()
        cl = QHBoxLayout()
        cl2 = QHBoxLayout()
        ctrl_rows.addLayout(cl_top)
        ctrl_rows.addLayout(cl)
        ctrl_rows.addLayout(cl2)
        flags = self.loop.initial_flags
        self.cb_wl = QCheckBox("Wing leveler")
        self.cb_ah = QCheckBox("Altitude hold")
        self.cb_wl.setChecked(flags["wing_leveler"])
        self.cb_ah.setChecked(flags["altitude_hold"])
        self.cb_wl.toggled.connect(self.loop.set_wing_leveler)
        self.cb_ah.toggled.connect(self.loop.set_altitude_hold)
        self.cb_stop = QCheckBox("Auto-stop")
        self.cb_stop.setChecked(flags["autostop"])
        self.cb_stop.toggled.connect(self.loop.set_autostop)
        self.btn_pause = QPushButton("Pause")
        self.btn_pause.clicked.connect(self._toggle_pause)
        self.btn_restart = QPushButton("Restart")
        self.btn_restart.setToolTip(
            "Re-fly from the initial condition (914 m, 45 m/s).\n"
            "Keeps any derivative edits; discards the flight recorded so far.")
        self.btn_restart.clicked.connect(self._restart)
        self.btn_dump = QPushButton("Dump log")
        self.btn_dump.setToolTip(
            "Write everything recorded so far to flightlogs/ and KEEP FLYING.\n"
            "The run is untouched - it keeps recording, and still writes its "
            "own log at the end.")
        self.btn_dump.clicked.connect(self._dump_log)
        self.btn_popout = QPushButton("Pop out")
        self.btn_popout.setToolTip(
            "Move the gauge strip into a frameless always-on-top window, to "
            "drag over the X-Plane view.\n"
            "Run X-Plane windowed or borderless - nothing can draw on top of "
            "a true full-screen window.")
        self.btn_popout.clicked.connect(self._toggle_overlay)
        self.btn_quit = QPushButton("Stop && save")
        self.btn_quit.clicked.connect(self._quit)
        for w in (self.cb_wl, self.cb_ah, self.cb_stop):
            cl_top.addWidget(w)
        cl_top.addStretch(1)
        cl.addStretch(1)
        cl.addWidget(self.btn_dump)
        cl.addWidget(self.btn_popout)
        cl.addWidget(self.btn_restart)
        cl2.addStretch(1)
        cl2.addWidget(self.btn_pause)
        cl2.addWidget(self.btn_quit)
        left.addWidget(ctrl)

        # ---- trim ----
        # Trim offsets the stick, so it is a pilot control, not a model
        # parameter - it belongs here rather than in the derivative editor.
        trim = QGroupBox("TRIM")
        tl = QGridLayout(trim)
        tl.setHorizontalSpacing(10)
        self.trim_readouts: dict[str, QLabel] = {}
        #: (axis, label, what a POSITIVE step does, what a NEGATIVE step does)
        spec_trim = [("pitch", "pitch", "nose up", "nose dn"),
                     ("roll", "roll", "right", "left"),
                     ("yaw", "yaw", "nose L", "nose R")]
        for row, (axis, label, pos, neg) in enumerate(spec_trim):
            name = QLabel(label)
            name.setFont(QFont("Segoe UI", pt(9)))
            name.setStyleSheet(
                f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});")
            tl.addWidget(name, row, 0)

            down = QPushButton(neg)
            up = QPushButton(pos)
            for b, sign in ((down, -1.0), (up, +1.0)):
                b.setAutoRepeat(True)          # hold it down to wind trim on
                b.setAutoRepeatDelay(400)
                b.setAutoRepeatInterval(90)
                b.clicked.connect(
                    lambda _, a=axis, sg=sign: self._nudge_trim(a, sg))
            tl.addWidget(down, row, 1)
            tl.addWidget(up, row, 2)

            val = QLabel("0.00")
            val.setFont(QFont("Consolas", pt(10), QFont.Weight.Bold))
            val.setAlignment(Qt.AlignmentFlag.AlignRight
                             | Qt.AlignmentFlag.AlignVCenter)
            val.setMinimumWidth(int(QFontMetricsF(val.font())
                                    .horizontalAdvance("-00.0 deg")) + 8)
            self.trim_readouts[axis] = val
            tl.addWidget(val, row, 3)

        self.btn_trim_reset = QPushButton("Center trim")
        self.btn_trim_reset.setToolTip("Zero all three axes (Ctrl+0)")
        self.btn_trim_reset.clicked.connect(self._reset_trim)
        tl.addWidget(self.btn_trim_reset, len(spec_trim), 0, 1, 4)
        tl.setColumnStretch(3, 1)
        left.addWidget(trim)

        # Hands stay on the keyboard while flying.
        for keys, axis, sign in (("Ctrl+Up", "pitch", +1.0),
                                 ("Ctrl+Down", "pitch", -1.0),
                                 ("Ctrl+Right", "roll", +1.0),
                                 ("Ctrl+Left", "roll", -1.0)):
            sc = QShortcut(QKeySequence(keys), self)
            sc.activated.connect(
                lambda a=axis, sg=sign: self._nudge_trim(a, sg))
        QShortcut(QKeySequence("Ctrl+0"), self).activated.connect(self._reset_trim)

        self.banner = QLabel("")
        self.banner.setFont(QFont("Segoe UI", pt(9), QFont.Weight.Bold))
        self.banner.setFrameShape(QFrame.Shape.NoFrame)
        self.banner.setVisible(False)
        left.addWidget(self.banner)

        root.addLayout(left, 4)

        # ---- right: strip charts / derivative editor ----
        self.ch_att = StripChart("attitude & flow angles  [deg]",
                                 ["phi", "theta", "alpha", "beta"], (-30, 30))
        self.ch_cmd = StripChart("pilot commands  [-1..1]",
                                 ["stick_lat", "stick_long", "pedal", "throttle"], (-1, 1))
        self.ch_spd = StripChart("airspeed  [m/s]", ["U"], (20, 80))
        self.ch_alt = StripChart("altitude  [m]", ["alt_m"], None)
        self.ch_rate = StripChart("body rates  [deg/s]", ["p", "q", "r"], (-30, 30))
        # ChartColumn divides its viewport between these so all five are on
        # screen at once; it falls back to scrolling only when that would make
        # them shorter than ChartColumn.ABS_MIN.
        chart_scroll = ChartColumn((self.ch_att, self.ch_cmd, self.ch_spd,
                                    self.ch_alt, self.ch_rate))

        self.right_tabs = QTabWidget()
        self.right_tabs.addTab(chart_scroll, "Strip charts")

        # The physics may live in another process, so the panel generally needs
        # its own Params for the display defaults. It must be loaded the SAME
        # WAY the model was, or the 'sim_init' column is quietly wrong: the
        # inertia tensor differs between inertia_mode settings, so a panel
        # loaded at the default mode against a model built at another would
        # show - and revert to - an I_xz the model never had.
        self.params_panel = None
        try:
            from ..params import Params
            from .params_panel import ParameterPanel
            self.params_panel = ParameterPanel(self._panel_params(), self.loop)
            self.right_tabs.addTab(self.params_panel, "Derivatives")
        except Exception as exc:                                  # pragma: no cover
            print(f"parameter panel unavailable: {exc}")
        # 4:5 rather than 5:4 - the charts and the derivative table are
        # what you actually read; the gauge strip is fixed height and can
        # be popped out entirely.
        root.addWidget(self.right_tabs, 5)

        # Airspeed validity bands drawn onto the strip chart too.
        from .gauges import V_AMBER, V_GREEN, V_STOP_HIGH, V_STOP_LOW
        for lo, hi, col in ((V_GREEN[0], V_GREEN[1], (60, 170, 90, 38)),
                            (V_AMBER[0], V_GREEN[0], (215, 160, 50, 34)),
                            (V_GREEN[1], V_AMBER[1], (215, 160, 50, 34))):
            region = pg.LinearRegionItem(values=(lo, hi), orientation="horizontal",
                                         movable=False, brush=pg.mkBrush(*col))
            region.setZValue(-10)
            self.ch_spd.addItem(region)
        for v in (V_STOP_LOW, V_STOP_HIGH):
            self.ch_spd.addItem(pg.InfiniteLine(pos=v, angle=0,
                                                pen=pg.mkPen("#d9534f", width=1,
                                                             style=Qt.PenStyle.DashLine)))

    def pop_out_gauges(self) -> None:
        """Move the gauge strip into the always-on-top overlay window."""
        if self.overlay is not None:
            self.overlay.raise_()
            return
        self.overlay = GaugeOverlay(on_close=self.dock_gauges)
        self.overlay.hold(self.gauge_row)       # reparents the row
        self.gauge_placeholder.setVisible(True)
        self.btn_popout.setText("Dock gauges")
        self.overlay.show()
        # Where you put the strip over the X-Plane window is a fiddly thing to
        # redo, so a dock/pop-out round trip restores it rather than throwing
        # it away.
        if self._overlay_geom is not None:
            # Position, then width - the height follows from the width, and
            # set_strip_width settles the row first so nothing forces it taller.
            self.overlay.move(self._overlay_geom.topLeft())
            self.overlay.set_strip_width(self._overlay_geom.width())
        else:
            self.overlay.set_strip_width(900)
        self.overlay.raise_()

    def dock_gauges(self) -> None:
        """Put the strip back in the main window."""
        if self.overlay is None:
            return
        self._overlay_geom = self.overlay.geometry()
        row = self.overlay.release()
        self.gauge_dock.layout().insertWidget(0, row)
        self.gauge_placeholder.setVisible(False)
        self.btn_popout.setText("Pop out gauges")
        overlay, self.overlay = self.overlay, None
        overlay.deleteLater()

    def _toggle_overlay(self) -> None:
        if self.overlay is None:
            self.pop_out_gauges()
        else:
            self.overlay.close()        # closeEvent docks them

    def _panel_params(self):
        """Params for the derivative editor's 'sim_init' column.

        Threaded physics: hand over the model's OWN params, so the column is
        the model's values by construction rather than by coincidence.
        Separate process: re-load the .mat with that run's inertia_mode.
        """
        from ..params import Params
        model = getattr(self.loop, "model", None)
        if model is not None and getattr(model, "p", None) is not None:
            return model.p
        cfg = getattr(self.loop, "cfg", None)
        if isinstance(cfg, dict):
            mode = cfg.get("model", {}).get("inertia_mode")
            if mode:
                return Params.load(inertia_mode=mode)
        return Params.load()

    # --- interaction ------------------------------------------------------
    def _restart(self) -> None:
        self.loop.restart()
        # Drop the chart history too, or the traces would show the old flight
        # alongside the new one at overlapping sim times.
        self._head = 0
        self._count = 0
        self._buf_t[:] = 0.0
        for v in self._buf.values():
            v[:] = 0.0
        for chart in (self.ch_att, self.ch_cmd, self.ch_spd,
                      self.ch_alt, self.ch_rate):
            for curve in chart.curves.values():
                curve.setData([], [])
        if self.loop.paused:
            self._toggle_pause()

    #: One click of trim, in command units. 0.02 is 0.4 deg of elevator -
    #: fine enough to settle on a speed, coarse enough to be quick.
    TRIM_STEP = 0.02

    def _nudge_trim(self, axis: str, sign: float) -> None:
        self.loop.adjust_trim(axis, sign * self.TRIM_STEP)

    def _reset_trim(self) -> None:
        self.loop.reset_trim()

    def _refresh_trim(self, o) -> None:
        """Show trim as the surface offset it is worth, which is what a
        student can compare against the elevator readout."""
        from ..controls import AILERON_GAIN, ELEVATOR_GAIN, RUDDER_GAIN
        for axis, gain in (("pitch", ELEVATOR_GAIN), ("roll", AILERON_GAIN),
                           ("yaw", RUDDER_GAIN)):
            v = getattr(o, f"trim_{axis}", 0.0)
            lbl = self.trim_readouts[axis]
            # + 0.0 turns IEEE negative zero back into zero: 0.0 * -20
            # formats as "-0.0", which reads like a real trim setting.
            lbl.setText(f"{v * gain + 0.0:+.1f} deg")
            c = FG if abs(v) > 1e-9 else DIM
            lbl.setStyleSheet(f"color: rgb({c.red()},{c.green()},{c.blue()});")

    def _dump_log(self) -> None:
        """Write the log so far and keep flying."""
        if not hasattr(self.loop, "dump_log"):
            self._set_log_msg("this run cannot dump its log", ok=False)
            return
        self.loop.dump_log()
        # The write happens on a worker thread in the physics process, so the
        # answer arrives later, through poll_events().
        self._set_log_msg("writing the flight log...", ok=True)

    def _set_log_msg(self, text: str, ok: bool) -> None:
        self._log_msg = (text, ok)
        self._log_msg_timer.start(9000)

    def _drain_events(self) -> None:
        """Surface whatever the physics side has to say about log dumps."""
        poll = getattr(self.loop, "poll_events", None)
        if poll is None:
            return
        for kind, text in poll():
            if kind == "log_saved":
                parts = (text.split("|") + ["?"] * 6)[:6]
                path, n, t0, t1, seg, auto = parts
                how = "autosaved" if auto == "1" else "written"
                self._set_log_msg(
                    f"log segment {seg} {how}: {Path(path).name}   "
                    f"({n} samples, t = {t0} to {t1} s)   "
                    f"the run is still going", ok=True)
            else:
                self._set_log_msg(text, ok=False)

    def _toggle_pause(self) -> None:
        self.loop.paused = not self.loop.paused
        self.btn_pause.setText("Resume" if self.loop.paused else "Pause")
        if self.params_panel is not None:
            self.params_panel.sync_pause_button()

    def _quit(self) -> None:
        self.loop.stop("stopped from the GUI")
        if self.on_quit is not None:
            self.on_quit()
        self.close()

    def closeEvent(self, event):
        # The overlay is a top-level window; left open it can keep the Qt
        # application alive after the main window has gone.
        if self.overlay is not None:
            self.overlay.close()
        self.loop.stop("window closed")
        if self.on_quit is not None:
            self.on_quit()
        super().closeEvent(event)

    # --- refresh ----------------------------------------------------------
    def _refresh(self) -> None:
        o = self.loop.snapshot()
        if o is None:
            return

        self.gauge_row.refresh(o)
        self._refresh_trim(o)

        from .gauges import V_AMBER, V_GREEN
        if V_GREEN[0] <= o.U <= V_GREEN[1]:
            vcol = GREEN
        elif V_AMBER[0] <= o.U <= V_AMBER[1]:
            vcol = AMBER
        else:
            vcol = RED
        self.readouts["U"].set(f"{o.U:8.2f}", vcol)
        self.readouts["alpha"].set(f"{o.alpha_deg:8.2f}",
                                   AMBER if abs(o.alpha_deg) > 15 else FG)
        self.readouts["beta"].set(f"{o.beta_deg:8.2f}")
        self.readouts["phi"].set(f"{o.phi_deg:8.2f}")
        self.readouts["theta"].set(f"{o.theta_deg:8.2f}")
        self.readouts["psi"].set(f"{o.psi_deg % 360.0:8.2f}")
        self.readouts["p"].set(f"{o.p_dps:8.2f}")
        self.readouts["q"].set(f"{o.q_dps:8.2f}")
        self.readouts["r"].set(f"{o.r_dps:8.2f}")
        self.readouts["alt_m"].set(f"{o.alt_m:8.1f}")
        self.readouts["hdot"].set(f"{o.hdot_ft_min:8.0f}")
        self.readouts["rpm"].set(f"{o.rpm:8.0f}")
        self.readouts["elev"].set(f"{o.elevator_deg:8.2f}")
        self.readouts["ail"].set(f"{o.aileron_deg:8.2f}")
        self.readouts["rud"].set(f"{o.rudder_deg:8.2f}")
        self.readouts["lat"].set(f"{o.lat:9.5f}")
        self.readouts["lon"].set(f"{o.lon:9.5f}")
        self.readouts["qbar"].set(f"{o.qbar:8.1f}")

        d = self.loop.status()
        self.r_time.set(f"{self.loop.sim_time:8.2f}")
        if d["steps"]:
            self.r_rtf.set(f"{d['real_time_factor']:8.4f}")
            self.r_over.set(f"{d['overruns']:8d}",
                            RED if d["overruns"] else GREEN)
            self.r_late.set(f"{d['late_p99_us']:8.1f}")
        halted = bool(getattr(self.loop, "halted", False))
        if halted:
            self.r_state.set("AUTO-STOP", RED)
        elif self.loop.paused:
            self.r_state.set("PAUSED", AMBER)
        elif self.loop.running:
            self.r_state.set("RUNNING", GREEN)
        else:
            self.r_state.set("STOPPED", RED)

        # History ring buffer (cheap: scalar stores, no allocation).
        # Only append when sim time has actually ADVANCED. Once the loop stops -
        # or while it is paused - the snapshot keeps returning the same Outputs,
        # and appending it would pack the buffer with identical points at one
        # instant, collapsing every strip chart to a single x value and
        # autoscaling the y axis to nothing.
        advanced = (self._count == 0
                    or o.t > self._buf_t[(self._head - 1) % self._cap])
        if advanced:
            i = self._head
            self._buf_t[i] = o.t
            b = self._buf
            b["phi"][i] = o.phi_deg
            b["theta"][i] = o.theta_deg
            b["alpha"][i] = o.alpha_deg
            b["beta"][i] = o.beta_deg
            b["psi"][i] = o.psi_deg
            b["stick_lat"][i] = o.stick_lat
            b["stick_long"][i] = o.stick_long
            b["pedal"][i] = o.pedal
            b["throttle"][i] = o.throttle_in
            b["U"][i] = o.U
            b["alt_m"][i] = o.alt_m
            b["p"][i] = o.p_dps
            b["q"][i] = o.q_dps
            b["r"][i] = o.r_dps
            b["hdot"][i] = o.hdot_ft_min
            self._head = (i + 1) % self._cap
            self._count = min(self._count + 1, self._cap)

        self._drain_events()

        msgs = []
        if self.joystick is not None and getattr(self.joystick, "watchdog", None) \
                and self.joystick.watchdog.warnings:
            msgs.append(self.joystick.watchdog.warnings[-1])
        elif getattr(o, "joystick_warning", 0):
            # Physics runs in another process; only the warning COUNT is shared.
            n = int(o.joystick_warning)
            msgs.append(f"{n} joystick stale-axis warning(s) - an axis has "
                        f"stopped updating. Full text is printed on exit.")
        if halted:
            msgs.append("AUTO-STOP - the sim is frozen. Press Restart to fly "
                        "again, or untick Auto-stop first to explore outside "
                        "the model's limits.")
        elif o.autostop:
            msgs.append("AUTO-STOP triggered")
        if not self.loop.running and self.loop.stop_reason:
            msgs.append(self.loop.stop_reason)

        log_msg, log_ok = self._log_msg
        if msgs:
            text = "  ⚠  " + "    |    ".join(msgs)
            if log_msg:
                text += "    |    " + log_msg
            self.banner.setText(text)
            self.banner.setStyleSheet(
                "background:#3a2a22; color:#e8a33c; border:1px solid #6a4a30;"
                "border-radius:3px; padding:6px;")
            self.banner.setVisible(True)
        elif log_msg:
            # A successful dump is good news, so do not dress it as a warning.
            self.banner.setText(("  ✓  " if log_ok else "  ⚠  ") + log_msg)
            self.banner.setStyleSheet(
                "background:#1e3326; color:#6ecf8e; border:1px solid #2f6b45;"
                "border-radius:3px; padding:6px;" if log_ok else
                "background:#3a2a22; color:#e8a33c; border:1px solid #6a4a30;"
                "border-radius:3px; padding:6px;")
            self.banner.setVisible(True)
        else:
            self.banner.setVisible(False)

    def _ordered(self) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """Unwrap the ring buffer into chronological order."""
        n, i = self._count, self._head
        if n < self._cap:
            sl = slice(0, n)
            return self._buf_t[sl], {k: v[sl] for k, v in self._buf.items()}
        idx = np.r_[i:self._cap, 0:i]
        return self._buf_t[idx], {k: v[idx] for k, v in self._buf.items()}

    def _refresh_charts(self) -> None:
        if self.params_panel is not None:
            self.params_panel.sync_pause_button()
        if self._count < 2:
            return
        t, h = self._ordered()
        for chart in (self.ch_att, self.ch_cmd, self.ch_spd,
                      self.ch_alt, self.ch_rate):
            chart.update_data(t, h)
