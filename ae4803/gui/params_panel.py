"""Stability & control derivative editor.

Type numbers, then press "Update params" to push them into the model. Changes
are applied as a STEP and take effect on the next integrator stage - the model
re-reads every coefficient each derivative evaluation, so nothing needs
restarting.

Edits are STAGED, not applied as you type. Earlier versions pushed on every
valueChanged, which was unreliable for three reasons: a running sim with the
'live edits' box unticked dropped the change silently while the table still
showed it (so the panel and the model disagreed, permanently); keyboard
tracking fired one step change per keystroke, so typing -7.78 shoved -7 and
-7.7 through the model first; and nothing ever confirmed that the physics
process had actually accepted the value. Staging plus an explicit push fixes
all three, and the push is ACKNOWLEDGED - see `_confirm_applied`.

Pressing Update with nothing staged force-re-pushes every value that differs
from sim_init.mat. That is the "it did not take, send it again" button.

Layout: one tab per group (Longitudinal, Lateral/Directional, Control power,
Damping, Mass & inertia, Propulsion), plus an "All coefficients" tab holding
every aero coefficient in sim_init.mat for the cases the curated set misses.

Each row shows the value loaded from sim_init.mat alongside the live one, and
a x1.0 multiplier box, because "half the pitch damping" is how people actually
think about this, rather than "-7.78".
"""
from __future__ import annotations

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QKeySequence, QShortcut
from PyQt6.QtWidgets import (QAbstractItemView, QCheckBox, QDoubleSpinBox,
                             QHBoxLayout, QHeaderView, QLabel, QLineEdit,
                             QPushButton, QTableWidget, QTableWidgetItem,
                             QTabWidget, QVBoxLayout, QWidget)

from .. import tuning
from .gauges import ACCENT, AMBER, DIM, FG, GREEN, RED, UI_SCALE, pt

COL_NAME, COL_DEFAULT, COL_VALUE, COL_SCALE, COL_UNITS = range(5)
#: applied to the model, and differs from sim_init.mat
CHANGED = QColor(60, 48, 24)
#: edited in the table but NOT yet pushed to the model
STAGED = QColor(26, 46, 70)
#: How long to wait for the physics process to acknowledge a push. The child
#: drains its command queue once per step (5 ms at 200 Hz), so this is slack of
#: two orders of magnitude - long enough that a slow start is not reported as a
#: failure, short enough to feel immediate.
CONFIRM_MS = 250


class _Table(QTableWidget):
    """One group's worth of tunables."""
    changed = pyqtSignal(str, float)      # key, new value

    def __init__(self, keys: list[str], params, parent=None):
        super().__init__(len(keys), 5, parent)
        self.params = params
        self.keys = keys
        self.defaults: dict[str, float] = {}
        #: What the MODEL is believed to hold, as opposed to what the table
        #: shows. The two differ exactly while an edit is staged, which is what
        #: makes "pending" a well-defined question rather than a guess.
        self.applied: dict[str, float] = {}
        self._building = True

        self.setHorizontalHeaderLabels(
            ["derivative", "sim_init", "value", "x factor", "units"])
        self.verticalHeader().setVisible(False)
        self.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.setAlternatingRowColors(False)
        hh = self.horizontalHeader()
        hh.setSectionResizeMode(COL_NAME, QHeaderView.ResizeMode.Stretch)
        for c in (COL_DEFAULT, COL_VALUE, COL_SCALE, COL_UNITS):
            hh.setSectionResizeMode(c, QHeaderView.ResizeMode.ResizeToContents)

        self._spins: dict[str, QDoubleSpinBox] = {}
        self._scales: dict[str, QDoubleSpinBox] = {}

        for row, key in enumerate(keys):
            t = tuning.tunable_for(key, params)
            val = t.get(params)
            self.defaults[key] = val
            self.applied[key] = val

            name = QTableWidgetItem(t.label)
            name.setFont(QFont("Consolas", pt(9)))
            if t.description:
                name.setToolTip(t.description)
            self.setItem(row, COL_NAME, name)

            d = QTableWidgetItem(f"{val:.6g}")
            d.setForeground(DIM)
            d.setFont(QFont("Consolas", pt(9)))
            d.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.setItem(row, COL_DEFAULT, d)

            spin = QDoubleSpinBox()
            spin.setDecimals(6)
            # A range of +/-10x the default silently CLAMPED anything bigger:
            # typing 500 into a box that loaded 1.0 left you with 10, with no
            # indication the number you asked for was not the number you got.
            # Go wide enough that the clamp is never what stops you.
            span = max(abs(val) * 1000.0, 1.0e4)
            spin.setRange(-span, span)
            spin.setSingleStep(max(abs(val) * 0.05, 1e-4))
            spin.setValue(val)
            # Without this, every keystroke is its own valueChanged - typing
            # -7.78 pushed -7 and then -7.7 through the model on the way.
            # Now it emits once, when the edit is committed.
            spin.setKeyboardTracking(False)
            spin.setFont(QFont("Consolas", pt(9)))
            spin.setMinimumWidth(int(92 * UI_SCALE))
            spin.valueChanged.connect(
                lambda v, k=key: self._on_value(k, v))
            self.setCellWidget(row, COL_VALUE, spin)
            self._spins[key] = spin

            scale = QDoubleSpinBox()
            scale.setDecimals(3)
            scale.setRange(-10.0, 10.0)
            scale.setSingleStep(0.1)
            scale.setValue(1.0)
            scale.setFont(QFont("Consolas", pt(9)))
            scale.setMinimumWidth(int(60 * UI_SCALE))
            scale.setKeyboardTracking(False)
            scale.setToolTip("Multiplier on the sim_init value - 0.5 halves it")
            scale.valueChanged.connect(
                lambda f, k=key: self._on_scale(k, f))
            self.setCellWidget(row, COL_SCALE, scale)
            self._scales[key] = scale

            u = QTableWidgetItem(t.units)
            u.setForeground(DIM)
            u.setFlags(Qt.ItemFlag.ItemIsEnabled)
            self.setItem(row, COL_UNITS, u)

        self.resizeRowsToContents()
        self._building = False

    # --- edits ------------------------------------------------------------
    def _on_value(self, key: str, value: float) -> None:
        if self._building:
            return
        d = self.defaults[key]
        sc = self._scales[key]
        sc.blockSignals(True)
        sc.setValue(value / d if abs(d) > 1e-12 else 1.0)
        sc.blockSignals(False)
        self._mark(key)
        self.changed.emit(key, float(value))

    def _on_scale(self, key: str, factor: float) -> None:
        if self._building:
            return
        value = self.defaults[key] * factor
        spin = self._spins[key]
        spin.blockSignals(True)
        spin.setValue(value)
        spin.blockSignals(False)
        self._mark(key)
        self.changed.emit(key, float(value))

    def _mark(self, key: str) -> None:
        """Three states, three colours: clean, staged, applied-and-modified."""
        row = self.keys.index(key)
        value = self._spins[key].value()
        staged = abs(value - self.applied[key]) > 1e-12
        dirty = abs(value - self.defaults[key]) > 1e-12
        item = self.item(row, COL_NAME)
        if staged:
            item.setBackground(STAGED)
            item.setForeground(ACCENT)
            item.setToolTip("Edited but NOT yet in the model - press Update params")
        else:
            item.setBackground(CHANGED if dirty else QColor(0, 0, 0, 0))
            item.setForeground(AMBER if dirty else FG)
            t = tuning.tunable_for(key, self.params)
            item.setToolTip(t.description or "")

    # --- external ---------------------------------------------------------
    def commit_editors(self) -> None:
        """Force every box to adopt whatever is typed in it.

        Keyboard tracking is off, so a spin box only turns its text into a
        value on Enter or when it loses focus. Type -7.78 and hit Ctrl+Enter
        without leaving the box and the value is still the old one: the model
        keeps the old number while the box shows the new one, which is the
        exact failure the staged workflow exists to prevent. Clicking the
        button happens to work only because the click moves focus out.
        interpretText() does the commit explicitly, so neither route can drop
        an edit. It is a no-op where the text already matches the value.
        """
        for box in (*self._spins.values(), *self._scales.values()):
            box.interpretText()

    def pending_items(self) -> list[tuple[str, float]]:
        """Edits the table holds that the model has not been told about."""
        return [(k, float(self._spins[k].value())) for k in self.keys
                if abs(self._spins[k].value() - self.applied[k]) > 1e-12]

    def nondefault_items(self) -> list[tuple[str, float]]:
        """Everything that differs from sim_init.mat, for a forced re-push."""
        return [(k, float(self._spins[k].value())) for k in self.keys
                if abs(self._spins[k].value() - self.defaults[k]) > 1e-12]

    def mark_applied(self, key: str, value: float) -> None:
        if key in self.applied:
            self.applied[key] = float(value)
            self._mark(key)

    def revert_all(self) -> list[tuple[str, float]]:
        out = []
        for key in self.keys:
            if abs(self._spins[key].value() - self.defaults[key]) > 1e-12:
                out.append((key, self.defaults[key]))
                s = self._spins[key]
                s.blockSignals(True); s.setValue(self.defaults[key]); s.blockSignals(False)
                sc = self._scales[key]
                sc.blockSignals(True); sc.setValue(1.0); sc.blockSignals(False)
                self._mark(key)
        return out

    def dirty_count(self) -> int:
        return sum(1 for k in self.keys
                   if abs(self._spins[k].value() - self.defaults[k]) > 1e-12)

    def pending_count(self) -> int:
        return sum(1 for k in self.keys
                   if abs(self._spins[k].value() - self.applied[k]) > 1e-12)

    def filter_rows(self, text: str) -> None:
        text = text.strip().lower()
        for row, key in enumerate(self.keys):
            label = self.item(row, COL_NAME).text().lower()
            self.setRowHidden(row, bool(text) and text not in label)


class ParameterPanel(QWidget):
    """The whole editor, including the pause interlock."""
    parameter_changed = pyqtSignal(str, float)

    def __init__(self, params, loop, parent=None):
        super().__init__(parent)
        self.params = params
        self.loop = loop

        # The window-level stylesheet paints everything dark but says nothing
        # about these widget classes, so without this the spin boxes render
        # dark-on-dark and the inactive tabs vanish.
        self.setStyleSheet(("""
            QTableWidget { background:#1b1e23; alternate-background-color:#1b1e23;
                           color:#e2e6ec; gridline-color:#2e333c;
                           selection-background-color:#2d3a4a; border:none; }
            QHeaderView::section { background:#242931; color:#8a92a0;
                                   padding:7px 8px; border:0px;
                                   border-bottom:1px solid #343a44; font-size:@FS@pt; }
            QTableWidget::item { padding:6px 8px; }
            QDoubleSpinBox { background:#12151a; color:#e2e6ec;
                             border:1px solid #3a414c; border-radius:3px;
                             padding:2px 4px; selection-background-color:#2d3a4a; }
            QDoubleSpinBox:focus { border:1px solid #68b4ff; }
            QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {
                background:#242931; border:0px; width:18px; }
            QDoubleSpinBox::up-arrow { image:none; border-left:4px solid transparent;
                border-right:4px solid transparent; border-bottom:5px solid #8a92a0; }
            QDoubleSpinBox::down-arrow { image:none; border-left:4px solid transparent;
                border-right:4px solid transparent; border-top:5px solid #8a92a0; }
            QLineEdit { background:#12151a; color:#e2e6ec;
                        border:1px solid #3a414c; border-radius:3px; padding:3px 6px; }
            QTabBar::tab { background:#2b303a; color:#ffffff;
                           padding:8px 16px; border:1px solid #434a56;
                           border-bottom:none; font-size:@FS@pt; }
            QTabBar::tab:selected { background:#3d4756; color:#ffffff;
                                    border-color:#5a6578; }
            QTabBar::tab:!selected { color:#ffffff; }
            QTabBar::tab:hover { background:#353c48; }
            QTabWidget::pane { border:1px solid #343a44; top:-1px; }
            /* White indicator, matching the CONTROLS checkboxes. Styling
               ::indicator stops Qt drawing the native tick, so checked
               gets its own look rather than going blank. */
            QCheckBox::indicator { width:@BOX@px; height:@BOX@px;
                border:@RING@px solid #ffffff; border-radius:3px;
                background:#ffffff; }
            QCheckBox::indicator:unchecked:hover { border-color:#cfe4ff;
                background:#cfe4ff; }
            QCheckBox::indicator:checked { background:#2f7fd0; }
            QCheckBox::indicator:checked:hover { background:#4596e4; }
        """).replace("@FS@", str(pt(8)))
         .replace("@BOX@", str(max(12, int(pt(9) * 0.7))))
         .replace("@RING@", str(max(2, int(pt(9) * 0.7) // 6))))

        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # --- top bar ---
        bar = QHBoxLayout()
        self.btn_pause = QPushButton("Pause")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._toggle_pause)
        bar.addWidget(self.btn_pause)

        self.lbl_state = QLabel("running")
        self.lbl_state.setFont(QFont("Segoe UI", pt(9), QFont.Weight.Bold))
        bar.addWidget(self.lbl_state)
        bar.addStretch(1)

        self.search = QLineEdit()
        self.search.setPlaceholderText("filter...")
        self.search.setMinimumWidth(80)
        self.search.setMaximumWidth(int(130 * UI_SCALE))
        self.search.textChanged.connect(self._filter)
        bar.addWidget(self.search)

        self.btn_apply = QPushButton("Update params")
        self.btn_apply.setFont(QFont("Segoe UI", pt(9), QFont.Weight.Bold))
        self.btn_apply.setToolTip(
            "Push every staged edit into the model, running or paused.\n"
            "With nothing staged, force-re-pushes every value that differs "
            "from sim_init.mat.\n"
            "Shortcut: Ctrl+Enter")
        self.btn_apply.clicked.connect(self._apply_pending)
        bar.addWidget(self.btn_apply)

        self.btn_revert = QPushButton("Revert")
        self.btn_revert.setToolTip(
            "Put every value back to sim_init.mat and push immediately.")
        self.btn_revert.clicked.connect(self._revert_all)
        bar.addWidget(self.btn_revert)
        root.addLayout(bar)

        # Ctrl+Enter from anywhere in the panel, including from inside a spin
        # box - you have just typed a number, your hands are on the keyboard.
        self._sc_apply = QShortcut(QKeySequence("Ctrl+Return"), self)
        self._sc_apply.activated.connect(self._apply_pending)
        self._sc_apply2 = QShortcut(QKeySequence("Ctrl+Enter"), self)
        self._sc_apply2.activated.connect(self._apply_pending)

        # Short label, long tooltip: spelled out, this ran to 976 px and
        # single-handedly set the panel's minimum width.
        self.cb_live = QCheckBox("Apply edits instantly")
        self.cb_live.setChecked(False)
        self.cb_live.setToolTip(
            "Off (recommended): edits are staged until you press Update "
            "params, so you can set several and release them together.\n"
            "On: every committed edit goes straight into the model as its own "
            "step change.")
        self.cb_live.toggled.connect(lambda _: self._refresh_status())
        root.addWidget(self.cb_live)

        # --- tabs ---
        self.tabs = QTabWidget()
        # Seven tabs at this font make the panel's minimum width the sum
        # of all of them. Scroll buttons let it be narrower than that.
        self.tabs.setUsesScrollButtons(True)
        self.tabs.tabBar().setExpanding(False)
        self.tabs.tabBar().setUsesScrollButtons(True)
        self.tables: list[_Table] = []
        #: tab labels without the staged-edit suffix, parallel to self.tables
        self._tab_titles: list[str] = []
        for group in tuning.GROUP_ORDER:
            keys = [t.key for t in tuning.TUNABLES if t.group == group]
            if not keys:
                continue
            tbl = _Table(keys, params)
            tbl.changed.connect(self._on_changed)
            self.tabs.addTab(tbl, group)
            self.tables.append(tbl)
            self._tab_titles.append(group)

        curated = {t.key for t in tuning.TUNABLES}
        rest = [k for k in tuning.all_aero_keys(params) if k not in curated]
        if rest:
            tbl = _Table(sorted(rest), params)
            tbl.changed.connect(self._on_changed)
            title = f"All others [{len(rest)}]"
            self.tabs.addTab(tbl, title)
            self.tables.append(tbl)
            self._tab_titles.append(title)
        root.addWidget(self.tabs, 1)

        self.status = QLabel("")
        self.status.setWordWrap(True)
        self.status.setFont(QFont("Segoe UI", pt(8)))
        self.status.setStyleSheet(f"color: rgb({DIM.red()},{DIM.green()},{DIM.blue()});")
        root.addWidget(self.status)

        #: last message, and how long it survives the 10 Hz re-render
        self._sticky: tuple[str, bool, bool] = ("", False, False)
        self._sticky_timer = QTimer(self)
        self._sticky_timer.setSingleShot(True)
        self._sticky_timer.timeout.connect(self._clear_sticky)
        #: per-tab pending counts last rendered; avoids re-applying an
        #: identical stylesheet and tab labels 10 times a second
        self._apply_btn_pending: tuple[int, ...] = ()
        self._refresh_status()

    # --- behaviour --------------------------------------------------------
    def _toggle_pause(self, on: bool) -> None:
        self.loop.paused = bool(on)
        self.btn_pause.setText("Resume" if on else "Pause")
        self._refresh_status()

    def _on_changed(self, key: str, value: float) -> None:
        """An edit was committed in a table. Stage it, or push it immediately."""
        if self.cb_live.isChecked():
            self._push([(key, value)])
        else:
            self._refresh_status()

    # --- pushing ----------------------------------------------------------
    def _param_changes(self) -> int:
        """The model's own count of applied changes, or -1 if it cannot say."""
        try:
            return int(getattr(self.loop, "param_changes", -1))
        except Exception:                                     # pragma: no cover
            return -1

    def _push(self, items: list[tuple[str, float]],
              verb: str = "applied") -> None:
        """Send `items` to the model and verify the model took them.

        The physics usually lives in another PROCESS, so set_parameter is a
        queue put: it cannot fail in the caller and it cannot report that
        `tuning.apply` raised on the far side. The model publishes a count of
        applied changes, so compare it before and after - that turns a
        fire-and-forget into something that can actually say "no".
        """
        if not items:
            self._refresh_status("nothing to update - the model already "
                                 "matches the table")
            return

        before = self._param_changes()
        sent = 0
        failed: list[str] = []
        for key, value in items:
            try:
                self.loop.set_parameter(key, value)
            except Exception as exc:                          # pragma: no cover
                failed.append(f"{key} ({exc})")
                continue
            for tbl in self.tables:
                tbl.mark_applied(key, value)
            self.parameter_changed.emit(key, value)
            sent += 1

        msg = f"{verb} {sent} parameter(s)"
        if failed:
            msg += f"; FAILED to send {len(failed)}: {', '.join(failed[:3])}"
        self._refresh_status(msg, bad=bool(failed))

        if before >= 0 and sent:
            QTimer.singleShot(
                CONFIRM_MS,
                lambda b=before, n=sent, v=verb: self._confirm_applied(b, n, v))

    def _confirm_applied(self, before: int, expected: int, verb: str) -> None:
        """Did the model's applied-change count move by what we sent?"""
        now = self._param_changes()
        if now < 0:
            return
        if now - before >= expected:
            self._refresh_status(f"{verb} {expected} parameter(s) - confirmed "
                                 f"by the model", good=True)
        else:
            self._refresh_status(
                f"sent {expected} parameter(s) but the model confirmed only "
                f"{max(now - before, 0)}. Is the sim still running? "
                f"Press Update params again.", bad=True)

    def _apply_pending(self) -> None:
        """The Update params button.

        No pause interlock: an explicit press is an unambiguous instruction,
        and refusing it was the single biggest reason edits appeared not to
        work. Nothing staged means "send it again" - re-push everything that
        differs from sim_init, which repairs any divergence whatever caused it.
        """
        # Whatever is half-typed in a box counts as an edit the user means.
        for tbl in self.tables:
            tbl.commit_editors()
        items = [kv for tbl in self.tables for kv in tbl.pending_items()]
        if items:
            self._push(items, verb="applied")
            return
        items = [kv for tbl in self.tables for kv in tbl.nondefault_items()]
        self._push(items, verb="re-pushed")

    def _revert_all(self) -> None:
        """Back to sim_init, pushed immediately - reverting is unambiguous."""
        items = []
        for tbl in self.tables:
            tbl.commit_editors()      # or a half-typed box survives the revert
            items.extend(tbl.revert_all())
        if not items:
            self._refresh_status("already at sim_init.mat values")
            return
        self._push(items, verb="reverted")

    def _filter(self, text: str) -> None:
        for tbl in self.tables:
            tbl.filter_rows(text)

    def _refresh_status(self, msg: str = "", good: bool = False,
                        bad: bool = False) -> None:
        # sync_pause_button() re-renders this at 10 Hz, so a message passed in
        # here has to OUTLIVE the next repaint or it is gone before it can be
        # read. Hold it for a few seconds, then let it lapse.
        if msg:
            self._sticky = (msg, good, bad)
            self._sticky_timer.start(6000)
        msg, good, bad = self._sticky

        dirty = sum(t.dirty_count() for t in self.tables)
        pending = sum(t.pending_count() for t in self.tables)
        paused = bool(getattr(self.loop, "paused", False))
        self.lbl_state.setText("PAUSED" if paused else "running")
        c = AMBER if paused else GREEN
        self.lbl_state.setStyleSheet(f"color: rgb({c.red()},{c.green()},{c.blue()});")

        base = f"{dirty} parameter(s) differ from sim_init.mat."
        if dirty:
            base += " Every change is timestamped into the flight log."
        if pending:
            base = (f"{pending} edit(s) STAGED - press Update params "
                    f"(Ctrl+Enter) to put them in the model.   " + base)
        self.status.setText((msg + "   " if msg else "") + base)
        col = RED if bad else (GREEN if good else (AMBER if pending else DIM))
        self.status.setStyleSheet(
            f"color: rgb({col.red()},{col.green()},{col.blue()});")
        self._refresh_apply_button()

    def _clear_sticky(self) -> None:
        self._sticky = ("", False, False)
        self._refresh_status()

    def _refresh_apply_button(self) -> None:
        """Make an un-pushed edit impossible to miss."""
        per_tab = tuple(t.pending_count() for t in self.tables)
        if per_tab == self._apply_btn_pending:
            return
        self._apply_btn_pending = per_tab
        pending = sum(per_tab)

        # Which TAB the staged edit is on matters: with seven tabs, an edit
        # staged on Damping is invisible from Longitudinal, and the count on
        # the button alone does not say where to look.
        for i, (tbl, n) in enumerate(zip(self.tables, per_tab)):
            idx = self.tabs.indexOf(tbl)
            if idx >= 0:
                self.tabs.setTabText(idx, self._tab_titles[i]
                                     + (f"  ({n})" if n else ""))

        if pending:
            self.btn_apply.setText(f"Update params ({pending})")
            self.btn_apply.setStyleSheet(
                "QPushButton { background:#2d5c8a; color:#ffffff;"
                " border:1px solid #68b4ff; border-radius:3px;"
                " padding:5px 12px; }"
                "QPushButton:hover { background:#36709f; }")
        else:
            self.btn_apply.setText("Update params")
            self.btn_apply.setStyleSheet("")

    def sync_pause_button(self) -> None:
        """Keep the button in step if something else paused the loop."""
        paused = bool(getattr(self.loop, "paused", False))
        if paused != self.btn_pause.isChecked():
            self.btn_pause.blockSignals(True)
            self.btn_pause.setChecked(paused)
            self.btn_pause.setText("Resume" if paused else "Pause")
            self.btn_pause.blockSignals(False)
        self._refresh_status()
