"""Flight logging to .mat, compatible with the existing MATLAB post-processing.

The Simulink model's StopFcn is

    save([pwd '/flightlogs/' datestr(now,'mmddyy_HHMMSS') '.mat']);

which dumps the whole base workspace: every sim_init.mat parameter plus the
logged dataset `sigsOut` (note the lower-case s - the config parameter is
SignalLoggingName = 'sigsOut', even though the lab notes call it SigsOut).

`sigsOut` is a Simulink.SimulationData.Dataset, a MATLAB object that only
Simulink can reconstruct. scipy cannot write one. So this module writes:

  * `sigsOut`  - a struct array with the same .Name / .Values.Time / .Values.Data
                 layout the Dataset exposes, so `sigsOut(i).Name` and
                 `sigsOut(i).Values.Data` keep working;
  * `sigs`     - the same signals as a plain struct keyed by a valid MATLAB
                 name, which is far easier to work with;
  * `t`        - the time vector;
  * every parameter from sim_init.mat, exactly as the StopFcn did.

Signal names and units are the 25 the model logs, verified by reading an actual
lab flight log (flightlogs/101626_101022.mat) in MATLAB.

Call `sigsOut_to_struct` in MATLAB if an old script indexes the Dataset through
getElement(); see matlab/load_pysim_log.m.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import scipy.io as sio

#: (log name as Simulink writes it, Outputs attribute, number of columns)
#: Order matches the dataset in a real lab log.
SIGNALS: tuple[tuple[str, str, int], ...] = (
    ("stick_lat_[-1:1]", "stick_lat", 1),
    ("stick_long_[-1:1]", "stick_long", 1),
    ("pedal_[-1:1]", "pedal", 1),
    ("throttle_[0:1]", "throttle_in", 1),
    ("rudder_[deg]", "rudder_deg", 1),
    ("aileron_[deg]", "aileron_deg", 1),
    ("elevator_[deg]", "elevator_deg", 1),
    ("engineSpeed_[rpm]", "rpm", 1),
    ("phi_[deg]", "phi_deg", 1),
    ("psi_[deg]", "psi_deg", 1),
    ("theta_[deg]", "theta_deg", 1),
    ("u_[m/s]", "u", 1),
    ("v_[m/s]", "v", 1),
    ("w_[m/s]", "w", 1),
    ("alt_[m]", "alt_m", 1),
    ("x_[m]", "x", 1),
    ("y_[m]", "y", 1),
    ("p_[deg/s]", "p_dps", 1),
    ("q_[deg/s]", "q_dps", 1),
    ("r_[deg/s]", "r_dps", 1),
    ("Ve_[m/s]", "Ve", 3),
    ("hdot_[ft/min]", "hdot_ft_min", 1),
    ("alpha_[deg]", "alpha_deg", 1),
    ("beta_[deg]", "beta_deg", 1),
    ("U_[m/s]", "U", 1),
)

#: Extra channels the Simulink model does not log but which are useful. They go
#: into `extra` so they cannot collide with anything a lab script expects.
EXTRA_SIGNALS: tuple[tuple[str, str], ...] = (
    ("lat_[deg]", "lat"),
    ("lon_[deg]", "lon"),
    ("rho_[kg/m3]", "rho"),
    ("qbar_[Pa]", "qbar"),
    ("dpt", "dpt"),
    ("power_[kW]", "power_kW"),
    ("manifoldPressure", "manifold_pressure"),
    ("flap_[deg]", "flap_deg"),
    ("cmd_roll", "cmd_roll"),
    ("cmd_pitch", "cmd_pitch"),
    ("cmd_yaw", "cmd_yaw"),
    ("cmd_throttle", "cmd_throttle"),
    ("trim_pitch", "trim_pitch"),
    ("trim_roll", "trim_roll"),
    ("trim_yaw", "trim_yaw"),
)


def matlab_safe(name: str) -> str:
    """Same transformation MATLAB's matlab.lang.makeValidName applies."""
    out = []
    for ch in name:
        out.append(ch if (ch.isalnum() or ch == "_") else "_")
    s = "".join(out)
    if not s or not s[0].isalpha():
        s = "x" + s
    return s


@dataclass
class FlightLogger:
    """Accumulates a run in memory, then writes it as a .mat."""
    log_dir: Path = field(default_factory=lambda: Path("flightlogs"))
    params_mat: Path | None = None
    max_samples: int | None = None
    decimate: int = 1
    #: Write a segment automatically every this many seconds of SIM time, so a
    #: long run does not hold the whole flight in RAM. 0 disables it, and the
    #: run then buffers everything until it ends - which is what the model did,
    #: and is fine for a short flight.
    autosave_seconds: float = 0.0
    #: ae4803.tuning.TuningLog, if parameters were changed in flight. Without
    #: this the log is uninterpretable after a mid-flight derivative change.
    tuning_log: object | None = None

    _t: list[float] = field(default_factory=list, init=False)
    _rows: dict[str, list] = field(default_factory=dict, init=False)
    _n: int = field(default=0, init=False)
    #: When this run started. Every segment of a run shares it, so the files
    #: sort together and obviously belong to each other.
    run_stamp: time.struct_time = field(default=None, init=False)
    #: How many segments of this run have been taken so far.
    segment_index: int = field(default=0, init=False)

    def __post_init__(self):
        self.log_dir = Path(self.log_dir)
        if self.run_stamp is None:
            self.run_stamp = time.localtime()
        for name, _, _ in SIGNALS:
            self._rows[name] = []
        for name, _ in EXTRA_SIGNALS:
            self._rows[name] = []

    def record(self, out) -> None:
        if self.decimate > 1 and (self._n % self.decimate):
            self._n += 1
            return
        self._n += 1
        if self.max_samples is not None and len(self._t) >= self.max_samples:
            return
        self._t.append(float(out.t))
        for name, attr, width in SIGNALS:
            v = getattr(out, attr)
            self._rows[name].append(np.asarray(v, dtype=float).copy()
                                    if width > 1 else float(v))
        for name, attr in EXTRA_SIGNALS:
            self._rows[name].append(float(getattr(out, attr)))

    def reset(self) -> None:
        """Discard everything recorded so far (used when the sim restarts).

        A restart is a different flight, so it also takes a fresh run stamp and
        starts segment numbering again - segments written before it describe
        the old flight and should not share its name.
        """
        self._t.clear()
        for k in self._rows:
            self._rows[k].clear()
        self._n = 0
        self.run_stamp = time.localtime()
        self.segment_index = 0

    @property
    def n_samples(self) -> int:
        return len(self._t)

    @property
    def first_time(self) -> float:
        """Sim time of the oldest buffered sample - where a segment starts."""
        return float(self._t[0]) if self._t else 0.0

    @property
    def last_time(self) -> float:
        return float(self._t[-1]) if self._t else 0.0

    def snapshot(self) -> "FlightLogger":
        """Detached copy of what has been recorded, safe to save elsewhere.

        Writing a .mat takes long enough that doing it on the physics thread
        would overrun the step budget, but `record` appends to `_t` and then to
        each of ~37 row lists one at a time, so a reader that arrives mid-record
        sees them at different lengths and writes a log whose channels do not
        line up. Copying truncated to the shortest list makes the copy
        self-consistent whenever it is taken; take it on the physics thread
        (between steps) and it is exact as well.

        Nothing is cleared, so the run's final log is unaffected.
        """
        clone = FlightLogger(log_dir=self.log_dir, params_mat=self.params_mat,
                             max_samples=self.max_samples,
                             decimate=self.decimate)
        n = min([len(self._t)] + [len(v) for v in self._rows.values()])
        clone._t = list(self._t[:n])
        clone._rows = {k: list(v[:n]) for k, v in self._rows.items()}
        clone._n = self._n
        clone.run_stamp = self.run_stamp
        clone.segment_index = self.segment_index
        return clone

    def take_segment(self) -> "FlightLogger":
        """Detach what is buffered AND remove it from this logger.

        Segmented logging: each write carries only what is new, so the files
        tile the flight rather than nesting, and the buffer is emptied instead
        of growing for the whole run.

        Call this on the physics thread, between steps. `record` appends to
        `_t` and then to each row list in turn, so a caller arriving mid-record
        would otherwise cut a sample in half - and here it would also delete
        the half it did not take.
        """
        clone = self.snapshot()
        n = clone.n_samples
        del self._t[:n]
        for v in self._rows.values():
            del v[:n]
        self.segment_index += 1
        clone.segment_index = self.segment_index
        return clone

    def segment_filename(self) -> str:
        """Name for this segment: the run's stamp, plus an index after the first.

        The first segment keeps the model's plain mmddyy_HHMMSS.mat, so a short
        flight that never segments produces exactly the file the lab convention
        expects. Later segments get _s02, _s03 ... sharing the run's stamp so
        they sort together and are obviously one flight.
        """
        stem = time.strftime("%m%d%y_%H%M%S", self.run_stamp)
        base = stem if self.segment_index <= 1 else \
            f"{stem}_s{self.segment_index:02d}"
        d = Path(self.log_dir)
        if not (d / f"{base}.mat").exists():
            return f"{base}.mat"
        for i in range(2, 1000):
            if not (d / f"{base}_{i}.mat").exists():
                return f"{base}_{i}.mat"
        return f"{base}_{int(time.time() * 1000) % 100000}.mat"

    def _dataset(self):
        """Build a 1xN MATLAB STRUCT ARRAY standing in for Simulink's Dataset.

        A numpy structured array (rather than an object array of dicts) is what
        savemat turns into a real struct array, so MATLAB can do
        ``sigsOut(i).Name`` and ``sigsOut(i).Values.Data`` exactly as it does
        with the Dataset's elements.
        """
        t = np.asarray(self._t, dtype=float).reshape(-1, 1)
        dt = [("Name", "O"), ("BlockPath", "O"), ("Values", "O")]
        arr = np.zeros((1, len(SIGNALS)), dtype=dt)
        for i, (name, _, width) in enumerate(SIGNALS):
            data = np.asarray(self._rows[name], dtype=float)
            if width == 1:
                data = data.reshape(-1, 1)
            vdt = np.zeros((1, 1), dtype=[("Time", "O"), ("Data", "O")])
            vdt[0, 0]["Time"] = t
            vdt[0, 0]["Data"] = data
            arr[0, i]["Name"] = name
            arr[0, i]["BlockPath"] = "AE4803 PySim"
            arr[0, i]["Values"] = vdt
        return arr

    def save(self, filename: str | None = None,
             timestamp: time.struct_time | None = None,
             metadata: dict | None = None) -> Path:
        """Write the log. Filename defaults to the model's mmddyy_HHMMSS.mat."""
        ts = timestamp or time.localtime()
        if filename is None:
            filename = time.strftime("%m%d%y_%H%M%S.mat", ts)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        path = self.log_dir / filename

        t = np.asarray(self._t, dtype=float).reshape(-1, 1)
        payload: dict[str, object] = {
            "t": t,
            "sigsOut": self._dataset(),
        }

        sigs: dict[str, np.ndarray] = {}
        for name, _, width in SIGNALS:
            data = np.asarray(self._rows[name], dtype=float)
            sigs[matlab_safe(name)] = data if width > 1 else data.reshape(-1, 1)
        payload["sigs"] = sigs

        extra: dict[str, np.ndarray] = {}
        for name, _ in EXTRA_SIGNALS:
            extra[matlab_safe(name)] = np.asarray(self._rows[name],
                                                  dtype=float).reshape(-1, 1)
        payload["extra"] = extra

        # Mid-flight parameter changes, so post-processing knows what the model
        # was at any instant.
        if self.tuning_log is not None and len(self.tuning_log):
            payload["paramChanges"] = self.tuning_log.to_mat()
        else:
            payload["paramChanges"] = {"t": np.zeros((0, 1)),
                                       "key": np.array([], dtype=object),
                                       "old": np.zeros((0, 1)),
                                       "new": np.zeros((0, 1))}

        payload["logInfo"] = {
            "source": "AE4803 PySim",
            "created": time.strftime("%Y-%m-%d %H:%M:%S", ts),
            "nSamples": float(len(self._t)),
            **{k: v for k, v in (metadata or {}).items()},
        }

        # Reproduce the StopFcn's habit of saving every model parameter too, so
        # existing scripts that expect e.g. beaver_S in the log still find it.
        if self.params_mat is not None and Path(self.params_mat).is_file():
            try:
                raw = sio.loadmat(str(self.params_mat), squeeze_me=True,
                                  struct_as_record=False)
                for k, v in raw.items():
                    if not k.startswith("__") and k not in payload:
                        payload[k] = v
            except Exception:
                pass

        sio.savemat(str(path), payload, format="5", do_compression=True,
                    oned_as="column")
        return path
