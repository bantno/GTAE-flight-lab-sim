"""Shared flight-test maneuvers for the README flight-mode animations.

Every maneuver starts from the same settled trim (the default aircraft flown
hands-off for SETTLE s) and records every Outputs sample at 200 Hz.
"""
import copy
import functools

import numpy as np

RATE = 200.0
H = 1.0 / RATE
SETTLE = 240.0
RAMP = 0.15


def _pulse(t, t0, t1, ramp=RAMP):
    if t <= t0 or t >= t1 + ramp:
        return 0.0
    if t < t0 + ramp:
        return 0.5 * (1 - np.cos(np.pi * (t - t0) / ramp))
    if t <= t1:
        return 1.0
    return 0.5 * (1 + np.cos(np.pi * (t - t1) / ramp))


def doublet(t, amp, half, t0=0.0):
    return amp * (_pulse(t, t0, t0 + half - RAMP) - _pulse(t, t0 + half, t0 + 2 * half - RAMP))


def pulse(t, amp, width, t0=0.0):
    return amp * _pulse(t, t0, t0 + width - RAMP)


#: name -> (title, seconds of free flight to record, input(t) -> (roll, pitch, yaw))
MANEUVERS = {
    "short_period": ("Short period", 7.0, lambda t: (0.0, doublet(t, 0.2, 1.0), 0.0)),
    "phugoid": ("Phugoid", 90.0, lambda t: (0.0, pulse(t, 0.15, 2.0), 0.0)),
    "dutch_roll": ("Dutch roll", 14.0, lambda t: (0.0, 0.0, doublet(t, 0.35, 1.0))),
    "roll_mode": ("Roll response", 7.0, lambda t: (pulse(t, 0.3, 3.0), 0.0, 0.0)),
}


@functools.lru_cache(maxsize=1)
def settled_state():
    from yjfl import FlightModel, Params, PilotCommands, AutopilotConfig, AutoStopConfig
    from yjfl.replay import TRIM_THROTTLE
    m = FlightModel(params=Params.load(), autopilot=AutopilotConfig(False, False),
                    autostop=AutoStopConfig(enabled=False))
    s = m.reset()
    for k in range(int(round(SETTLE / H))):
        s = m.step(k * H, s, H, PilotCommands(0, 0, 0, TRIM_THROTTLE))
    return s.copy()


def fly(name, cm_q_factor=1.0, pre=1.0, logger=None):
    """Fly one maneuver. Returns (tau array, list of Outputs) at 200 Hz,
    tau measured from the start of the input."""
    from yjfl import FlightModel, Params, PilotCommands, AutopilotConfig, AutoStopConfig
    from yjfl import tuning
    from yjfl.replay import TRIM_THROTTLE
    _, dur, inp = MANEUVERS[name]
    # the phugoid runs 90 s, long enough for the slow spiral mode to wander
    # off in heading; a pilot holds the wings level, so the wing leveler does
    m = FlightModel(params=Params.load(),
                    autopilot=AutopilotConfig(name == "phugoid", False),
                    autostop=AutoStopConfig(enabled=False))
    m.reset()
    if cm_q_factor != 1.0:
        key = "aero.Cm_q"
        tuning.apply(m.p, key, tuning.tunable_for(key, m.p).get(m.p) * cm_q_factor)
    s = settled_state().copy()
    n = int(round((pre + dur) / H))
    taus, outs = [], []
    for k in range(n + 1):
        tau = k * H - pre
        r, p, y = inp(tau)
        pilot = PilotCommands(r, p, y, TRIM_THROTTLE)
        m.derivative(k * H, s, pilot, record=True)
        o = copy.copy(m.out)
        o.t = k * H
        taus.append(tau)
        outs.append(o)
        if logger is not None:
            logger.record(o)
        if k < n:
            s = m.step(k * H, s, H, pilot)
    return np.array(taus), outs


def series(outs, attr):
    return np.array([getattr(o, attr) for o in outs])


def fit_damped(t, y, t0, t1=None):
    """Fit y = A exp(-sigma (t-t0)) sin(wd (t-t0) + phi) + c on [t0, t1].
    Returns dict(wn, zeta, period, sigma, wd, fit=callable)."""
    from scipy.optimize import curve_fit
    sel = (t >= t0) & ((t <= t1) if t1 is not None else True)
    tt, yy = t[sel] - t0, y[sel]
    # initial guesses from zero crossings of the detrended signal
    c0 = yy[-len(yy) // 4:].mean()
    z = np.where(np.diff(np.sign(yy - c0)) != 0)[0]
    wd0 = np.pi / np.mean(np.diff(tt[z])) if len(z) > 1 else 2 * np.pi / (tt[-1] / 2)
    A0 = np.max(np.abs(yy - c0))

    def f(x, A, sig, wd, ph, c):
        return A * np.exp(-sig * x) * np.sin(wd * x + ph) + c

    best = None
    for ph0 in np.linspace(-np.pi, np.pi, 8, endpoint=False):
        try:
            p, _ = curve_fit(f, tt, yy, p0=[A0, 0.3 * wd0, wd0, ph0, c0], maxfev=20000)
        except RuntimeError:
            continue
        err = np.mean((f(tt, *p) - yy) ** 2)
        if p[2] > 0 and (best is None or err < best[1]):
            best = (p, err)
    p = best[0]
    A, sig, wd, ph, c = p
    wn = float(np.hypot(sig, wd))
    return {"wn": wn, "zeta": float(sig / wn), "period": float(2 * np.pi / wd),
            "sigma": float(sig), "wd": float(wd), "t0": t0,
            "rms": float(np.sqrt(best[1])), "params": p,
            "fit": (lambda x, p=p, t0=t0: f(np.asarray(x) - t0, *p))}
