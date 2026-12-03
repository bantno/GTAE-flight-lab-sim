# Yellow Jacket Flight Lab (YJFL)

A real-time, pilot-in-the-loop flight simulator for teaching flight test
engineering. YJFL flies a nonlinear six-degree-of-freedom model of the de
Havilland Canada DHC-2 Beaver from a physical stick, throttle and rudder
pedals, uses X-Plane as the out-the-window display, and records every flight
to a MATLAB-readable log.

It is written in Python and runs on an ordinary Windows account. No MATLAB
license or administrator rights are required.

![The same 2 s elevator doublet flown twice in YJFL: the default aircraft, and with pitch damping halved](docs/media/pitch-damping-compare.gif)

*The same elevator doublet flown twice, from the same trimmed state. With
the pitch-damping derivative `Cm_q` halved (bottom), the peak pitch rate
grows from about 12 to 19 deg/s and the aircraft rings for longer.*

---

## About

YJFL is an open-source, real-time flight simulator that students can use to
learn flight testing hands-on. It was built for Georgia Tech's AE 4803
*Flight Test Engineering* course, where students fly maneuvers, record the
aircraft's response and extract its stability and control characteristics
from the data.

No MATLAB is needed. The simulator, its tools and its tests need only Python
and free, open-source libraries. X-Plane is optional and only provides the
out-the-window view. Flight
logs are standard `.mat` files that open in Python (`scipy.io.loadmat`) as
well as in MATLAB.

The source is open, so students can see exactly how the aircraft is modeled,
from the aerodynamic coefficients to the equations of motion. They can
change a stability derivative in flight and feel the result straight away.

**Author:** Brian Epstein, Aerial Robotics and Experimental Autonomy Lab
(AREAL), Georgia Institute of Technology.

---

## Features

- **Nonlinear 6DOF Beaver model:** quaternion equations of motion, the full
  FDC Beaver aerodynamic and engine model, COESA atmosphere, WGS84 gravity
  and optional Dryden turbulence.
- **Real-time execution:** fixed-step RK4 at 200 Hz (configurable), paced
  against the wall clock. The physics runs in its own process, so the user
  interface cannot delay it. Timing statistics are reported at the end of
  every run.
- **Direct hardware input:** joystick, throttle and pedals are read through
  SDL2 and matched by device name, with per-axis inversion, calibration and
  dead zones set in a configuration file.
- **X-Plane visualization:** X-Plane 12 shows the aircraft and drives its
  cockpit instruments from the simulator's state, with X-Plane's own flight
  model switched off.
- **Instructor and student interface:** airspeed, attitude, altimeter,
  heading and vertical speed gauges; live strip charts; wing leveler and
  altitude hold autopilots; pitch, roll and yaw trim; pause and restart.
- **In-flight derivative editing:** pause, change any of the stability and
  control derivatives, and resume. Every change is time-stamped in the log.
- **Flight logging:** every flight is saved as a `.mat` file that opens in
  Python or MATLAB. Long flights are written in segments, and loader scripts
  join them back together.
- **Validation tooling:** scripts that run the Simulink model and YJFL on the
  same recorded inputs and report the difference.

---

## Flight-test modes

The classic dynamic modes of the Beaver, each flown from trim in YJFL with
the default parameters. Damping ratios and periods are fitted to the
simulator's own response.

<table>
  <tr>
    <td width="50%"><img src="docs/media/mode-short-period.gif" alt="Short-period mode: pitch rate after an elevator doublet" width="100%"></td>
    <td width="50%"><img src="docs/media/mode-phugoid.gif" alt="Phugoid mode: airspeed after an elevator pulse, at 6x speed" width="100%"></td>
  </tr>
  <tr>
    <td><b>Short period.</b> A quick, well-damped pitch oscillation after an elevator doublet (ζ 0.60, ω<sub>n</sub> 3.3 rad/s).</td>
    <td><b>Phugoid.</b> A slow, lightly damped exchange of airspeed and altitude (period 24 s), shown at 6× speed. The wing leveler holds the wings level for the 90 s run.</td>
  </tr>
  <tr>
    <td><img src="docs/media/mode-dutch-roll.gif" alt="Dutch roll: yaw rate and sideslip after a rudder doublet" width="100%"></td>
    <td><img src="docs/media/mode-roll.gif" alt="Roll response: roll rate and bank angle after an aileron pulse" width="100%"></td>
  </tr>
  <tr>
    <td><b>Dutch roll.</b> Yaw rate and sideslip oscillate together after a rudder doublet (period 6.2 s, ζ 0.45).</td>
    <td><b>Roll response.</b> Roll rate and bank angle after an aileron pulse.</td>
  </tr>
</table>

---

## Requirements

| | |
|---|---|
| Operating system | Windows 10 or 11 |
| Python | 3.12 (installed automatically by `setup.bat` if needed) |
| Visualization | X-Plane 12, optional |
| Input hardware | Thrustmaster HOTAS Warthog stick and throttle, and T-Pendular-Rudder pedals. Other devices work once they are named in `config/joystick.toml`. |
| MATLAB | Only for validating against the Simulink model or post-processing logs |

Python dependencies are listed in [`requirements.txt`](requirements.txt).
All of them are prebuilt wheels: NumPy, SciPy, pygame-ce, PyQt6, pyqtgraph and
h5py.

> **Use `pygame-ce`, not `pygame`.** The upstream `pygame` package bundles an
> older SDL (2.28) that does not detect the T-Pendular-Rudder pedals at all.
> `pygame-ce` bundles SDL 2.32, which does. Both install as `import pygame`,
> so installing the wrong one makes the rudder pedals silently disappear.

---

## Installation

1. Clone the repository, or download it as a ZIP from GitHub:

   ```bat
   git clone https://github.com/bantno/Yellow-Jacket-Flight-Lab-Sim.git
   cd Yellow-Jacket-Flight-Lab-Sim
   ```

2. Run **`setup.bat`** once per Windows account.

`setup.bat` creates a private Python 3.12 environment in
`%USERPROFILE%\.venvs\yjfl` and installs the dependencies. It uses an
existing Python or conda installation if it finds a suitable one. Otherwise
it offers to install Miniconda for the current user, building the environment
from the `conda-forge` channel. It needs no administrator rights and changes
nothing system-wide.

The environment is kept outside the repository on purpose, so that cloud
sync tools such as OneDrive don't try to sync its thousands of files.

To build the environment by hand instead:

```bat
conda create -p "%USERPROFILE%\.venvs\yjfl" -c conda-forge --override-channels python=3.12 -y
"%USERPROFILE%\.venvs\yjfl\python.exe" -m pip install -r requirements.txt
```

---

## Running the simulator

1. **Close Thrustmaster TARGET completely**, including from the system tray.
   While TARGET is running, it hides the physical devices behind its virtual
   controller.
2. **Start X-Plane** and load an aircraft. You can skip this step if you
   don't need the visuals.
3. **Run `run.bat`.**

`run.bat` finds the Python environment and runs a pre-flight check that
reports any problem in plain language, for example *"TARGET is RUNNING"* or
*"joystick: 1 control unbound"*. It then starts the simulator. When you close
the window, the timing statistics are printed to the console and the flight
log is saved.

To run the pre-flight check on its own:

```bat
python tools\preflight.py
```

### Flying

| Input | Function |
|---|---|
| Stick left/right | Roll |
| Stick fore/aft | Pitch |
| Rudder pedals | Yaw |
| Right throttle lever | Throttle. About 60 % holds level flight at 45 m/s. |
| Ctrl+Up / Ctrl+Down | Pitch trim |
| Ctrl+Left / Ctrl+Right | Roll trim |
| Ctrl+0 | Center all trim |

The control panel also provides:

| Control | Function |
|---|---|
| **Wing leveler** | Holds the wings level and the sideslip at zero |
| **Altitude hold** | Captures the current altitude and holds it |
| **Auto-stop** | Freezes the simulation at the model's envelope limits. Untick it to fly outside them. |
| **Pause** / **Restart** | Freeze the simulation, or fly again from the initial condition |
| **Dump log** | Saves the flight so far without stopping |
| **Stop & save** | Ends the flight and writes the log |
| **Pop out gauges** | Moves the gauges into a frameless, always-on-top window that can sit over the X-Plane view |
| **Derivatives** tab | Edits stability and control derivatives. Changes are staged, then applied with **Update params**. |

To change a derivative mid-flight: pause, set the new value or a scale
factor, press **Update params**, then resume. The panel confirms when the
model has taken the change, and the change is time-stamped in the flight log.

![Halving Cm_q mid-flight in the Derivatives panel: Pause, enter 0.5 as the x factor, Update params, Resume](docs/media/derivative-edit.gif)

The aerodynamic model is fitted to flight-test data around 45 m/s. Keep the
airspeed needle in the green band (35–55 m/s). Outside it the model is
extrapolating. With the default limits, auto-stop triggers below 40 kt or
above 140 kt, or at an angle of attack beyond 20°.

### Command-line options

`run.bat` passes its arguments through to `run_sim.py`.

| Option | Effect |
|---|---|
| `--no-gui` | Run headless and print the timing statistics on exit |
| `--scripted` | Fly a built-in doublet input profile, with no hardware needed |
| `--no-xplane` | Don't send data to X-Plane |
| `--no-log` | Don't write a flight log |
| `--no-autostop` | Disable auto-stop for this run |
| `--rate HZ` | Override the physics step rate |
| `--duration S` | Stop after this many seconds of simulation time |
| `--gauge-overlay` | Start with the gauges popped out over X-Plane |
| `--gui-tab {charts,derivatives}` | Choose which tab opens on startup |
| `--threaded` | Run the physics in a thread instead of a separate process (timing is worse) |
| `--devices` | List the detected input devices and exit |
| `--config PATH` | Use a different simulation configuration file |

### Troubleshooting

| Symptom | Fix |
|---|---|
| "No Python environment found" | Run `setup.bat` |
| "TARGET is RUNNING" | Exit TARGET from the system tray |
| No input devices detected | Run `python tools\list_devices.py`. The usual cause is TARGET still running. |
| A control has no effect | Run `python tools\check_mapping.py` and move each control to see which reads zero |
| The aircraft doesn't move in X-Plane | Make sure an aircraft is loaded and X-Plane accepts UDP on port 49000 |
| The simulation freezes by itself | Auto-stop has triggered, usually from a stall. Press **Restart**. |

---

## Configuration

| File | Contents |
|---|---|
| `config/sim.toml` | Step rate, inertia model, autopilots, auto-stop limits, X-Plane connection, logging and wind |
| `config/joystick.toml` | Device names, axis numbers, inversion, calibrated ranges, dead zones and polling rate |
| `data/sim_init.mat` | Aircraft parameters, taken unchanged from the course's Simulink model |

The default axis mapping is:

| Command | Device | Axis | Notes |
|---|---|---|---|
| Roll | `Joystick - HOTAS Warthog` | 0 | |
| Pitch | `Joystick - HOTAS Warthog` | 1 | |
| Yaw | `T-Pendular-Rudder` | 2 | Inverted. Axes 0 and 1 are the toe brakes. |
| Throttle | `Throttle - HOTAS Warthog` | 2 | Right lever, unipolar |

To check or recalibrate the mapping:

| Tool | Purpose |
|---|---|
| `python tools\check_mapping.py` | Shows the pilot commands live, exactly as the model receives them |
| `python tools\guided_calibrate.py` | Walks through calibrating each axis step by step |
| `python tools\calibrate_axes.py` | Shows the raw reading of every axis |

In this coefficient set, a positive yaw command yaws the nose **left**. That
is why the yaw axis is inverted.

---

## Flight logs

Logs are written to `flightlogs/` as `mmddyy_HHMMSS.mat`, the same naming the
Simulink model used. Each log contains:

- `sigsOut`: a 1×25 struct array with the same signal names and
  `.Name` / `.Values.Time` / `.Values.Data` layout as the Simulink dataset, so
  `sigsOut(i).Values.Data` works unchanged.
- `sigs`: the same signals as fields with valid MATLAB names.
- `t`, `extra` (latitude, longitude, density, dynamic pressure, engine power,
  trim and more), `logInfo` and `paramChanges` (any derivative edits made in
  flight).
- A copy of every parameter from `sim_init.mat`.

Long flights are saved in segments every 300 s of simulation time
(`_s02`, `_s03`, …) so memory use stays bounded. Load a single file or a full
segmented run from MATLAB:

```matlab
addpath('matlab')
[sigs, t] = load_pysim_log('flightlogs/111526_152137.mat');   % one file
[sigs, t] = load_pysim_run('flightlogs/111526_152137.mat');   % all segments of a run
plot(t, sigs.U__m_s_)
```

---

## Validation

YJFL is validated by flying the Simulink model and the Python model on the
same recorded control inputs and comparing every output signal:

```bat
python tools\make_input_profile.py
matlab -batch "addpath('matlab'); make_reference"
python tools\replay_compare.py
```

`make_reference.m` runs a temporary copy of the Simulink model headless, so
the original `.slx` is never modified. The comparison plots are written to
`compare_out/`.

With the inertia model set to match Simulink exactly, the worst error across
all signals is **0.56 % of that signal's physical scale**. Most states agree to better
than 0.06 %. `tools\convergence_check.py` also compares both simulators
against a tight-tolerance Simulink reference across step sizes.

Measured real-time performance on the lab computer at 200 Hz, with the full
interface running: no step overruns, 99th-percentile lateness of 63 µs, and a
real-time factor of 1.0002.

### Differences from the Simulink model

The Simulink model has a few defects. YJFL corrects one by default and can
reproduce or correct the others through settings in `config/sim.toml`.

| Issue in `AE4803Sim.slx` | YJFL default | Setting |
|---|---|---|
| The inertia matrix is asymmetric, which no rigid body can have. | Uses a symmetric tensor, which changes roll, yaw and sideslip by about 1 % | `inertia_mode` |
| The auto-stop altitude test (`abs(alt) < 0`) can never trigger. | Reproduced as-is | `fix_altitude_test` |
| The actuator models in `sim_init.mat` are not connected. | Matches Simulink: surfaces move instantly | — |

The validation scripts always use `inertia_mode = "simulink"`, so they measure
how faithful the port is rather than these intentional differences. The full
analysis, including the open question about the sign of the product of
inertia, is in [`docs/MODEL_NOTES.md`](docs/MODEL_NOTES.md).

---

## Testing

```bat
python -m pytest -q
```

The test suite runs offline, with no hardware, X-Plane or MATLAB needed. It
covers the parameters, atmosphere and gravity, the quaternion kinematics, the
control chain, aerodynamic sign conventions, trimmed flight, control response,
the autopilots, auto-stop, the X-Plane packet format, the log format and the
real-time loop. Tests that compare against MATLAB reference data are skipped
when that data is absent.

For testing without X-Plane, `tools\fake_xplane_listener.py` receives and
prints the simulator's packets. It listens on `127.0.0.1` only, so it doesn't
trigger a Windows firewall prompt.

---

## Repository layout

```
yjfl/            simulator package
  params.py          parameters from sim_init.mat
  environment.py     atmosphere, gravity, wind and turbulence
  aero.py            aerodynamic forces and moments
  engine.py          engine power and propulsive forces
  dynamics.py        6DOF quaternion equations of motion, RK4
  controls.py        command-to-deflection chain, lookup tables, autopilots
  model.py           assembled aircraft model and auto-stop
  geodesy.py         flat-Earth to latitude/longitude/altitude
  realtime.py        fixed-step wall-clock loop and timing statistics
  procsim.py         physics process with shared-memory state exchange
  joystick.py        SDL input bound by device name
  xplane.py          X-Plane UDP output
  flightlog.py       MATLAB .mat logging
  tuning.py          in-flight derivative editing
  replay.py          shared validation input profile
  gui/               gauges, strip charts and derivative panel
config/            simulation and input configuration
data/              sim_init.mat and the original TARGET profile
matlab/            reference generation and log loaders
tools/             pre-flight, device, calibration and validation utilities
  media/             scripts that render the README animations
tests/             automated tests
docs/              model notes and reference material
  media/             README animations and how to regenerate them
run.bat            launcher
setup.bat          one-time environment setup
run_sim.py         entry point
```

---

## License

Copyright © 2026 Brian Epstein.

YJFL is free software: you can redistribute it and/or modify it under the
terms of the GNU General Public License, version 3 or (at your option) any
later version. It is distributed in the hope that it will be useful, but
WITHOUT ANY WARRANTY. See [`LICENSE`](LICENSE) for the full terms.

The files in `data/` (`sim_init.mat` and the TARGET profile) come from the
AE 4803 course's Simulink simulator and are included for compatibility. The
license covers YJFL's own source code.

---

## Acknowledgments

- The DHC-2 Beaver model comes from the **Flight Dynamics and Control (FDC)
  toolbox** by Marc O. Rauw (Delft University of Technology): M. O. Rauw,
  *A SIMULINK Environment for Flight Dynamics and Control Analysis:
  Application to the DHC-2 "Beaver"*, MSc thesis, Delft University of
  Technology, 1993.
- The model structure, parameters and lab procedure come from the AE 4803
  *Flight Test Engineering* simulator at the Georgia Tech School of Aerospace
  Engineering.
- X-Plane is a product of Laminar Research. Thrustmaster, HOTAS Warthog and
  TARGET are trademarks of Guillemot Corporation. YJFL is not affiliated with
  either company.
