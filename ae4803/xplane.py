"""X-Plane UDP output.

Byte-for-byte reproduction of what AE4803Sim sends. Read off the model rather
than from X-Plane documentation:

VEHX  (MATLAB Function 'VEHA1', chart 500, + etargetslib Byte Pack)
    head  = uint8('VEHX0')       5 bytes - note the fifth byte is ASCII '0'
                                 (0x30), not a NUL
    p     = uint32(n)            aircraft index, 0 for the user aircraft
    lla   = double(u(1:3))       latitude, longitude [deg], altitude [m]
    euler = single(u(4:6))       heading, pitch, roll [deg]  <- psi, theta, phi
    Byte Pack datatypes = {'uint8','uint32','double','single'}, byteAlign = 1
    => 5 + 4 + 24 + 12 = 45 bytes, little-endian, tightly packed.

    The angles ARE reordered inside the block: the subsystem's input vector is
    [lat lon alt roll pitch heading ...], and Mux (SID 1581) feeds VEHX in the
    order lat1, lon1, msl1, psi1, the1, phi1.

DREF  (MATLAB Function, chart 32 and siblings)
    head = uint8('DREF0')                 5 bytes
    y    = single(value)                  4 bytes
    dref = the dataref path
    null = uint8(0)
    pad  = uint8(' ') x (499 - len(dref))
    => 5 + 4 + 500 = 509 bytes.

Destination: 127.0.0.1:49000 (the 'Send X-Plane VEHX' mask), UDP, outbound only.

A note on the brief: the lab write-up describes an older revision of this model
that used SendPositionOrientationToXPlaneOverUDP.m to send a space-separated
"phi theta psi lat lon alt" string to the UWTimedProcessingUDP.xpl plugin on
port 49003. That path is NOT in the current AE4803Sim.slx - there is no
reference to it anywhere in the .slx - so VEHX/DREF on 49000 is the default
here. The legacy sender is implemented as well and can be selected in
config/sim.toml if the older plugin is what is actually loaded in X-Plane.
"""
from __future__ import annotations

import socket
import struct
from dataclasses import dataclass

VEHX_HEADER = b"VEHX0"
DREF_HEADER = b"DREF0"
DEFAULT_IP = "127.0.0.1"
DEFAULT_PORT = 49000
LEGACY_PORT = 49003

#: Datarefs the model drives, in the order its DREF blocks appear.
DREF_ROLL = "sim/flightmodel2/controls/roll_ratio"
DREF_PITCH = "sim/flightmodel2/controls/pitch_ratio"
DREF_HEADING = "sim/flightmodel2/controls/heading_ratio"
DREF_SPEEDBRAKE = "sim/flightmodel2/controls/speedbrake_ratio"
DREF_FLAP = "sim/flightmodel/controls/flaprqst"

#: Cockpit instrument datarefs, beyond what VEHX implies.
#:
#: VEHX only places the aircraft - position and attitude. The panel's airspeed,
#: altimeter, VSI, tachometer and manifold gauges are normally driven by
#: X-Plane's own flight model, which we are bypassing, so they have to be
#: written. Each entry is (dataref, Outputs attribute, scale); the value sent
#: is attr * scale.
#:
#: WHICH DATAREFS WORK, AND WHY MOST DO NOT
#: ----------------------------------------
#: Measured with tools/xplane_dref_probe.py against X-Plane 12 on this machine
#: (write over DREF, read back over RREF), plus a 15 s flight watching what
#: moved. The result is counter-intuitive enough to be worth recording:
#:
#:   * `override_planepath` stops X-Plane integrating the aircraft - which is
#:     what makes our attitude writes stick - but it ALSO stops the systems
#:     pass that derives the cockpit indicators. Every
#:     `sim/cockpit2/gauges/indicators/*` value then freezes at whatever it
#:     last held. During that flight `elevation` climbed 474 -> 938 m while
#:     `altitude_ft_pilot` sat at 24.21 ft and never moved.
#:   * So the derived indicators cannot be fed indirectly. Writing the
#:     velocity state does not work either: `local_vx/vy/vz`,
#:     `true_airspeed`, `groundspeed` and `indicated_airspeed` all IGNORE
#:     writes and read exactly 0.000 for the whole flight.
#:   * What remains is to write the one dataref each gauge actually reads, and
#:     only where that dataref accepts a write. That is the list below. The
#:     pilot-side `airspeed_kts_pilot`, `altitude_ft_pilot`,
#:     `heading_AHARS_deg_mag_pilot`, `compass_heading_deg_mag`,
#:     `aoa_angle_degrees`, `sideslip_degrees` and the cockpit2 engine
#:     indicators are all read-only, which is why the old list drove nothing
#:     but the attitude.
#:
#: Re-measure before trusting this on another build or another aircraft:
#:     python tools/xplane_dref_probe.py
#: It prints a WRITABLE / IGNORED verdict per dataref and emits an
#: `instrument_allowlist` fragment for config/sim.toml.

#: rpm -> rad/s, for ENGN_tacrad.
RPM_TO_RADS = 2.0 * 3.141592653589793 / 60.0

#: ATTITUDE: `sim/flightmodel/position/theta|phi|psi` are the aircraft's actual
#: attitude, so the gauge follows them. The `..._AHARS_...` datarefs are what
#: the gauge displays but are recomputed and ignore writes. The vacuum-gyro
#: faces are also writable and are what classic round-dial panels read, so
#: write both. Listed FIRST so a trimmed allowlist keeps the important ones.
ATTITUDE_DREFS: tuple[tuple[str, str, float], ...] = (
    ("sim/flightmodel/position/theta", "theta_deg", 1.0),   # pitch [deg]
    ("sim/flightmodel/position/phi", "phi_deg", 1.0),       # roll  [deg]
    ("sim/flightmodel/position/psi", "psi_deg", 1.0),       # true heading [deg]
    ("sim/flightmodel/position/P", "p_dps", 1.0),           # body roll rate [deg/s]
    ("sim/flightmodel/position/Q", "q_dps", 1.0),           # body pitch rate
    ("sim/flightmodel/position/R", "r_dps", 1.0),           # body yaw rate
    # Vacuum gyro faces - the artificial horizon and DG on a classic panel.
    ("sim/cockpit/gyros/the_vac_ind_deg", "theta_deg", 1.0),
    ("sim/cockpit/gyros/phi_vac_ind_deg", "phi_deg", 1.0),
)

INSTRUMENT_DREFS: tuple[tuple[str, str, float], ...] = ATTITUDE_DREFS + (
    # --- airspeed [kt] ---
    # `indicated_airspeed` (pilot) is read-only; `indicated_airspeed2` is not,
    # and the copilot/standby gauge refs take writes too. Which one the ASI in
    # front of you reads depends on the aircraft, so write all three.
    ("sim/flightmodel/position/indicated_airspeed2", "U_kts", 1.0),
    ("sim/cockpit2/gauges/indicators/airspeed_kts_copilot", "U_kts", 1.0),
    ("sim/cockpit2/gauges/indicators/airspeed_kts_stby", "U_kts", 1.0),
    # --- altimeter [ft] ---
    # `sim/flightmodel/misc/h_ind` is the indicated altitude the altimeter
    # reads, and it IS writable - unlike altitude_ft_pilot, which is not.
    ("sim/flightmodel/misc/h_ind", "alt_ft", 1.0),
    ("sim/flightmodel/misc/h_ind2", "alt_ft", 1.0),
    # --- vertical speed [ft/min] ---
    ("sim/flightmodel/position/vh_ind_fpm", "hdot_ft_min", 1.0),
    ("sim/cockpit2/gauges/indicators/vvi_fpm_pilot", "hdot_ft_min", 1.0),
    # --- directional gyro [deg] ---
    # The vacuum DG takes writes; the AHARS and compass refs do not. This is a
    # MAGNETIC heading and we send our true heading, so the needle is off by
    # the local magnetic variation (~5 deg here). The model has no magnetic
    # model, so that is the honest best we can do.
    ("sim/cockpit/gyros/psi_vac_ind_degm", "psi_deg", 1.0),
    # --- engine [rad/s, inHg] ---
    # The cockpit2 engine indicators are read-only, but they are derived from
    # these flightmodel arrays each frame: writing ENGN_tacrad[0] = 65.447
    # rad/s made engine_speed_rpm read 624.969 rpm, which is exactly the same
    # number in rpm. Needs override_engines, or X-Plane's engine model fights
    # the value back.
    ("sim/flightmodel/engine/ENGN_tacrad[0]", "rpm", RPM_TO_RADS),
    ("sim/flightmodel/engine/ENGN_MPR[0]", "manifold_pressure", 1.0),
    # --- throttle lever position [ratio] ---
    ("sim/cockpit2/engine/actuators/throttle_ratio_all", "cmd_throttle", 1.0),
)

#: Stops X-Plane integrating its own flight model for the user aircraft, so our
#: attitude writes are not overwritten on the next frame. Element 0 is the user
#: aircraft; X-Plane accepts the `[index]` suffix inside a DREF path.
#:
#: Without this, X-Plane's physics keeps running underneath and fights every
#: value we send - the attitude indicator twitches toward our number and snaps
#: back. With it, X-Plane becomes a pure visualiser, which is what we want: our
#: model is the authority on how the aeroplane flies.
OVERRIDE_PLANEPATH = "sim/operation/override/override_planepath[0]"

#: Stops X-Plane's engine model recomputing the tachometer and manifold
#: pressure, so our ENGN_tacrad / ENGN_MPR writes survive the frame. Without it
#: the needles drift back toward whatever X-Plane thinks the engine is doing.
OVERRIDE_ENGINES = "sim/operation/override/override_engines"


#: Datarefs we tried and measured as read-only, kept so the probe tool keeps
#: reporting them. Without this the negative result is invisible and the next
#: person re-derives it from scratch - or, worse, puts them back in the list
#: above and believes the gauges are being driven when they are not.
PROBE_READONLY: tuple[str, ...] = (
    # frozen by override_planepath, or recomputed each frame
    "sim/flightmodel/position/indicated_airspeed",
    "sim/cockpit2/gauges/indicators/airspeed_kts_pilot",
    "sim/cockpit2/gauges/indicators/altitude_ft_pilot",
    "sim/cockpit2/gauges/indicators/heading_AHARS_deg_mag_pilot",
    "sim/cockpit2/gauges/indicators/compass_heading_deg_mag",
    "sim/cockpit2/gauges/indicators/aoa_angle_degrees",
    "sim/cockpit2/gauges/indicators/sideslip_degrees",
    "sim/cockpit2/engine/indicators/engine_speed_rpm[0]",
    "sim/cockpit2/engine/indicators/MPR_in_hg[0]",
    "sim/flightmodel/position/alpha",
    "sim/flightmodel/position/beta",
    # the velocity state: ignores writes AND reads 0.000 in flight, which is
    # why airspeed cannot be driven indirectly
    "sim/flightmodel/position/local_vx",
    "sim/flightmodel/position/local_vy",
    "sim/flightmodel/position/local_vz",
    "sim/flightmodel/position/true_airspeed",
    "sim/flightmodel/position/groundspeed",
)


def pack_vehx(lat_deg: float, lon_deg: float, alt_m: float,
              psi_deg: float, theta_deg: float, phi_deg: float,
              index: int = 0) -> bytes:
    """45-byte VEHX packet. Angle order is heading, pitch, roll."""
    return (VEHX_HEADER
            + struct.pack("<I", int(index))
            + struct.pack("<3d", float(lat_deg), float(lon_deg), float(alt_m))
            + struct.pack("<3f", float(psi_deg), float(theta_deg), float(phi_deg)))


def pack_dref(path: str, value: float) -> bytes:
    """509-byte DREF packet."""
    p = path.encode("ascii")
    if len(p) > 499:
        raise ValueError(f"dataref path too long ({len(p)} > 499): {path}")
    return (DREF_HEADER
            + struct.pack("<f", float(value))
            + p + b"\x00" + b" " * (499 - len(p)))


def pack_legacy_string(phi_deg: float, theta_deg: float, psi_deg: float,
                       lat_deg: float, lon_deg: float, alt_m: float,
                       digits: int = 10) -> bytes:
    """The older SendPositionOrientationToXPlaneOverUDP.m message.

    MATLAB builds it with num2str(x, DIGITSPREC), which is %.{digits}g, joined
    by single spaces, in the order phi theta psi lat lon alt (degrees, metres).
    """
    def fmt(x: float) -> str:
        return f"{float(x):.{int(digits)}g}"
    return " ".join(fmt(v) for v in
                    (phi_deg, theta_deg, psi_deg, lat_deg, lon_deg, alt_m)).encode("ascii")


@dataclass
class XPlaneConfig:
    enabled: bool = True
    ip: str = DEFAULT_IP
    port: int = DEFAULT_PORT
    #: "vehx" (current model) or "legacy_string" (UWTimedProcessingUDP.xpl)
    protocol: str = "vehx"
    #: Send control-surface datarefs alongside the position packet.
    send_datarefs: bool = True
    #: Also drive the 3D cockpit instruments (see INSTRUMENT_DREFS).
    send_instruments: bool = True
    #: Restrict INSTRUMENT_DREFS to this list of dataref paths, if non-empty.
    #: Populate it from tools/xplane_dref_probe.py to send only what works.
    instrument_allowlist: tuple[str, ...] = ()
    #: Take X-Plane's flight model out of the loop for the user aircraft, so our
    #: attitude writes stick instead of being overwritten each frame. Required
    #: for the attitude indicator to track. Released again on close().
    override_planepath: bool = True
    #: Same, for the engine: required for the tachometer and manifold gauge to
    #: hold our values. Released again on close().
    override_engines: bool = True
    #: Rate limit; X-Plane does not benefit from more than the display rate.
    rate_hz: float = 30.0
    aircraft_index: int = 0
    legacy_digits: int = 10


class XPlaneSender:
    """Fire-and-forget UDP sender. Never blocks the physics loop."""

    def __init__(self, cfg: XPlaneConfig | None = None):
        self.cfg = cfg or XPlaneConfig()
        self.sock: socket.socket | None = None
        self.packets_sent = 0
        self.bytes_sent = 0
        self.errors = 0
        self._last_send = -1e9
        self._override_sent = 0.0
        if self.cfg.enabled:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            if self.cfg.protocol != "legacy_string":
                self._send_overrides(1.0)

    def _send_overrides(self, value: float) -> None:
        """Assert (1.0) or release (0.0) the overrides we depend on."""
        if self.cfg.override_planepath:
            self._send(pack_dref(OVERRIDE_PLANEPATH, value))
        if self.cfg.override_engines and self.cfg.send_instruments:
            self._send(pack_dref(OVERRIDE_ENGINES, value))

    def _send(self, payload: bytes) -> None:
        if self.sock is None:
            return
        try:
            self.sock.sendto(payload, (self.cfg.ip, self.cfg.port))
            self.packets_sent += 1
            self.bytes_sent += len(payload)
        except OSError:
            # A dropped datagram must never stall the sim.
            self.errors += 1

    def send(self, out, now: float, *, force: bool = False) -> bool:
        """Send one frame from an ae4803.model.Outputs. Returns True if sent."""
        if self.sock is None:
            return False
        interval = 1.0 / self.cfg.rate_hz if self.cfg.rate_hz > 0 else 0.0
        if not force and (now - self._last_send) < interval:
            return False
        self._last_send = now

        if self.cfg.protocol == "legacy_string":
            self._send(pack_legacy_string(out.phi_deg, out.theta_deg, out.psi_deg,
                                          out.lat, out.lon, out.alt_m,
                                          self.cfg.legacy_digits))
            return True

        self._send(pack_vehx(out.lat, out.lon, out.alt_m,
                             out.psi_deg, out.theta_deg, out.phi_deg,
                             self.cfg.aircraft_index))
        if self.cfg.send_datarefs:
            # The model feeds X-Plane the normalised stick positions, not the
            # surface angles (mask: "flight stick inputs ... as signed ratios").
            self._send(pack_dref(DREF_ROLL, out.cmd_roll))
            self._send(pack_dref(DREF_PITCH, out.cmd_pitch))
            self._send(pack_dref(DREF_HEADING, out.cmd_yaw))
            self._send(pack_dref(DREF_FLAP, out.flap_deg / 20.0 if out.flap_deg else 0.0))

        if self.cfg.send_instruments:
            # Re-assert the override periodically. X-Plane clears it on a
            # reposition, aircraft reload or sim restart, and a silently
            # dropped override looks exactly like "the attitude indicator
            # stopped working" from the cockpit.
            if (now - self._override_sent) > 2.0:
                self._override_sent = now
                self._send_overrides(1.0)

            allow = self.cfg.instrument_allowlist
            for path, attr, scale in INSTRUMENT_DREFS:
                if allow and path not in allow:
                    continue
                try:
                    self._send(pack_dref(path, float(getattr(out, attr)) * scale))
                except AttributeError:
                    continue
        return True

    def close(self) -> None:
        if self.sock is not None:
            # Hand the aircraft and its engine back to X-Plane's own flight
            # model, or it sits frozen in mid-air after we exit and the user
            # has to restart X-Plane.
            if self.cfg.protocol != "legacy_string":
                try:
                    self._send_overrides(0.0)
                except OSError:
                    pass
            self.sock.close()
            self.sock = None
