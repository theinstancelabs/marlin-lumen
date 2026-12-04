#!/usr/bin/env python3
"""
Host-side test of the il/safety Marlin patch, run against Marlin's own
linux_native build (HAL/LINUX: stdin/stdout serial, simulated GPIO).

NO HARDWARE: this only spawns a local Linux process.

The native build uses a test-only configuration (native-test-config.patch):
BOARD_SIMULATED pins, A4988 instead of TMC2209, no RS485/I2C/servos/neopixel,
FAST_PWM_FAN off, and test pin numbers FAN2/FAN3 = 182/183, J_ENABLE = 186
(FAN0 = 9; FAN1 = 8 because pins_RAMPS_LINUX overrides the config value). All il/safety code is compiled unchanged.

Limits (stated, not hidden):
 - HAL/LINUX does not feed the emergency parser, so M112/M410 *on receipt*
   cannot be tested here. kill() is exercised through M85 instead.
 - Timing is wall-clock on a desktop: assertions use generous windows.

Reproduce:
  git -C <marlin-lumen> worktree add --detach <dir> il/safety
  cd <dir> && git apply <this dir>/native-test-config.patch
  PLATFORMIO_BUILD_FLAGS=-DGPIO_LOGGING ~/.local/bin/pio run -e linux_native
  python3 native_watchdog_test.py <dir>/.pio/build/linux_native/program

Usage: native_watchdog_test.py <path-to-linux_native-program>
"""
import os
import re
import subprocess
import sys
import tempfile
import threading
import time

FAN0, FAN1, FAN2, FAN3, J_EN = 9, 8, 182, 183, 186   # FAN1: pins_RAMPS_LINUX overrides it to MOSFET_C (8)


class Sim:
    def __init__(self, prog):
        self.cwd = tempfile.mkdtemp(prefix="il-native-")
        self.p = subprocess.Popen(["stdbuf", "-o0", prog], cwd=self.cwd,
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, bufsize=0)
        self.lines = []          # (t, line)
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        threading.Thread(target=self._reader, daemon=True).start()
        self.wait_for(r"Hardcoded Default Settings Loaded|^ok", 10)
        time.sleep(0.5)

    def _reader(self):
        buf = b""
        while True:
            ch = self.p.stdout.read(1)
            if not ch:
                return
            if ch == b"\n":
                with self.lock:
                    self.lines.append((time.monotonic(), buf.decode(errors="replace").rstrip("\r")))
                buf = b""
            else:
                buf += ch

    def mark(self):
        with self.lock:
            return len(self.lines)

    def since(self, idx):
        with self.lock:
            return list(self.lines[idx:])

    def send(self, line):
        self.p.stdin.write((line + "\n").encode())
        self.p.stdin.flush()

    def wait_for(self, regex, timeout, start=0):
        rx = re.compile(regex)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                for i in range(start, len(self.lines)):
                    if rx.search(self.lines[i][1]):
                        return self.lines[i]
            time.sleep(0.005)
        return None

    def cmd(self, line, timeout=10):
        """Send one line, return the lines up to and including its 'ok'."""
        m = self.mark()
        self.send(line)
        r = self.wait_for(r"^ok", timeout, m)
        if r is None:
            raise AssertionError("no ok for %r; got %r" % (line, [l for _, l in self.since(m)]))
        return [l for _, l in self.since(m)]

    def pin(self, n):
        out = self.cmd("M43 P%d I" % n)
        for l in out:
            m = re.search(r"PIN:\s+%d\b.*=\s*(\d+)" % n, l)
            if m:
                return int(m.group(1))
        raise AssertionError("no M43 value for pin %d: %r" % (n, out))

    def close(self):
        try:
            self.p.kill()
        except Exception:
            pass
        self.p.wait()

    def gpio_log(self):
        path = os.path.join(self.cwd, "all_gpio_log.csv")
        ev = []
        if os.path.exists(path):
            for row in open(path):
                parts = [x.strip() for x in row.split(",")]
                if len(parts) == 3:
                    ev.append((int(parts[0]), int(parts[1]), int(parts[2])))
        return ev


RESULTS = []

FANS = (FAN0, FAN1, FAN2, FAN3)


def first_falls_after_on(ev):
    """For each fan pin: time of the first FALL after its last SET_VALUE (M106 S255)."""
    last_on = {}
    for t, pin, e in ev:
        if pin in FANS and e == 3:
            last_on[pin] = t
    falls = {}
    for t, pin, e in ev:
        if pin in last_on and e == 1 and t > last_on[pin] and pin not in falls:
            falls[pin] = t
    return last_on, falls


def check(name, cond, detail=""):
    RESULTS.append((name, bool(cond), detail))
    print("%s  %s  %s" % ("PASS" if cond else "FAIL", name, detail), flush=True)


def fans_on(s):
    s.cmd("M106 P2 S255")
    s.cmd("M106 P3 S255")
    s.cmd("M106 P0 S255")
    s.cmd("M106 P1 S255")
    s.cmd("G4 P300")          # fans are applied by Planner::check_axes_activity at 10 Hz


def t_caps(prog):
    s = Sim(prog)
    try:
        out = s.cmd("M115")
        check("M115 Cap:HOST_WATCHDOG:1", "Cap:HOST_WATCHDOG:1" in out)
        check("M115 Cap:EMERGENCY_PARSER:1", "Cap:EMERGENCY_PARSER:1" in out)
        check("M115 Cap:HOST_WATCHDOG_REBOOT:1 (LB-128)", "Cap:HOST_WATCHDOG_REBOOT:1" in out)
        check("M115 Cap:BOR_LEVEL3:0 on the native build (no option bytes)", "Cap:BOR_LEVEL3:0" in out)
        out = s.cmd("M990")
        check("default disarmed", any("Host watchdog: off" in l for l in out), repr(out[:-1]))
        out = s.cmd("M990 S50")
        check("S50 rejected", any(l.startswith("Error:M990 S must be 0 or 100..3600000") for l in out), repr(out[:-1]))
        out = s.cmd("M990 S3600001")
        check("S3600001 rejected", any(l.startswith("Error:M990") for l in out), repr(out[:-1]))
        out = s.cmd("M990 S100")
        check("S100 accepted", any("armed S100" in l for l in out), repr(out[:-1]))
        out = s.cmd("M990 S0")
        check("S0 disarms", any("Host watchdog: off" in l for l in out), repr(out[:-1]))
    finally:
        s.close()


def t_disarmed_no_trip(prog):
    s = Sim(prog)
    try:
        fans_on(s)
        m = s.mark()
        time.sleep(3.0)
        err = [l for _, l in s.since(m) if "host watchdog" in l]
        check("disarmed: 3 s silence, no trip", not err, repr(err))
        check("disarmed: FAN2/FAN3 still on", s.pin(FAN2) == 1 and s.pin(FAN3) == 1)
    finally:
        s.close()


def t_trip_on_silence(prog):
    s = Sim(prog)
    try:
        fans_on(s)
        s.cmd("M17 B")
        check("J enabled before (J_ENABLE low)", s.pin(J_EN) == 0)
        s.cmd("M990 S500")
        # Keep talking for 2 s, gaps of 200 ms < 500 ms: must not trip.
        m = s.mark()
        for _ in range(10):
            time.sleep(0.2)
            s.cmd("M114")
        err = [l for _, l in s.since(m) if "host watchdog" in l]
        check("armed S500, host talks every 200 ms for 2 s: no trip", not err, repr(err))
        # Now go silent.
        m = s.mark()
        t_last = time.monotonic()
        r = s.wait_for(r"^Error:host watchdog$", 3.0, m)
        check("silence -> 'Error:host watchdog'", r is not None)
        if r:
            dt = r[0] - t_last
            check("trip latency 0.5..0.8 s", 0.45 <= dt <= 0.8, "%.3f s" % dt)
        check("after trip FAN3 (valve) low", s.pin(FAN3) == 0)
        check("after trip FAN2 (pump) low", s.pin(FAN2) == 0)
        check("after trip FAN1 low", s.pin(FAN1) == 0)
        check("after trip FAN0 low", s.pin(FAN0) == 0)
        check("after trip J disabled (J_ENABLE high)", s.pin(J_EN) == 1)
        out = s.cmd("M990")
        check("one-shot: reports 'off tripped'", any("Host watchdog: off tripped" in l for l in out), repr(out[:-1]))
        # Outputs usable again after a trip.
        s.cmd("M106 P2 S255")
        s.cmd("G4 P300")
        check("M106 P2 works again after trip", s.pin(FAN2) == 1)
        out = s.cmd("M990 S2000")
        check("re-arm clears tripped", any(l.strip().endswith("armed S2000") for l in out), repr(out[:-1]))
        s.cmd("M990 S0")
        # Order of the fan writes in the trip (GPIO log; 1=FALL, 3=SET_VALUE)
    finally:
        s.close()
    ev = s.gpio_log()
    # The trip is the only time all four go low; M106 P2 afterwards re-sets FAN2,
    # so look at FALLs after each pin's first SET_VALUE (the fans_on() M106 S255).
    first_on = {}
    for t, pin, e in ev:
        if pin in FANS and e == 3 and pin not in first_on:
            first_on[pin] = t
    falls = {}
    for t, pin, e in ev:
        if pin in first_on and e == 1 and t > first_on[pin] and pin not in falls:
            falls[pin] = t
    if len(falls) == 4:
        order = sorted(falls, key=falls.get)
        span_us = (max(falls.values()) - min(falls.values())) / 1000.0
        check("trip order FAN3, FAN2, FAN1, FAN0 (GPIO log)", order == [FAN3, FAN2, FAN1, FAN0],
              "order=%r, first-to-last %.1f us" % (order, span_us))
    else:
        check("trip order (GPIO log)", False, "falls=%r" % falls)


def t_busy_holds(prog):
    s = Sim(prog)
    try:
        fans_on(s)
        s.cmd("M990 S500")
        m = s.mark()
        t_send = time.monotonic()
        out = s.cmd("G4 P2000", timeout=5)          # host waits 2 s for this ok
        t_ok = time.monotonic()
        err = [l for l in out if "host watchdog" in l]
        check("G4 P2000 (busy, host waiting) does not trip S500", not err and t_ok - t_send >= 1.9,
              "dwell %.2f s" % (t_ok - t_send))
        r = s.wait_for(r"^Error:host watchdog$", 3.0, m)
        check("silence after the dwell trips", r is not None)
        if r:
            dt = r[0] - t_ok
            check("trip ~S after the ok of the busy command", 0.4 <= dt <= 0.8, "%.3f s" % dt)
    finally:
        s.close()


def t_planned_moves_do_not_hold(prog):
    s = Sim(prog)
    try:
        fans_on(s)
        s.cmd("G92 B0")
        s.cmd("M990 S500")
        # A long auger move (360 deg at 10 deg/s = 36 s) acknowledged at once; host then goes silent.
        s.cmd("G1 B360 F600")
        m = s.mark()
        t_last = time.monotonic()
        r = s.wait_for(r"^Error:host watchdog$", 3.0, m)
        check("queued B move + silence -> trip (planner does not hold timer)", r is not None)
        if r:
            check("trip latency with move running 0.45..0.8 s", 0.45 <= r[0] - t_last <= 0.8,
                  "%.3f s" % (r[0] - t_last))
        out = s.cmd("M114")
        pos = [l for l in out if l.startswith("X:")]
        b = None
        if pos:
            mm = re.search(r"B:(-?\d+\.\d+)", pos[0])
            b = float(mm.group(1)) if mm else None
        check("B stopped well short of 360 (quick-stop)", b is not None and b < 30, "M114 %r" % pos)
        time.sleep(1.0)
        out2 = s.cmd("M114")
        pos2 = [l for l in out2 if l.startswith("X:")]
        check("B not moving after trip", pos2 and pos and pos2[0].split("Count")[0] == pos[0].split("Count")[0],
              "%r -> %r" % (pos, pos2))
        check("FAN2/FAN3 low after trip during move", s.pin(FAN2) == 0 and s.pin(FAN3) == 0)
        check("J disabled after trip during move", s.pin(J_EN) == 1)
    finally:
        s.close()


def t_kill_path(prog):
    """kill() via M85 (max inactive time) - the emergency parser is not fed on HAL/LINUX."""
    s = Sim(prog)
    try:
        fans_on(s)
        check("fans on before kill", s.pin(FAN2) == 1 and s.pin(FAN3) == 1)
        m = s.mark()
        s.send("M85 S1")
        r = s.wait_for(r"kill\(\) called", 5.0, m)
        check("M85 S1 -> kill()", r is not None, repr([l for _, l in s.since(m)][-4:]))
        r = s.wait_for(r"^Error:kill\(\) from 0x[0-9a-fA-F]+$", 2.0, m)
        check("kill() names its caller (LB-128)", r is not None, repr([l for _, l in s.since(m)][-4:]))
        time.sleep(1.5)       # minkill: 600 ms + 250 ms delays, then halts (no more serial)
        n = len(s.since(m))
        time.sleep(2.0)
        check("kill() still halts: no line after minkill (no restart, LB-128 review)", len(s.since(m)) == n,
              repr([l for _, l in s.since(m)][n:]))
        check("kill() never calls reboot() (no 'native reboot' marker)",
              not any("native reboot" in l for _, l in s.since(m)))
    finally:
        s.close()
    ev = s.gpio_log()
    last_on, falls = first_falls_after_on(ev)
    check("kill(): all four fans were on (SET_VALUE seen)", len(last_on) == 4, repr(sorted(last_on)))
    final = {}
    for t, pin, e in ev:
        if pin in FANS and e in (1, 2, 3):
            final[pin] = e
    check("kill(): all four fan pins end LOW (last change is FALL)",
          all(final.get(p) == 1 for p in FANS), repr(final))
    order = sorted(falls, key=falls.get)
    check("kill(): FALL order FAN3, FAN2, FAN1, FAN0", order == [FAN3, FAN2, FAN1, FAN0], repr(order))

HOMED_Z = 31.5  # the native sim's Z after G28 Z (probed 12-03); the REV5 homes to 0


def home_and_arm(s, z="25", home=True):
    """LB-128: the raise needs Z homed and a travel Z from M990 (Process S124's terms). From the native homed Z 31.5,
    Z25 is a 1.3 s raise at 5 mm/s and Z63 a 6.3 s one."""
    if home:
        s.cmd("G28 Z", 60)
    out = s.cmd("M990 S500 Z%s" % z)
    check("M990 S500 Z%s reports exactly that Z" % z,
          any(re.search(r"armed S500 Z%s(\.0+)?(\s|$)" % re.escape(z), l) for l in out), repr(out[:-1]))


def m114_z(s):
    for l in s.cmd("M114"):
        m = re.search(r"\bZ:(-?\d+\.\d+)", l)
        if m:
            return float(m.group(1))
    return None


def trip_line(s, m, what):
    t = s.wait_for(r"^Error:host watchdog$", 3.0, m)
    check("%s: silence -> trip" % what, t is not None)
    return t


RESTART = r"restarting|native reboot"


def t_restart_after_silent_trip(prog):
    """LB-128: a trip raises Z to M990's Z (50: a 10 s raise at 5 mm/s), and only after that raise do 10 s of host
    silence restart the board. HAL/LINUX's reboot() returns, so the test reads the lines before and after it, once."""
    s = Sim(prog)
    try:
        home_and_arm(s, "63")
        m = s.mark()
        trip = trip_line(s, m, "restart")
        if not trip:
            return
        early = s.wait_for(r"^Error:host watchdog: restarting$", 16.0, m)
        check("restart: none in the 16 s after the trip (1 s stop + 6.3 s raise + 10 s silence)", early is None)
        r = s.wait_for(r"^Error:host watchdog: restarting$", 7.0, m)
        check("restart: 'Error:host watchdog: restarting' 16..23 s after the trip", r is not None
              and 16.0 <= r[0] - trip[0] <= 23.0, "%.2f s" % (r[0] - trip[0]) if r else "none")
        b = s.wait_for(r"^echo:native reboot$", 2.0, m)
        check("restart: reboot() called after the line (native marker)", b is not None and r is not None and b[0] >= r[0])
        time.sleep(1.0)
        n = len([l for _, l in s.since(m) if l == "Error:host watchdog: restarting"])
        check("restart: once", n == 1, "%d lines" % n)
        out = s.cmd("M115")
        check("restart: M115 reports 'echo:reset after host watchdog'", "echo:reset after host watchdog" in out,
              repr([l for l in out if "reset" in l]))
        check("restart: M115 Cap:HOST_WATCHDOG_REBOOT:1", "Cap:HOST_WATCHDOG_REBOOT:1" in out)
        z = m114_z(s)
        check("restart: Z was raised to 63.00 first", z is not None and abs(z - 63.0) < 0.01, repr(z))
    finally:
        s.close()


def t_line_at_trip_cancels_restart(prog):
    """Review 2: a host line that lands while the trip still waits out its quick-stop (~1 s) cancels the restart, and
    then nothing is raised either."""
    s = Sim(prog)
    try:
        home_and_arm(s)
        m = s.mark()
        if not trip_line(s, m, "race"):
            return
        s.send("G4 P16000")
        r = s.wait_for(RESTART, 18.0, m)
        check("race: a line sent at the trip -> no restart in 18 s", r is None, repr(r))
        z = m114_z(s)
        check("race: Z not raised (stays %.2f)" % HOMED_Z, z is not None and abs(z - HOMED_Z) < 0.01, repr(z))
    finally:
        s.close()


def t_line_during_raise_cancels_restart(prog):
    """Review 3: a host line during the raise (Z63: 6.3 s) cancels the restart; the raise itself still ends at 63."""
    s = Sim(prog)
    try:
        home_and_arm(s, "63")
        m = s.mark()
        if not trip_line(s, m, "during raise"):
            return
        time.sleep(2.5)
        s.send("M118 still here")
        r = s.wait_for(RESTART, 22.0, m)
        check("during raise: a line 2.5 s after the trip -> no restart in 22 s", r is None, repr(r))
        z = m114_z(s)
        check("during raise: the raise still ends at 63.00", z is not None and abs(z - 63.0) < 0.01, repr(z))
    finally:
        s.close()


def t_host_line_cancels_restart(prog):
    """LB-128: a host line after the raise (Z5: ~1 s), inside the 10 s, cancels the restart."""
    s = Sim(prog)
    try:
        home_and_arm(s)
        m = s.mark()
        if not trip_line(s, m, "cancel"):
            return
        time.sleep(4.0)
        s.cmd("M114")
        r = s.wait_for(RESTART, 16.0, m)
        check("cancel: a host line 4 s after the trip -> no restart in 16 s", r is None, repr(r))
        out = s.cmd("M990")
        check("cancel: still reports 'off tripped' (one-shot unchanged)",
              any("Host watchdog: off tripped" in l for l in out), repr(out[:-1]))
        z = m114_z(s)
        check("cancel: Z raised to 25.00", z is not None and abs(z - 25.0) < 0.01, repr(z))
    finally:
        s.close()


def t_disarm_cancels_restart(prog):
    """LB-128: M990 S0 after a trip (the host going quiet on purpose) cancels the restart."""
    s = Sim(prog)
    try:
        home_and_arm(s)
        m = s.mark()
        if not trip_line(s, m, "disarm"):
            return
        time.sleep(4.0)
        s.cmd("M990 S0")
        r = s.wait_for(RESTART, 16.0, m)
        check("disarm: M990 S0 4 s after the trip -> no restart in 16 s", r is None, repr(r))
    finally:
        s.close()


def t_no_travel_z_holds(prog):
    """LB-128: armed without Z, a trip holds Z where it is and never restarts (as il/safety)."""
    s = Sim(prog)
    try:
        s.cmd("G28 Z", 60)
        s.cmd("M990 S500")
        m = s.mark()
        trip_line(s, m, "no Z")
        r = s.wait_for(RESTART, 16.0, m)
        check("no Z: no restart in 16 s", r is None, repr(r))
        z = m114_z(s)
        check("no Z: Z not moved (stays %.2f)" % HOMED_Z, z is not None and abs(z - HOMED_Z) < 0.01, repr(z))
    finally:
        s.close()


def t_untrusted_energised_z_holds(prog):
    """Review 3: Z homed, then M18 Z + M17 Z: the driver holds again but Z is no longer trusted: no raise, no restart."""
    s = Sim(prog)
    try:
        s.cmd("G28 Z", 60)
        s.cmd("M18 Z")
        s.cmd("M17 Z")
        home_and_arm(s, home=False)
        m = s.mark()
        trip_line(s, m, "untrusted")
        r = s.wait_for(RESTART, 16.0, m)
        check("untrusted: no restart in 16 s", r is None, repr(r))
        z = m114_z(s)
        check("untrusted: Z not moved (stays %.2f)" % HOMED_Z, z is not None and abs(z - HOMED_Z) < 0.01, repr(z))
    finally:
        s.close()


def t_z_driver_off_restarts_without_raise(prog):
    """Review 3 (owner's call): a Z whose driver is off (never enabled since boot, or M18) has nothing left to drop:
    with M990's Z the board restarts ~11 s after the trip, without moving Z."""
    for what, prep, z0 in (("never enabled", [], 0.0), ("M18 Z after a home", ["G28 Z", "M18 Z"], HOMED_Z)):
        s = Sim(prog)
        try:
            for c in prep:
                s.cmd(c, 60)
            home_and_arm(s, home=False)
            m = s.mark()
            trip = trip_line(s, m, "driver off (%s)" % what)
            r = s.wait_for(r"^Error:host watchdog: restarting$", 14.0, m)
            check("driver off (%s): restart 10..13 s after the trip" % what, r is not None and trip is not None
                  and 10.0 <= r[0] - trip[0] <= 13.0, "%.2f s" % (r[0] - trip[0]) if (r and trip) else repr(r))
            z = m114_z(s)
            check("driver off (%s): Z not moved (stays %.2f)" % (what, z0), z is not None and abs(z - z0) < 0.01, repr(z))
        finally:
            s.close()


def t_stop_clears_the_raise(prog):
    """Review 3: after a person's STOP (M410) the board never moves Z by itself: the trip that follows holds."""
    s = Sim(prog)
    try:
        home_and_arm(s)
        s.cmd("M410")
        m = s.mark()
        trip_line(s, m, "after STOP")
        r = s.wait_for(RESTART, 16.0, m)
        check("after STOP: no restart in 16 s", r is None, repr(r))
        z = m114_z(s)
        check("after STOP: Z not moved (stays %.2f)" % HOMED_Z, z is not None and abs(z - HOMED_Z) < 0.01, repr(z))
    finally:
        s.close()


def t_z_out_of_range_refused(prog):
    """Review 3: do_blocking_move_to_z applies no software endstops, so M990 refuses a Z outside Z_MIN_POS..Z_MAX_POS."""
    s = Sim(prog)
    try:
        out = s.cmd("M990 S500 Z315")
        check("M990 Z315 refused", any(l.startswith("Error:M990 Z must be within") for l in out), repr(out[:-1]))
        out = s.cmd("M990")
        check("M990 Z315 left the watchdog off", any("Host watchdog: off" in l for l in out), repr(out[:-1]))
    finally:
        s.close()


def t_dual_y_m666(prog):
    """LB-132 (tasks/gantry-rack.md): Y_DUAL_ENDSTOPS on, Y2 sharing the Y switch. Review 12-03: Y2 must read that switch
    with Y's polarity (M119 shows both alike), M666 Y is bounded to +/-5 mm, and a trim is one-shot: the next Y home applies
    it and clears it. (Which motor moves needs the real board: the bench test.)"""
    s = Sim(prog)
    try:
        out = s.cmd("M119")
        ym = [re.search(r"^y_min: (\w+)", l) for l in out]
        y2 = [re.search(r"^y2_min: (\w+)", l) for l in out]
        ym = next((m.group(1) for m in ym if m), None)
        y2 = next((m.group(1) for m in y2 if m), None)
        check("M119: y2_min reads the Y switch alike (%s/%s)" % (ym, y2), ym is not None and ym == y2, repr(out[:-1]))
        out = s.cmd("M666")
        check("M666 answers (dual Y endstops compiled in)", not any("Unknown command" in l for l in out), repr(out[:-1]))
        out = s.cmd("M666 Y50")
        check("M666 Y50 echoes the clamp to 5", any(l.startswith("echo:M666 Y5") for l in out), repr(out[:-1]))
        out = s.cmd("M666")
        check("M666 Y50 is held to 5", any(re.search(r"\bY5\.00\b", l) for l in out), repr(out[:-1]))
        s.cmd("M666 Y-50")
        out = s.cmd("M666")
        check("M666 Y-50 is held to -5", any(re.search(r"\bY-5\.00\b", l) for l in out), repr(out[:-1]))
        s.cmd("M666 Y0.5")
        s.cmd("G28 Y", 60)
        out = s.cmd("M666")
        check("one-shot: after G28 Y the trim reads 0", any(re.search(r"\bY0\.00\b", l) for l in out), repr(out[:-1]))
        s.cmd("M666 Y0.5")
        s.cmd("M666 Y0")
        out = s.cmd("M666")
        check("M666 Y0 clears it", any(re.search(r"\bY0\.00\b", l) for l in out), repr(out[:-1]))
    finally:
        s.close()


def main():
    prog = sys.argv[1]
    for t in (t_caps, t_disarmed_no_trip, t_trip_on_silence, t_busy_holds,
              t_planned_moves_do_not_hold, t_kill_path, t_restart_after_silent_trip,
              t_line_at_trip_cancels_restart, t_line_during_raise_cancels_restart, t_host_line_cancels_restart,
              t_disarm_cancels_restart, t_no_travel_z_holds, t_untrusted_energised_z_holds,
              t_z_driver_off_restarts_without_raise, t_stop_clears_the_raise, t_z_out_of_range_refused,
              t_dual_y_m666):
        print("== %s" % t.__name__, flush=True)
        try:
            t(prog)
        except Exception as e:  # report and continue
            check(t.__name__ + " raised", False, repr(e))
    bad = [r for r in RESULTS if not r[1]]
    print("\n%d checks, %d failed" % (len(RESULTS), len(bad)))
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
