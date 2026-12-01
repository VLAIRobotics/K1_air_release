#!/usr/bin/env python3
"""Hold only waist Pitch near its existing encoder zero using the bundled SDK."""

import argparse
import fcntl
import math
import struct
import sys
import time

import k1_head_waist_can as sdk


CAN_INTERFACE = "can1"
LOCK_PATH = "/tmp/k1-can1-waist-09-0a.lock"
KP, KD = 500.0, 5.0
MAX_SPEED_DEG_S = 20.0
PERIOD = 1.0 / 500.0
ACCEL_TIMEOUT = 0.1
FF_SLEW_NM_S = 100.0


class AccelerationFeedforward:
    """Receive only; pair the optional 0x518/0x519 IMU extension by sequence."""

    def __init__(self, bus, gain, limit, slew=FF_SLEW_NM_S):
        self.bus, self.gain, self.limit = bus, gain, limit
        self.slew = slew
        self.frames = {}
        self.last_seq = self.last_tick = None
        self.received = -math.inf
        self.ax = math.nan
        self.torque = 0.0
        self.state = "waiting"

    def update(self, now, wall, dt, active=True):
        try:
            # Bounded, non-blocking receive; the filtered stream is about 400 frames/s.
            for _ in range(32):
                msg = self.bus.recv(0.0)
                if msg is None:
                    break
                if (msg.is_error_frame or msg.is_remote_frame or msg.is_extended_id or
                        msg.is_fd or len(msg.data) != 8 or
                        msg.arbitration_id not in (0x518, 0x519)):
                    continue
                self.frames[msg.arbitration_id] = (bytes(msg.data), now, msg.timestamp)
                if len(self.frames) != 2:
                    continue
                data, data_time, data_wall = self.frames[0x518]
                meta, meta_time, meta_wall = self.frames[0x519]
                tick, seq, flags, version = struct.unpack("<IHBB", meta)
                if struct.unpack_from("<H", data, 6)[0] != seq:
                    continue
                self.frames.clear()
                # Also check kernel receive times so a queued old pair is not fresh.
                if (version != 1 or flags & 0x0F != 0x0F or flags & 0x10 or
                        max(now - data_time, now - meta_time) > ACCEL_TIMEOUT or
                        not all(math.isfinite(t) and -ACCEL_TIMEOUT <= wall - t <= ACCEL_TIMEOUT
                                for t in (data_wall, meta_wall))):
                    self.ax, self.state = math.nan, "invalid"
                    continue
                if self.last_seq is not None and not 0 < (seq - self.last_seq) % 65536 < 32768:
                    continue
                # Repeated sample timestamps must not renew freshness. A reset
                # requires restarting this test; unsigned subtraction allows wrap.
                if self.last_tick is not None and not 0 < (tick - self.last_tick) % 2**32 < 2**31:
                    continue
                self.last_seq, self.last_tick = seq, tick
                self.ax = struct.unpack_from("<h", data)[0] / 1000.0
                age = max(now - data_time, now - meta_time, wall - data_wall, wall - meta_wall, 0.0)
                self.received, self.state = now - age, "fresh"
        except Exception:
            # An IMU receive failure cancels only FF, not the existing PD hold.
            self.ax, self.state = math.nan, "rx-error"
        if now - self.received > ACCEL_TIMEOUT and self.state == "fresh":
            self.ax, self.state = math.nan, "stale"
        if not active or not math.isfinite(self.ax):
            self.torque = 0.0
        else:
            target = max(-self.limit, min(self.limit, self.gain * self.ax))
            step = self.slew * min(max(dt, 0.0), 0.1)
            self.torque += max(-step, min(step, target - self.torque))
        return self.torque


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--accel-gain", type=float, default=0.0,
                        help="FF gain in Nm/(m/s^2); default 0 keeps the original PD-only test")
    parser.add_argument("--ff-limit", type=float, default=1.0, help="FF-only torque limit in Nm")
    parser.add_argument("--ff-slew", type=float, default=FF_SLEW_NM_S,
                        help="FF torque rate limit in Nm/s; default 100")
    parser.add_argument("--accel-can", default="can2", help="IMU telemetry interface; receive only")
    args = parser.parse_args(argv)
    if not math.isfinite(args.accel_gain) or not math.isfinite(args.ff_limit) or args.ff_limit <= 0:
        parser.error("gain must be finite and FF limit must be finite and positive")
    if not math.isfinite(args.ff_slew) or args.ff_slew <= 0:
        parser.error("FF slew must be finite and positive")
    xarm = None
    enabled = False
    accel = None
    print("Pitch only: can1, TX=0x00A, RX=0x01A; Kp=500, Kd=5.", flush=True)
    print("Moves from the measured pose toward 0 deg, then keeps holding. No Yaw commands.", flush=True)
    print("Support the waist before Ctrl+C: exit requests Pitch disable and it may sag.", flush=True)
    if args.accel_gain:
        print(f"IMU FF: receive-only {args.accel_can}, gain={args.accel_gain:+g} Nm/(m/s^2), "
              f"limit=+/-{args.ff_limit:g} Nm, timeout={ACCEL_TIMEOUT:g}s, "
              f"slew={args.ff_slew:g} Nm/s; active after zero-target ramp.", flush=True)
    try:
        with open(LOCK_PATH, "a+") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            try:
                if args.accel_gain:
                    import can
                    bus = can.interface.Bus(channel=args.accel_can, interface="socketcan",
                                            receive_own_messages=False,
                                            can_filters=[{"can_id": i, "can_mask": 0x7FF,
                                                          "extended": False}
                                                         for i in (0x518, 0x519)])
                    accel = AccelerationFeedforward(bus, args.accel_gain, args.ff_limit, args.ff_slew)
                xarm = sdk.XArm(CAN_INTERFACE, True)
                xarm.init_arm_motors([sdk.MotorType.DM10422P], [0x0A], [0x1A])
                xarm.set_callback_mode_all(sdk.CallbackMode.STATE)
                arm = xarm.get_arm()
                for _ in range(100):
                    xarm.refresh_all()
                    time.sleep(0.01)
                    xarm.recv_all(0)
                    motor = arm.get_motors()[0]
                    if motor.get_state_tmos() or motor.get_state_trotor():
                        break
                else:
                    raise RuntimeError("No Pitch feedback; no enable sent")

                command = math.degrees(motor.get_position())
                if not math.isfinite(command) or not -50.0 <= command <= 50.0:
                    raise RuntimeError(f"Initial Pitch outside existing startup limits: {command}")
                arm.mit_control_one(0, sdk.MITParam(0.0, 0.0, math.radians(command), 0.0, 0.0))
                enabled = True
                xarm.enable_all()  # This instance contains only Pitch, not Yaw.
                arm.mit_control_one(0, sdk.MITParam(KP, KD, math.radians(command), 0.0, 0.0))

                last = next_tick = time.monotonic()
                while True:
                    now = time.monotonic()
                    dt = now - last
                    step = MAX_SPEED_DEG_S * min(dt, 0.1)
                    last = now
                    command = math.copysign(max(0.0, abs(command) - step), command)
                    ff = accel.update(now, time.time(), dt, command == 0.0) if accel else 0.0
                    arm.mit_control_one(0, sdk.MITParam(KP, KD, math.radians(command), 0.0, ff))
                    xarm.refresh_all()
                    xarm.recv_all(0)
                    next_tick = max(next_tick + PERIOD, time.monotonic())
                    time.sleep(max(0.0, next_tick - time.monotonic()))
            finally:
                try:
                    if xarm is not None and enabled:
                        xarm.disable_all()
                        print("Pitch disable requested; verify actual stop/disable.", flush=True)
                finally:
                    if accel is not None:
                        accel.bus.shutdown()
    except KeyboardInterrupt:
        return 0
    except Exception as error:
        print(f"[ERROR] {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
