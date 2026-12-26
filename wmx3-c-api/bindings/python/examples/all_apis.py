#!/usr/bin/env python3
"""Exercise the complete C ABI on an idle, dedicated WMX3 Simulation engine."""
import sys
from contextlib import ExitStack
from time import monotonic, sleep

import wmx3c as wmx

AXIS = 1
PROFILE = wmx.Profile(velocity=1000, acceleration=10000, deceleration=10000)


def wait_for(dev, label, ready):
    # The status snapshot can lag the command result by a cycle.
    deadline = monotonic() + 1
    while monotonic() < deadline:
        sleep(0.005)
        state = dev.get_axis_status(AXIS)
        if ready(state):
            return state
    raise TimeoutError(f"Waiting for {label}")


def at_position(dev, target):
    wait_for(dev, f"Idle at {target}", lambda s: (
        s.op_state == wmx.AXIS_IDLE and abs(s.command_position - target) < 1e-6
    ))


def digital_io(dev):
    if dev.read_input_bit(0, 0) != bool(dev.read_input_byte(0) & 1):
        raise RuntimeError("Input bit mismatch")
    saved = dev.read_output_byte(0)
    try:
        dev.write_output_byte(0, 0x40)
        dev.write_output_bit(0, 2, True)
        for _ in range(200):
            sleep(0.005)
            if dev.read_output_byte(0) == 0x44 and dev.read_output_bit(0, 2):
                print("I/O: output byte 0 = 0x44")
                return
        raise RuntimeError("Output mismatch")
    finally:
        dev.write_output_byte(0, saved)


def record_move(dev, start):
    total = 0
    previous = None
    dev.log_start(0, AXIS)
    try:
        dev.move_relative(AXIS, 200, PROFILE)
        deadline = monotonic() + 5
        stopped = False
        while not stopped:
            # A short timeout leaves motion active. Drain before waiting again.
            try:
                dev.wait(AXIS, 20)
            except wmx.WmxError as error:
                if error.code != wmx.WAIT_TIMEOUT:
                    raise
            else:
                dev.log_stop()
                stopped = True

            while True:
                if monotonic() >= deadline:
                    raise TimeoutError("Move or log drain timed out")
                samples, overflow = dev.log_read()
                if overflow:
                    raise RuntimeError("Log overflow")
                if not samples:
                    break
                for sample in samples:
                    if previous is not None and sample.cycle != previous + 1:
                        raise RuntimeError("Missing log cycle")
                    previous = sample.cycle
                    total += 1
    finally:
        dev.log_close()
    if not total:
        raise RuntimeError("Empty log")
    at_position(dev, start + 200)
    print(f"Relative +200: {total} consecutive samples")


def motion(dev):
    dev.clear_axis_alarm(AXIS)
    dev.clear_amp_alarm(AXIS)
    dev.set_servo(AXIS, True)
    wait_for(dev, "servo on", lambda s: s.servo_on and not s.amp_alarm)
    dev.home(AXIS)
    dev.wait(AXIS)
    home = wait_for(dev, "home", lambda s: s.home_done and s.op_state == wmx.AXIS_IDLE)
    if home.home_error:
        raise RuntimeError(f"Home error {home.home_error}")
    start = home.command_position
    print(f"Home: {start:.3f}")
    record_move(dev, start)

    dev.jog(AXIS, wmx.Profile(-200, 10000, 10000))
    wait_for(dev, "negative jog", lambda s: s.command_velocity < 0)
    dev.stop(AXIS)
    dev.wait(AXIS)
    dev.move_absolute(AXIS, start, PROFILE)
    sleep(0.005)
    dev.pause(AXIS)
    wait_for(dev, "pause", lambda s: s.motion_paused and s.command_velocity == 0)
    dev.resume(AXIS)
    dev.wait(AXIS)
    at_position(dev, start)
    print("Jog, stop, pause, resume and return: OK")


def run(path):
    version = wmx.abi_version()
    print(f"ABI {version}, wait timeout: {wmx.error_message(wmx.WAIT_TIMEOUT)}")
    with wmx.Device(path) as dev, ExitStack() as cleanup:
        status, _ = dev.get_status()
        if status.engine_state == wmx.ENGINE_COMMUNICATING:
            raise RuntimeError("Simulation already communicating")
        # Even a timed-out start request may take effect.
        cleanup.callback(dev.stop_communication)
        dev.start_communication()
        status, axes = dev.get_status([AXIS, 0])
        if status.engine_state != wmx.ENGINE_COMMUNICATING or status.emergency_stop:
            raise RuntimeError("Expected communication without an emergency stop")
        if axes[0].servo_on or axes[0].op_state != wmx.AXIS_IDLE:
            raise RuntimeError("Expected idle axis 1 with servo off")
        digital_io(dev)
        cleanup.callback(dev.set_servo, AXIS, False)
        try:
            motion(dev)
        except BaseException:
            cleanup.callback(dev.wait, AXIS)
            cleanup.callback(dev.stop, AXIS)
            raise
    print("PASS")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: all_apis.py SDK_DIR")
    run(sys.argv[1])
