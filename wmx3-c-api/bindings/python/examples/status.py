#!/usr/bin/env python3
"""Read the command and feedback positions without issuing motion commands."""
import sys

from wmx3c import Device

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: status.py SDK_DIR")
    with Device(sys.argv[1]) as dev:
        axis = dev.get_axis_status(0)
        print(f"axis 0 command={axis.command_position} actual={axis.actual_position}")
