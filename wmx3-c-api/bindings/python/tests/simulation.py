#!/usr/bin/env python3
"""Log lifetime test on a dedicated idle Simulation engine."""
import sys

import wmx3c as wmx


class Abort(Exception):
    pass


def run(path):
    with wmx.Device(path) as dev:
        if dev.get_status()[0].engine_state == wmx.ENGINE_COMMUNICATING:
            raise RuntimeError("Simulation already in use")
        try:
            dev.start_communication()
            try:
                with dev.recording(0, 1) as old:
                    batches = old.batches()
                    raise Abort
            except Abort:
                pass
            with dev.recording(0, 1) as current:
                old.close()
                try:
                    next(batches)
                except RuntimeError as exc:
                    if str(exc) != "recording is not active":
                        raise
                else:
                    raise AssertionError("stale iterator read a new log")
                current.stop()
                list(current.batches())
        finally:
            dev.stop_communication()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: simulation.py SDK_DIR")
    run(sys.argv[1])
    print("Python exception and log PASS")
