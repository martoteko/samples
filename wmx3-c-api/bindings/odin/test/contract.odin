package main

import "../wmx"

main :: proc() {
    assert(wmx.abi_version() == 1)
    _, err := wmx.read_batch(nil, nil)
    assert(err == .Argument)
    message: [1]u8
    assert(wmx.error_message(65616, &message[0], 1) != .None)
}
