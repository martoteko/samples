library "wmx";

// Keep C++ types local to the importing file on this Carbon nightly.
alias WaitResult = {.idle: bool, .error: i32};

fn DecodeWait(code: i32) -> WaitResult {
    if (code == 65616) { return {.idle = false, .error = 0}; }
    return {.idle = code == 0, .error = code};
}
