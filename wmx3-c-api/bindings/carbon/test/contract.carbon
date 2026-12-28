import library "wmx";
import Cpp library "wmx3c.h";

fn Run() -> i32 {
    if (Cpp.wmx3c_abi_version() != 1) { return 1; }
    let idle: WaitResult = DecodeWait(0);
    let busy: WaitResult = DecodeWait(65616);
    let failure: WaitResult = DecodeWait(-1);
    if (not idle.idle or idle.error != 0) { return 2; }
    if (busy.idle or busy.error != 0) { return 3; }
    if (failure.idle or failure.error != -1) { return 4; }
    return 0;
}
