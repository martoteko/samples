import wmx;
import core.time : usecs;
import std.exception : assertThrown;

void main() {
    assert(wmx3c_abi_version() == 1);
    auto axis = Axis(null, 1);
    assertThrown!Exception(axis.wait(1500.usecs));
    assertThrown!Exception(readLog(null, null));
    try {
        check(-1);
        assert(false);
    } catch (Failure e) {
        assert(e.code == -1);
    }
}
