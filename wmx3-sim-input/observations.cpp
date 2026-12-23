#include "harness.hpp"

void add_observations(Catalog& catalog) {
    for (const bool bulk : {false, true}) {
        catalog[bulk ? "inject-batch" : "inject-sequence"] = {1, [=](Session& s) {
            simuApi::SimuMasterInfo original;
            check(s.simu.GetMasterInfo(&original), "GetMasterInfo");
            s.restore_input = [&s, original] {
                for (int bit = 0; bit < 2; ++bit) {
                    const int mask = 1 << bit;
                    check(original.ioData.inputFlag[0] & mask
                        ? s.simu.SetInBit(0, bit, (original.ioData.input[0] & mask) != 0)
                        : s.simu.ClearInBit(0, bit), "Restore input");
                }
            };
            s.must("SetInBit(0,0,0)", [&] { return s.simu.SetInBit(0, 0, 0); });
            s.must("SetInBit(0,1,0)", [&] { return s.simu.SetInBit(0, 1, 0); });
            std::this_thread::sleep_for(30ms);
            if (bulk) {
                int bytes[] = {0, 0};
                int bits[] = {0, 1};
                unsigned char values[] = {1, 1};
                s.must("SetInBits", [&] { return s.simu.SetInBits(bytes, bits, values, 2); });
            } else {
                s.must("SetInBit(0,0,1)", [&] { return s.simu.SetInBit(0, 0, 1); });
                // Model an application which produces its two input signals in separate passes.
                std::this_thread::sleep_for(12ms);
                s.must("SetInBit(0,1,1)", [&] { return s.simu.SetInBit(0, 1, 1); });
            }
        }};
    }
}

