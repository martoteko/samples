// Generated from the ladder program by `wmx3-ladder header`. Do not edit.
#pragma once

namespace tags {
struct Block { unsigned at, size; };
struct Bit { unsigned offset, bit; };
struct Int { unsigned offset; };

// Offsets are from the start of the block. Bytes 0 to 3 are the update number.
namespace to_machine {
constexpr Block block{2048, 16};
constexpr Bit MOVE_REQ{4, 0};
constexpr Bit MACHINE_RESET{4, 1};
constexpr Int TARGET{8};
constexpr Int SPEED{12};
}  // namespace to_machine

namespace from_machine {
constexpr Block block{2112, 16};
constexpr Bit READY{4, 0};
constexpr Bit BUSY{4, 1};
constexpr Bit MOVE_DONE{4, 2};
constexpr Bit MACHINE_ERROR{4, 3};
constexpr Int ERROR_CODE{8};
constexpr Int POSITION{12};
}  // namespace from_machine

}  // namespace tags
