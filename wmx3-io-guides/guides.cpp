// Observations behind the I/O and user memory guides on teko.tokyo.
// Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]
#include <ApiBufferApi.h>
#include <EventApi.h>
#include <IOApi.h>
#include <LogApi.h>
#include <SimuApi.h>
#include <UserMemoryApi.h>
#include <WMX3Api.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
namespace fs = std::filesystem;

namespace {
constexpr unsigned timeout_ms = 5000;

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

// A log setting is applied on the next communication cycle. Until then, calls on that channel return this code.
template <class Call>
int settled(Call call) {
    const auto deadline = Clock::now() + 1s;
    int code;
    while ((code = call()) == ErrorCode::PrevSettingsBeingApplied && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    return code;
}

// One connection to the engine.
struct Device {
    WMX3Api api;
    IO io{&api};
    UserMemory memory{&api};
    explicit Device(const std::string& sdk) { check(api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice"); }
    ~Device() { api.CloseDevice(); }
};

struct Session : Device {
    Log log{&api};
    EventControl event{&api};
    ApiBuffer buffer{&api};
    simuApi::Simu simu{&api};
    std::string sdk;
    fs::path out;

    Session(const std::string& sdk, const fs::path& out) : Device(sdk), sdk(sdk), out(out) {
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        for (int i = 0; i < modules.numOfModule; ++i) {
            const auto& m = modules.modules[i];
            if (m.type == ModuleType::Platform && m.id != ModuleId::SimuPlatform)
                throw std::runtime_error("Only Simulation is supported");
        }
        if (status().state == EngineState::Communicating) throw std::runtime_error("Found an existing communication session");
    }
    ~Session() { api.StopCommunication(timeout_ms); }
    EngineStatus status() {
        EngineStatus s;
        check(api.GetEngineStatus(&s), "GetEngineStatus");
        return s;
    }
    void start() { check(api.StartCommunication(timeout_ms), "StartCommunication"); }
    void stop() { check(api.StopCommunication(timeout_ms), "StopCommunication"); }
    int out_byte(int address) {
        unsigned char value = 0;
        check(io.GetOutByte(address, &value), "GetOutByte");
        return value;
    }
    int in_byte(int address) {
        unsigned char value = 0;
        check(io.GetInByte(address, &value), "GetInByte");
        return value;
    }
};

std::ofstream create(const Session& s, const std::string& name) {
    std::ofstream file(s.out / name);
    if (!file) throw std::runtime_error("Cannot write " + name);
    return file;
}

double us(Clock::duration time) { return std::chrono::duration<double, std::micro>(time).count(); }

double median_us(const std::string& name, const std::function<int()>& call, std::ofstream& file, int calls = 2000) {
    std::vector<double> times;
    for (int i = 0; i < calls; ++i) {
        const auto before = Clock::now();
        const int code = call();
        times.push_back(us(Clock::now() - before));
        check(code, name);
    }
    std::sort(times.begin(), times.end());
    const double median = times[calls / 2], p99 = times[calls * 99 / 100];
    file << name << ',' << calls << ',' << std::fixed << std::setprecision(2) << median << ',' << p99 << '\n';
    std::cout << "  " << name << ": median " << median << " us, p99 " << p99 << " us\n";
    return median;
}

// ---------------------------------------------------------------- digital

// Records output bytes 0 to 3 and input bytes 0 to 1 on every cycle while the action runs.
struct Recorder {
    Session& s;
    static constexpr unsigned channel = 0;
    struct Row { long long cycle; int out[4], in[2]; };
    std::vector<Row> rows;
    std::unique_ptr<IOLogOutput> data = std::make_unique<IOLogOutput>();
    bool overflow = false;

    explicit Recorder(Session& s) : s(s) {
        IOLogInput input;
        input.outputIOAddress[0] = IOAddress(0, 0, 32);
        input.outputSize = 1;
        input.inputIOAddress[0] = IOAddress(0, 0, 16);
        input.inputSize = 1;
        MemoryLogOptions options;
        options.bufferExpandFactor = 5;
        check(settled([&] { return s.log.OpenMemoryLogBuffer(channel); }), "OpenMemoryLogBuffer");
        check(settled([&] { return s.log.SetMemoryLogOption(channel, &options); }), "SetMemoryLogOption");
        check(settled([&] { return s.log.SetMemoryLog(channel, &input); }), "SetMemoryLog");
        check(settled([&] { return s.log.StartMemoryLog(channel); }), "StartMemoryLog");
        std::this_thread::sleep_for(20ms);
    }
    void read() {
        LogOutput* outputs[] = {data.get()};
        do {
            check(settled([&] { return s.log.GetMemoryLogData(channel, outputs, 1); }), "GetMemoryLogData");
            overflow = overflow || data->overflowFlag;
            for (unsigned i = 0; i < data->count; ++i) {
                Row row{data->cycleCounter[i], {}, {}};
                for (int b = 0; b < 4; ++b) row.out[b] = static_cast<unsigned char>(data->output[i][b]);
                for (int b = 0; b < 2; ++b) row.in[b] = static_cast<unsigned char>(data->input[i][b]);
                rows.push_back(row);
            }
        } while (data->count != 0);
    }
    void finish() {
        check(settled([&] { return s.log.StopMemoryLog(channel); }), "StopMemoryLog");
        std::this_thread::sleep_for(20ms);
        read();
        check(settled([&] { return s.log.CloseMemoryLogBuffer(channel); }), "CloseMemoryLogBuffer");
        if (overflow) throw std::runtime_error("The memory log overflowed");
    }
};

void digital(Session& s) {
    std::cout << "digital\n";
    s.start();
    auto& io = s.io;
    unsigned char zeros[64] = {}, bytes[64];
    check(io.SetOutBytes(0, 64, zeros), "clear outputs");

    // The time of one call, seen from the application.
    {
        auto file = create(s, "digital-call-time.csv");
        file << "call,calls,median_us,p99_us\n";
        unsigned char one;
        median_us("GetInBit", [&] { return io.GetInBit(0, 0, &one); }, file);
        median_us("GetInBitEx", [&] { return io.GetInBitEx(0, 0, &one); }, file);
        median_us("GetInBit x 16", [&] { int code = 0; for (int i = 0; i < 16; ++i) code |= io.GetInBit(i / 8, i % 8, &one); return code; }, file);
        median_us("GetInBytes(2)", [&] { return io.GetInBytes(0, 2, bytes); }, file);
        median_us("GetInBytes(64)", [&] { return io.GetInBytes(0, 64, bytes); }, file);
        median_us("GetInBytesEx(2)", [&] { return io.GetInBytesEx(0, 2, bytes); }, file);
        median_us("SetOutBit", [&] { return io.SetOutBit(10, 0, 1); }, file);
        median_us("SetOutBitEx", [&] { return io.SetOutBitEx(10, 0, 1); }, file);
        check(io.SetOutByte(10, 0), "clear");
    }

    // Two outputs written one by one or together: on how many cycles is only one of them on?
    {
        struct Case { const char* name; std::function<void(unsigned char)> write; };
        int addresses[] = {0, 1}, bits[] = {0, 0};
        const std::vector<Case> cases = {
            {"SetOutBit x 2", [&](unsigned char v) { check(io.SetOutBit(0, 0, v), "SetOutBit"); check(io.SetOutBit(1, 0, v), "SetOutBit"); }},
            {"SetOutBits", [&](unsigned char v) { unsigned char d[] = {v, v}; check(io.SetOutBits(addresses, bits, d, 2), "SetOutBits"); }},
            {"SetOutBytes", [&](unsigned char v) { unsigned char d[] = {v, v}; check(io.SetOutBytes(0, 2, d), "SetOutBytes"); }},
            {"SetOutBitEx x 2", [&](unsigned char v) { check(io.SetOutBitEx(0, 0, v), "SetOutBitEx"); check(io.SetOutBitEx(1, 0, v), "SetOutBitEx"); }},
            {"SetOutBitsEx", [&](unsigned char v) { unsigned char d[] = {v, v}; check(io.SetOutBitsEx(addresses, bits, d, 2), "SetOutBitsEx"); }},
        };
        auto file = create(s, "digital-together.csv");
        file << "write,changes,split\n";
        auto trace = create(s, "digital-together-trace.csv");
        trace << "write,cycle_from_change,byte0,byte1\n";
        for (const auto& c : cases) {
            Recorder recorder(s);
            constexpr int changes = 500;
            for (int i = 0; i < changes; ++i) {
                c.write(i % 2 == 0);
                std::this_thread::sleep_for(3ms + std::chrono::microseconds(i * 37 % 1000));
                if (i % 20 == 0) recorder.read();
            }
            recorder.finish();
            check(io.SetOutBytes(0, 2, zeros), "clear");
            int seen = 0, split = 0;
            size_t example = 0;  // The first split change from off to on, or the first change if none was split.
            for (size_t i = 1; i < recorder.rows.size(); ++i) {
                const auto &a = recorder.rows[i - 1], &b = recorder.rows[i];
                const bool full = b.out[0] == b.out[1];
                if (full && (a.out[0] != b.out[0] || a.out[1] != b.out[1])) ++seen;
                if (!full) ++split;
                if (!full && a.out[0] == 0 && a.out[1] == 0 && (example == 0 || recorder.rows[example].out[1] == 1)) example = i;
                if (example == 0 && b.out[0] == 1 && a.out[0] == 0) example = i;
            }
            for (size_t i = example - 3; i <= example + 4; ++i) {
                const auto& r = recorder.rows.at(i);
                trace << c.name << ',' << r.cycle - recorder.rows[example].cycle << ',' << r.out[0] << ',' << r.out[1] << '\n';
            }
            file << c.name << ',' << seen << ',' << split << '\n';
            std::cout << "  " << c.name << ": " << seen << " changes, " << split << " cycles with one output only\n";
        }
    }

    // Lost updates: two applications own different bits of one byte.
    {
        struct Case { const char* name; std::function<int(IO&, int, unsigned char)> write; bool own_byte = false; };
        const std::vector<Case> cases = {
            {"GetOutByte + SetOutByte", [](IO& io, int bit, unsigned char v) {
                 unsigned char byte = 0;
                 if (const int code = io.GetOutByte(20, &byte)) return code;
                 return int(io.SetOutByte(20, static_cast<unsigned char>(v ? byte | 1 << bit : byte & ~(1 << bit))));
             }},
            {"SetOutBit", [](IO& io, int bit, unsigned char v) { return int(io.SetOutBit(20, bit, v)); }},
            {"SetOutBitEx", [](IO& io, int bit, unsigned char v) { return int(io.SetOutBitEx(20, bit, v)); }},
            {"SetOutBit, one byte each", [](IO& io, int bit, unsigned char v) { return int(io.SetOutBit(20 + bit, 0, v)); }, true},
            {"SetOutBitEx, one byte each", [](IO& io, int bit, unsigned char v) { return int(io.SetOutBitEx(20 + bit, 0, v)); }, true},
        };
        auto file = create(s, "digital-shared-byte.csv");
        file << "write,writes,lost\n";
        for (const auto& c : cases) {
            Device first(s.sdk), second(s.sdk);
            std::atomic<int> lost{0}, failed{0}, ready{0};
            constexpr int writes = 10000;
            const auto work = [&](IO& io, int bit) {
                ++ready;
                while (ready < 2) {}
                for (int i = 0; i < writes; ++i) {
                    const unsigned char wanted = i % 2 == 0;
                    unsigned char value = !wanted;
                    if (c.write(io, bit, wanted) != 0 || io.GetOutBitEx(c.own_byte ? 20 + bit : 20, c.own_byte ? 0 : bit, &value) != 0) ++failed;
                    lost += value != wanted;
                }
            };
            std::thread a(work, std::ref(first.io), 0), b(work, std::ref(second.io), 1);
            a.join();
            b.join();
            if (failed) throw std::runtime_error("A shared byte write failed");
            file << c.name << ',' << 2 * writes << ',' << lost << '\n';
            std::cout << "  two applications, " << c.name << ": " << lost << " of " << 2 * writes << " writes lost\n";
        }
        check(io.SetOutBytes(20, 2, zeros), "clear");
    }

    // Return values.
    {
        unsigned char v = 0;
        auto file = create(s, "digital-errors.csv");
        file << "call,return_code\n";
        const auto report = [&](const std::string& call, int code) {
            file << '"' << call << "\"," << code << '\n';
            char text[256] = "";
            IO::ErrorToString(code, text, sizeof text);
            std::cout << "  " << call << " -> " << code << ' ' << text << '\n';
        };
        report("GetInBit(0, 8)", io.GetInBit(0, 8, &v));
        report("GetInBitEx(0, 8)", io.GetInBitEx(0, 8, &v));
        report("GetInByte(7999)", io.GetInByte(7999, &v));
        report("GetInByte(8000)", io.GetInByte(8000, &v));
        report("GetInByte(-1)", io.GetInByte(-1, &v));
        report("GetInBytes(7999, 2)", io.GetInBytes(7999, 2, bytes));
        report("GetInBytesEx(7999, 2)", io.GetInBytesEx(7999, 2, bytes));
        report("GetInBytes(0, 0)", io.GetInBytes(0, 0, bytes));
        report("SetOutBit(0, 0, 2)", io.SetOutBit(0, 0, 2));
        std::cout << "  byte 0 after SetOutBit(0, 0, 2): " << s.out_byte(0) << '\n';
        check(io.SetOutByte(0, 0), "clear");
        Device closed(s.sdk);
        closed.api.CloseDevice();
        report("GetInByte on a closed device", closed.io.GetInByte(0, &v));
        report("GetInByteEx on a closed device", closed.io.GetInByteEx(0, &v));
    }

    // SetOutByte replaces all eight bits. SetOutBits leaves the others.
    check(io.SetOutByte(0, 0x80), "lamp");
    check(io.SetOutByte(0, 0x03), "SetOutByte");
    std::cout << "  0x80, then SetOutByte(0x03): " << s.out_byte(0) << '\n';
    check(io.SetOutByte(0, 0x80), "lamp");
    {
        int a[] = {0, 0}, b[] = {0, 1};
        unsigned char d[] = {1, 1};
        check(io.SetOutBits(a, b, d, 2), "SetOutBits");
    }
    std::cout << "  0x80, then SetOutBits(bits 0 and 1): " << s.out_byte(0) << '\n';
    check(io.SetOutByte(0, 0), "clear");

    // Recording an API buffer: is the call kept for later or executed at once?
    check(s.buffer.CreateApiBuffer(0, 1, SizeUnit::Megabyte), "CreateApiBuffer");
    check(s.buffer.StartRecordBufferChannel(0), "StartRecordBufferChannel");
    const int normal = io.SetOutBit(0, 0, 1), fast = io.SetOutBitEx(0, 1, 1);
    unsigned char now = 0;
    check(io.GetOutByteEx(0, &now), "GetOutByteEx");
    check(s.buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
    constexpr unsigned buffer_channel = 0;
    std::cout << "  while recording: SetOutBit " << normal << ", SetOutBitEx " << fast << ", byte " << int(now);
    check(s.buffer.Execute(buffer_channel), "Execute");
    std::this_thread::sleep_for(50ms);
    std::cout << ", after Execute " << s.out_byte(0) << '\n';
    s.buffer.Halt(buffer_channel);
    check(s.buffer.FreeApiBuffer(0), "FreeApiBuffer");

    // How long does an output stay?
    check(io.SetOutByte(0, 0), "clear");
    {
        Device other(s.sdk);
        check(other.io.SetOutByte(0, 0x05), "SetOutByte");
    }
    std::cout << "  the writer closed its device: " << s.out_byte(0);
    s.stop();
    std::cout << ", communication stopped: " << s.out_byte(0);
    check(io.SetOutBit(0, 1, 1), "SetOutBit while stopped");
    std::cout << ", written while stopped: " << s.out_byte(0);
    s.start();
    std::this_thread::sleep_for(20ms);
    std::cout << ", restarted: " << s.out_byte(0) << '\n';

    // An operator panel: the lamp follows two inputs.
    int a[] = {0, 1}, b[] = {0, 3};
    unsigned char on[] = {1, 1}, off[] = {0, 0};
    check(s.simu.SetInBits(a, b, on, 2), "SetInBits");
    std::this_thread::sleep_for(20ms);
    unsigned char in[2];
    check(io.GetInBytes(0, 2, in), "GetInBytes");
    std::cout << "  inputs 0.0 and 1.3: " << int(in[0]) << ", " << int(in[1]) << '\n';
    check(s.simu.SetInBits(a, b, off, 2), "SetInBits");
    std::this_thread::sleep_for(20ms);
    check(s.simu.ClearInBits(a, b, 2), "ClearInBits");
    check(io.SetOutBytes(0, 64, zeros), "clear");
    s.stop();
}

// ---------------------------------------------------------------- analog

void analog(Session& s) {
    std::cout << "analog\n";
    s.start();
    auto& io = s.io;
    auto file = create(s, "analog-types.csv");
    file << "space,address,bytes,char,uchar,short,ushort,int,uint,ex_equal\n";
    const auto read = [&](bool input, int address, const std::string& bytes) {
        char c = 0, cx = 0; unsigned char uc = 0, ucx = 0; short h = 0, hx = 0; unsigned short uh = 0, uhx = 0; int i = 0, ix = 0; unsigned u = 0, ux = 0;
        if (input) {
            check(io.GetInAnalogDataChar(address, &c), "char"); check(io.GetInAnalogDataUChar(address, &uc), "uchar");
            check(io.GetInAnalogDataShort(address, &h), "short"); check(io.GetInAnalogDataUShort(address, &uh), "ushort");
            check(io.GetInAnalogDataInt(address, &i), "int"); check(io.GetInAnalogDataUInt(address, &u), "uint");
            check(io.GetInAnalogDataCharEx(address, &cx), "char"); check(io.GetInAnalogDataUCharEx(address, &ucx), "uchar");
            check(io.GetInAnalogDataShortEx(address, &hx), "short"); check(io.GetInAnalogDataUShortEx(address, &uhx), "ushort");
            check(io.GetInAnalogDataIntEx(address, &ix), "int"); check(io.GetInAnalogDataUIntEx(address, &ux), "uint");
        } else {
            check(io.GetOutAnalogDataChar(address, &c), "char"); check(io.GetOutAnalogDataUChar(address, &uc), "uchar");
            check(io.GetOutAnalogDataShort(address, &h), "short"); check(io.GetOutAnalogDataUShort(address, &uh), "ushort");
            check(io.GetOutAnalogDataInt(address, &i), "int"); check(io.GetOutAnalogDataUInt(address, &u), "uint");
            check(io.GetOutAnalogDataCharEx(address, &cx), "char"); check(io.GetOutAnalogDataUCharEx(address, &ucx), "uchar");
            check(io.GetOutAnalogDataShortEx(address, &hx), "short"); check(io.GetOutAnalogDataUShortEx(address, &uhx), "ushort");
            check(io.GetOutAnalogDataIntEx(address, &ix), "int"); check(io.GetOutAnalogDataUIntEx(address, &ux), "uint");
        }
        const bool same = c == cx && uc == ucx && h == hx && uh == uhx && i == ix && u == ux;
        std::ostringstream line;
        line << (input ? "in" : "out") << ',' << address << ',' << bytes << ',' << int(static_cast<signed char>(c)) << ',' << int(uc) << ',' << h << ',' << uh << ',' << i << ',' << u << ',' << same;
        file << line.str() << '\n';
        std::cout << "  " << line.str() << '\n';
    };
    struct Pattern { unsigned char b[4]; const char* text; };
    const Pattern patterns[] = {
        {{0x00, 0x00, 0x00, 0x00}, "00 00 00 00"}, {{0x7F, 0x00, 0x00, 0x00}, "7F 00 00 00"}, {{0x80, 0x00, 0x00, 0x00}, "80 00 00 00"},
        {{0xFF, 0x7F, 0x00, 0x00}, "FF 7F 00 00"}, {{0x00, 0x80, 0x00, 0x00}, "00 80 00 00"}, {{0xFF, 0xFF, 0x00, 0x00}, "FF FF 00 00"},
        {{0xFF, 0xFF, 0xFF, 0x7F}, "FF FF FF 7F"}, {{0x00, 0x00, 0x00, 0x80}, "00 00 00 80"}, {{0xFF, 0xFF, 0xFF, 0xFF}, "FF FF FF FF"},
        {{0xF4, 0x01, 0xE8, 0x03}, "F4 01 E8 03"},
    };
    for (int address : {4, 7})
        for (auto p : patterns) {
            check(s.simu.SetInBytes(address, 4, p.b), "SetInBytes");
            std::this_thread::sleep_for(20ms);
            read(true, address, p.text);
            check(io.SetOutBytes(address, 4, p.b), "SetOutBytes");
            read(false, address, p.text);
        }
    const auto raw = [&](const std::string& call, int code) {
        unsigned char b[4];
        check(io.GetOutBytes(4, 4, b), "GetOutBytes");
        std::printf("  %s -> %d, bytes %02X %02X %02X %02X\n", call.c_str(), code, b[0], b[1], b[2], b[3]);
        std::fflush(stdout);
    };
    unsigned char clear[8] = {};
    const auto reset = [&] { check(io.SetOutBytes(4, 8, clear), "clear"); };
    reset(); raw("SetOutAnalogDataShort(4, -100)", io.SetOutAnalogDataShort(4, -100));
    reset(); raw("SetOutAnalogDataUShort(4, 40000)", io.SetOutAnalogDataUShort(4, 40000));
    { short v = 0; check(io.GetOutAnalogDataShort(4, &v), "short"); std::cout << "  read as short: " << v << '\n'; }
    reset();
    check(io.SetOutAnalogDataShort(6, 1234), "neighbour");
    raw("neighbour 1234 at 6", 0);
    raw("SetOutAnalogDataInt(4, 1000)", io.SetOutAnalogDataInt(4, 1000));
    { short v = 0; check(io.GetOutAnalogDataShort(6, &v), "short"); std::cout << "  neighbour is now " << v << '\n'; }
    reset(); raw("SetOutAnalogDataCharEx(4, -1)", io.SetOutAnalogDataCharEx(4, -1));
    reset(); raw("SetOutAnalogDataUCharEx(4, 200)", io.SetOutAnalogDataUCharEx(4, 200));
    reset(); raw("SetOutAnalogDataShortEx(4, -100)", io.SetOutAnalogDataShortEx(4, -100));
    reset(); raw("SetOutAnalogDataUShortEx(4, 40000)", io.SetOutAnalogDataUShortEx(4, 40000));
    reset(); raw("SetOutAnalogDataIntEx(4, -2)", io.SetOutAnalogDataIntEx(4, -2));
    reset(); raw("SetOutAnalogDataUIntEx(4, 4000000000)", io.SetOutAnalogDataUIntEx(4, 4000000000u));
    reset(); raw("SetOutAnalogDataChar(4, -1)", io.SetOutAnalogDataChar(4, -1));
    reset(); raw("SetOutAnalogDataUChar(4, 200)", io.SetOutAnalogDataUChar(4, 200));
    reset(); raw("SetOutAnalogDataUInt(4, 4000000000)", io.SetOutAnalogDataUInt(4, 4000000000u));
    short v;
    std::cout << "  GetInAnalogDataShort(7999) -> " << io.GetInAnalogDataShort(7999, &v) << ", Ex " << io.GetInAnalogDataShortEx(7999, &v)
              << ", SetOutAnalogDataShort(7999) -> " << io.SetOutAnalogDataShort(7999, 1) << '\n';
    reset();
    check(s.simu.SetInBytes(4, 8, clear), "clear inputs");
    std::this_thread::sleep_for(20ms);
    check(s.simu.ClearInBytes(4, 8), "ClearInBytes");
    s.stop();
}

// ---------------------------------------------------------------- initial output and mask

void initial(Session& s) {
    std::cout << "initial\n";
    auto& io = s.io;
    auto file = create(s, "initial-output.csv");
    file << "step,state,byte0,byte1,byte2,byte3\n";
    const auto note = [&](const std::string& step) {
        const auto state = s.status().state == EngineState::Communicating ? "communicating" : "stopped";
        std::ostringstream line;
        line << '"' << step << "\"," << state;
        for (int i = 0; i < 4; ++i) line << ',' << s.out_byte(i);
        file << line.str() << '\n';
        std::cout << "  " << line.str() << '\n';
    };
    unsigned char data[4], ids[4];
    bool enabled[4];
    check(io.GetInitialOutBytes(0, 4, data, enabled), "GetInitialOutBytes");
    std::cout << "  default initial outputs: ";
    for (int i = 0; i < 4; ++i) std::cout << int(data[i]) << '/' << enabled[i] << ' ';
    std::cout << '\n';
    s.start();
    unsigned char running[] = {0xFF, 0xFF, 0xFF, 0x00};
    check(io.SetOutBytes(0, 4, running), "SetOutBytes");
    note("SetOutBytes");
    unsigned char values[] = {0x00, 0x05, 0x00, 0x0F};
    bool enable[] = {true, true, false, true};
    check(io.SetInitialOutBytes(0, 4, values, enable), "SetInitialOutBytes");
    std::this_thread::sleep_for(20ms);
    note("SetInitialOutBytes");
    s.stop();
    note("StopCommunication");
    s.start();
    note("StartCommunication");
    check(io.SetOutByte(0, 0x3C), "SetOutByte");
    note("SetOutByte(0, 0x3C)");
    s.stop();
    s.start();
    note("restart 2");
    check(io.GetInitialOutBytesInterruptId(0, 4, ids), "GetInitialOutBytesInterruptId");
    std::cout << "  interrupt ids: " << int(ids[0]) << int(ids[1]) << int(ids[2]) << int(ids[3]) << '\n';
    {
        Device other(s.sdk);
        unsigned char v; bool e;
        check(other.io.GetInitialOutByte(1, &v, &e), "GetInitialOutByte");
        std::cout << "  seen from another device: " << int(v) << '/' << e << '\n';
        check(other.io.SetInitialOutByte(1, 0x06, true), "SetInitialOutByte");
    }
    s.stop();
    s.start();
    note("set by a closed device");

    // The mask.
    bool mode = true;
    unsigned char mask[4];
    check(io.GetOutBitMaskMode(&mode), "GetOutBitMaskMode");
    check(io.GetOutBitMaskBytes(0, 4, mask), "GetOutBitMaskBytes");
    std::cout << "  default mask mode " << mode << ", bytes " << int(mask[0]) << ' ' << int(mask[1]) << ' ' << int(mask[2]) << ' ' << int(mask[3]) << '\n';
    unsigned char zero[8] = {};
    check(io.SetOutBytes(0, 8, zero), "clear");
    {
        int bytes[] = {4, 5}, bits[] = {7, 0};
        unsigned char keep[] = {0, 0}, bit = 1, m[2];
        check(io.SetOutBitMaskBits(bytes, bits, keep, 2), "SetOutBitMaskBits");
        check(io.SetOutBitMaskBit(4, 0, 0), "SetOutBitMaskBit");
        check(io.GetOutBitMaskBit(4, 0, &bit), "GetOutBitMaskBit");
        check(io.GetOutBitMaskBytes(4, 2, m), "GetOutBitMaskBytes");
        std::cout << "  SetOutBitMaskBits(4.7, 5.0) and SetOutBitMaskBit(4, 0, 0): bytes " << int(m[0]) << ' ' << int(m[1]) << ", bit 4.0 " << int(bit) << '\n';
        unsigned char all[] = {0xFF, 0xFF};
        check(io.SetOutBitMaskBytes(4, 2, all), "SetOutBitMaskBytes");
    }
    check(io.SetOutBitMaskByte(0, 0xFE), "SetOutBitMaskByte");
    check(io.SetOutBit(0, 0, 1), "SetOutBit");
    std::cout << "  mask set but mode off, SetOutBit(0,0,1): " << s.out_byte(0) << '\n';
    check(io.SetOutByte(0, 0), "clear");
    check(io.SetOutBitMaskMode(true), "SetOutBitMaskMode");
    std::ofstream masked = create(s, "output-mask.csv");
    masked << "write,return_code,byte0\n";
    const auto write = [&](const std::string& name, int code) {
        masked << '"' << name << "\"," << code << ',' << s.out_byte(0) << '\n';
        std::cout << "  mask 0xFE, " << name << " -> " << code << ", byte 0 = " << s.out_byte(0) << '\n';
        io.SetOutBitMaskMode(false);
        io.SetOutByte(0, 0);
        io.SetOutBitMaskMode(true);
    };
    int a[] = {0, 0}, b[] = {0, 1};
    unsigned char ones[] = {1, 1}, full[] = {0xFF};
    write("SetOutBit(0, 0, 1)", io.SetOutBit(0, 0, 1));
    write("SetOutBitEx(0, 0, 1)", io.SetOutBitEx(0, 0, 1));
    write("SetOutByte(0, 0xFF)", io.SetOutByte(0, 0xFF));
    write("SetOutByteEx(0, 0xFF)", io.SetOutByteEx(0, 0xFF));
    write("SetOutBytes", io.SetOutBytes(0, 1, full));
    write("SetOutBytesEx", io.SetOutBytesEx(0, 1, full));
    write("SetOutBits(0.0, 0.1)", io.SetOutBits(a, b, ones, 2));
    write("SetOutBitsEx(0.0, 0.1)", io.SetOutBitsEx(a, b, ones, 2));
    write("SetOutAnalogDataUShort(0, 0x00FF)", io.SetOutAnalogDataUShort(0, 0xFF));
    write("SetOutAnalogDataUShortEx(0, 0x00FF)", io.SetOutAnalogDataUShortEx(0, 0xFF));
    {
        Device other(s.sdk);
        write("SetOutByte from another device", other.io.SetOutByte(0, 0xFF));
        bool on = false;
        check(other.io.GetOutBitMaskMode(&on), "GetOutBitMaskMode");
        std::cout << "  mask mode seen from another device: " << on << '\n';
    }
    // An event is not an IO class call.
    IOEventInput when;
    when.inputFunction = IOEventInput::IOBit;
    when.input.ioBit.byteAddress = 0;
    when.input.ioBit.bitAddress = 0;
    when.input.ioBit.invert = false;
    when.input.ioBit.ioSourceType = IOSourceType::Input;
    IOEventOutput then;
    then.outputFunction = IOEventOutput::SetIOOutBit;
    then.output.setIOOutBit.byteAddress = 0;
    then.output.setIOOutBit.bitAddress = 0;
    then.output.setIOOutBit.invert = false;
    then.output.setIOOutBit.setOffState = false;
    int id = 0;
    check(s.event.SetEvent(&id, &when, &then), "SetEvent");
    check(s.event.EnableEvent(id, true), "EnableEvent");
    std::this_thread::sleep_for(20ms);
    check(s.simu.SetInBit(0, 0, 1), "SetInBit");
    std::this_thread::sleep_for(50ms);
    const int event_result = s.out_byte(0);
    check(s.event.RemoveEvent(id), "RemoveEvent");
    std::this_thread::sleep_for(20ms);
    masked << "\"Event SetIOOutBit(0, 0)\",0," << event_result << '\n';
    std::cout << "  mask 0xFE, event writes bit 0: byte 0 = " << event_result << '\n';
    check(s.simu.SetInBit(0, 0, 0), "SetInBit");
    std::this_thread::sleep_for(20ms);
    check(s.simu.ClearInBit(0, 0), "ClearInBit");
    // Recorded calls run in the engine.
    check(io.SetOutBitMaskMode(false), "mode off");
    check(io.SetOutByte(0, 0), "clear");
    check(s.buffer.CreateApiBuffer(0, 1, SizeUnit::Megabyte), "CreateApiBuffer");
    check(s.buffer.StartRecordBufferChannel(0), "StartRecordBufferChannel");
    check(io.SetOutBit(0, 0, 1), "recorded SetOutBit");
    check(s.buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
    check(io.SetOutBitMaskMode(true), "mode on");
    constexpr unsigned channel = 0;
    check(s.buffer.Execute(channel), "Execute");
    std::this_thread::sleep_for(50ms);
    std::cout << "  mask 0xFE, recorded SetOutBit(0, 0, 1): byte 0 = " << s.out_byte(0) << '\n';
    masked << "\"API buffer SetOutBit(0, 0, 1)\",0," << s.out_byte(0) << '\n';
    s.buffer.Halt(channel);
    check(s.buffer.FreeApiBuffer(0), "FreeApiBuffer");

    // Initial output through the mask, and what survives a restart of communication.
    check(io.SetOutBitMaskMode(false), "mode off");
    check(io.SetOutByte(0, 0), "clear");
    check(io.SetInitialOutByte(0, 0x01, true), "SetInitialOutByte");
    check(io.SetOutBitMaskMode(true), "mode on");
    s.stop();
    s.start();
    check(io.GetOutBitMaskMode(&mode), "GetOutBitMaskMode");
    unsigned char m = 0;
    check(io.GetOutBitMaskByte(0, &m), "GetOutBitMaskByte");
    std::cout << "  initial 0x01 with mask 0xFE: byte 0 = " << s.out_byte(0) << ", mask mode " << mode << ", mask " << int(m) << '\n';
    masked << "\"Initial output 0x01\",0," << s.out_byte(0) << '\n';

    // Restore.
    unsigned char all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    bool none[4] = {};
    check(io.SetOutBitMaskBytes(0, 4, all), "SetOutBitMaskBytes");
    check(io.SetOutBitMaskMode(false), "mode off");
    check(io.SetInitialOutBytes(0, 4, zero, none), "SetInitialOutBytes");
    check(io.SetOutBytes(0, 8, zero), "clear");
    s.stop();
}

// Leaves settings for the next engine, or reads what a new engine starts with.
void leave(Session& s) {
    check(s.io.SetInitialOutByte(0, 0x05, true), "SetInitialOutByte");
    check(s.io.SetOutBitMaskByte(0, 0xFE), "SetOutBitMaskByte");
    check(s.io.SetOutBitMaskMode(true), "SetOutBitMaskMode");
    check(s.io.SetOutByte(1, 0x55), "SetOutByte");
    check(s.memory.SetMByte(0, 0x55), "SetMByte");
    std::cout << "leave: settings written\n";
}
void look(Session& s) {
    unsigned char v = 0, m = 0, memory = 0;
    bool e = false, mode = false;
    check(s.io.GetInitialOutByte(0, &v, &e), "GetInitialOutByte");
    check(s.io.GetOutBitMaskByte(0, &m), "GetOutBitMaskByte");
    check(s.io.GetOutBitMaskMode(&mode), "GetOutBitMaskMode");
    check(s.memory.GetMByte(0, &memory), "GetMByte");
    std::cout << "look: initial " << int(v) << '/' << e << ", mask " << int(m) << " mode " << mode << ", output byte 1 " << s.out_byte(1) << ", memory " << int(memory) << '\n';
}

// Needs NumOfInterrupt = 2 in Module.ini and NumOfMaster = 2 for Simulation.
void interrupts(Session& s) {
    std::cout << "interrupts: " << s.status().numOfInterrupts << '\n';
    if (s.status().numOfInterrupts != 2) throw std::runtime_error("This mode needs two interrupts");
    Device second(s.sdk);
    check(second.api.SetInterruptId(1), "SetInterruptId");
    check(s.io.SetInitialOutByte(0, 0x01, true), "SetInitialOutByte");
    check(second.io.SetInitialOutByte(1, 0x02, true), "SetInitialOutByte");
    const auto note = [&](const char* step) {
        unsigned char ids[2];
        check(s.io.GetInitialOutBytesInterruptId(0, 2, ids), "GetInitialOutBytesInterruptId");
        const auto status = s.status();
        std::cout << "  " << step << ": ids " << int(ids[0]) << ' ' << int(ids[1]) << ", outputs " << s.out_byte(0) << ' ' << s.out_byte(1)
                  << ", cycles " << status.interrupts[0].cycleCounter << ' ' << status.interrupts[1].cycleCounter << '\n';
    };
    note("before");
    s.start();
    note("StartCommunication");
    std::this_thread::sleep_for(50ms);
    note("50 ms later");
    // The device that set the byte last decides its interrupt.
    check(s.io.SetInitialOutByte(1, 0x02, true), "SetInitialOutByte");
    note("set again by the first device");
}

// ---------------------------------------------------------------- user memory

struct Order { double target; float speed; int32_t recipe; int32_t count; int32_t fill[10]; int32_t check; };
static_assert(sizeof(Order) == 64);

void memory(Session& s) {
    std::cout << "memory\n";
    auto& um = s.memory;
    // Types and limits.
    unsigned char b[8] = {};
    check(um.SetMAnalogDataShort(0, -100), "short");
    check(um.GetMBytes(0, 2, b), "GetMBytes");
    std::printf("  SetMAnalogDataShort(-100): %02X %02X\n", b[0], b[1]);
    unsigned short us16 = 0;
    check(um.GetMAnalogDataUShort(0, &us16), "ushort");
    std::cout << "  read as unsigned short: " << us16 << '\n';
    double pi = 3.14159, back = 0;
    check(um.SetMBytes(8, sizeof pi, reinterpret_cast<unsigned char*>(&pi)), "double");
    check(um.GetMBytes(8, sizeof back, reinterpret_cast<unsigned char*>(&back)), "double");
    std::cout << "  double: " << (back == pi) << '\n';
    // Every typed call, normal and Ex, writes and reads the same value.
    {
        char c; unsigned char uc; short h; unsigned short uh; int i; unsigned u;
        bool good = true;
        const auto expect = [&](bool ok) { good = good && ok; };
        check(um.SetMAnalogDataChar(32, -128), "a"); check(um.GetMAnalogDataChar(32, &c), "a"); expect(c == -128);
        check(um.SetMAnalogDataUChar(32, 255), "a"); check(um.GetMAnalogDataUChar(32, &uc), "a"); expect(uc == 255);
        check(um.SetMAnalogDataShort(32, SHRT_MIN), "a"); check(um.GetMAnalogDataShort(32, &h), "a"); expect(h == SHRT_MIN);
        check(um.SetMAnalogDataUShort(32, USHRT_MAX), "a"); check(um.GetMAnalogDataUShort(32, &uh), "a"); expect(uh == USHRT_MAX);
        check(um.SetMAnalogDataInt(32, INT_MIN), "a"); check(um.GetMAnalogDataInt(32, &i), "a"); expect(i == INT_MIN);
        check(um.SetMAnalogDataUInt(32, UINT_MAX), "a"); check(um.GetMAnalogDataUInt(32, &u), "a"); expect(u == UINT_MAX);
        check(um.SetMAnalogDataCharEx(32, -128), "a"); check(um.GetMAnalogDataCharEx(32, &c), "a"); expect(c == -128);
        check(um.SetMAnalogDataUCharEx(32, 255), "a"); check(um.GetMAnalogDataUCharEx(32, &uc), "a"); expect(uc == 255);
        check(um.SetMAnalogDataShortEx(32, SHRT_MIN), "a"); check(um.GetMAnalogDataShortEx(32, &h), "a"); expect(h == SHRT_MIN);
        check(um.SetMAnalogDataUShortEx(32, USHRT_MAX), "a"); check(um.GetMAnalogDataUShortEx(32, &uh), "a"); expect(uh == USHRT_MAX);
        check(um.SetMAnalogDataIntEx(32, INT_MIN), "a"); check(um.GetMAnalogDataIntEx(32, &i), "a"); expect(i == INT_MIN);
        check(um.SetMAnalogDataUIntEx(32, UINT_MAX), "a"); check(um.GetMAnalogDataUIntEx(32, &u), "a"); expect(u == UINT_MAX);
        std::cout << "  typed calls round-trip: " << good << '\n';
    }
    {
        auto file = create(s, "memory-limits.csv");
        file << "call,return_code\n";
        std::vector<unsigned char> big(constants::maxUserMemoryReadWriteBytes + 1);
        const auto report = [&](const std::string& call, int code) {
            char text[256] = "";
            UserMemory::ErrorToString(code, text, sizeof text);
            file << '"' << call << "\"," << code << '\n';
            std::cout << "  " << call << " -> " << code << ' ' << text << '\n';
        };
        report("GetMBytes(0, 253952)", um.GetMBytes(0, constants::maxUserMemoryReadWriteBytes, big.data()));
        report("GetMBytes(0, 253953)", um.GetMBytes(0, constants::maxUserMemoryReadWriteBytes + 1, big.data()));
        report("GetMBytesEx(0, 253953)", um.GetMBytesEx(0, constants::maxUserMemoryReadWriteBytes + 1, big.data()));
        report("GetMByte(2539519)", um.GetMByte(constants::maxUserMemoryBytes - 1, b));
        report("GetMByte(2539520)", um.GetMByte(constants::maxUserMemoryBytes, b));
        report("GetMBytes(2539519, 2)", um.GetMBytes(constants::maxUserMemoryBytes - 1, 2, b));
        report("GetMBit(0, 8)", um.GetMBit(0, 8, b));
        report("SetMBytes(0, 0)", um.SetMBytes(0, 0, b));
    }

    // A block and an update number. The number is odd while the writer is inside.
    auto file = create(s, "memory-sequence.csv");
    file << "method,reads,mixed,retried,failed\n";
    for (const bool sequence : {false, true})
        for (int round = 1; round <= 3; ++round) {
            Device writer(s.sdk), reader(s.sdk);
            constexpr unsigned number_at = 1024, data_at = 1088;  // The data starts on its own 64-byte line.
            constexpr int reads = 20000;
            std::atomic<bool> stop{false}, broken{false};
            check(writer.memory.SetMAnalogDataUIntEx(number_at, 0), "number");
            Order first{};
            check(writer.memory.SetMBytesEx(data_at, sizeof first, reinterpret_cast<unsigned char*>(&first)), "data");
            std::thread thread([&] {
                Order order{};
                for (uint32_t i = 1; !stop; ++i) {
                    order.target = i; order.speed = i & 0xFFFF; order.recipe = order.count = order.check = i;
                    std::fill(std::begin(order.fill), std::end(order.fill), i);
                    int code = 0;
                    if (sequence) code |= writer.memory.SetMAnalogDataUIntEx(number_at, 2 * i - 1);
                    // Two halves, as an application that fills several fields would write them.
                    auto* p = reinterpret_cast<unsigned char*>(&order);
                    code |= writer.memory.SetMBytesEx(data_at, 32, p);
                    code |= writer.memory.SetMBytesEx(data_at + 32, 32, p + 32);
                    if (sequence) code |= writer.memory.SetMAnalogDataUIntEx(number_at, 2 * i);
                    if (code) broken = true;
                    const auto until = Clock::now() + 5us;
                    while (Clock::now() < until) {}
                }
            });
            int mixed = 0, retried = 0, failed = 0;
            for (int i = 0; i < reads; ++i) {
                Order order{};
                auto* p = reinterpret_cast<unsigned char*>(&order);
                bool good = false;
                for (int attempt = 0; attempt < 10 && !good; ++attempt) {
                    unsigned before = 0, after = 0;
                    if (sequence) check(reader.memory.GetMAnalogDataUIntEx(number_at, &before), "before");
                    check(reader.memory.GetMBytesEx(data_at, sizeof order, p), "data");
                    if (sequence) check(reader.memory.GetMAnalogDataUIntEx(number_at, &after), "after");
                    good = !sequence || (before == after && before % 2 == 0);
                    retried += !good;
                }
                failed += !good;
                if (good) mixed += order.target != order.check || order.recipe != order.check || order.count != order.check;
                const auto until = Clock::now() + 7us;
                while (Clock::now() < until) {}
            }
            stop = true;
            thread.join();
            if (broken) throw std::runtime_error("A write failed");
            file << (sequence ? "update number" : "data only") << ',' << reads << ',' << mixed << ',' << retried << ',' << failed << '\n';
            std::cout << "  " << (sequence ? "update number" : "data only") << ": mixed " << mixed << " of " << reads << ", retried " << retried << ", gave up " << failed << '\n';
        }

    // Two applications and one byte of flags.
    for (const bool fast : {false, true}) {
        Device first(s.sdk), second(s.sdk);
        std::atomic<int> lost{0}, ready{0};
        const auto work = [&](UserMemory& m, int bit) {
            ++ready;
            while (ready < 2) {}
            for (int i = 0; i < 20000; ++i) {
                const unsigned char wanted = i % 2 == 0;
                unsigned char value = !wanted;
                fast ? m.SetMBitEx(16, bit, wanted) : m.SetMBit(16, bit, wanted);
                m.GetMBitEx(16, bit, &value);
                lost += value != wanted;
            }
        };
        std::thread a(work, std::ref(first.memory), 0), c(work, std::ref(second.memory), 1);
        a.join();
        c.join();
        std::cout << "  two applications, " << (fast ? "SetMBitEx" : "SetMBit") << ": " << lost << " of 40000 writes lost\n";
    }

    // The pointer.
    const auto mapped = [](const void* address) {
        std::ifstream maps("/proc/self/maps");
        std::string line;
        const auto wanted = reinterpret_cast<uintptr_t>(address);
        while (std::getline(maps, line)) {
            uintptr_t from, to;
            char dash;
            std::istringstream in(line);
            if (in >> std::hex >> from >> dash >> to && from <= wanted && wanted < to) return true;
        }
        return false;
    };
    {
        void *first = nullptr, *second = nullptr;
        {
            Device other(s.sdk);
            check(other.memory.GetUserMemoryAddress(&first), "GetUserMemoryAddress");
            check(um.SetMByte(100, 77), "SetMByte");
            std::cout << "  pointer reads " << int(static_cast<volatile unsigned char*>(first)[100]);
            static_cast<volatile unsigned char*>(first)[100] = 78;
            check(um.GetMByte(100, b), "GetMByte");
            std::cout << ", written through the pointer " << int(b[0]) << '\n';
            {
                UserMemory shorter(&other.api);
                check(shorter.GetUserMemoryAddress(&second), "GetUserMemoryAddress");
                std::cout << "  another UserMemory object: same address " << (first == second) << ", mapped " << mapped(second);
            }
            std::cout << ", after its destructor " << mapped(second) << '\n';
            other.api.CloseDevice();
            std::cout << "  after CloseDevice " << mapped(first);
        }
        std::cout << ", after the UserMemory destructor " << mapped(first) << '\n';
        Device closed(s.sdk);
        closed.api.CloseDevice();
        void* none = nullptr;
        std::cout << "  GetUserMemoryAddress on a closed device -> " << closed.memory.GetUserMemoryAddress(&none) << '\n';
    }
    check(um.SetMByte(200, 9), "SetMByte");
    s.start();
    s.stop();
    check(um.GetMByte(200, b), "GetMByte");
    std::cout << "  after starting and stopping communication: " << int(b[0]) << '\n';
    std::vector<unsigned char> zeros(2048);
    check(um.SetMBytes(0, zeros.size(), zeros.data()), "clear");
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 4) throw std::runtime_error("Usage: guides <WMX3 directory> <new output directory> <mode> [mode ...]");
        const fs::path out = argv[2];
        if (!fs::create_directories(out)) throw std::runtime_error("The output directory exists: " + out.string());
        std::cout << std::unitbuf;
        Session s(argv[1], out);
        for (int i = 3; i < argc; ++i) {
            const std::string mode = argv[i];
            if (mode == "digital") digital(s);
            else if (mode == "analog") analog(s);
            else if (mode == "initial") initial(s);
            else if (mode == "memory") memory(s);
            else if (mode == "leave") leave(s);
            else if (mode == "look") look(s);
            else if (mode == "interrupts") interrupts(s);
            else throw std::runtime_error("Unknown mode: " + mode);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
