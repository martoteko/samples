// When can another application read a value written to the WMX3 user memory, and can it read half of an update?
// The writer and the reader are separate processes, each with its own connection to the engine.
// Linux only: it uses fork. It never starts communication or moves an axis.
#include <WMX3Api.h>
#include <UserMemoryApi.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

using namespace wmx3Api;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr unsigned single_address = 0, flag_address = 4;
constexpr int reads = 5000;
constexpr auto read_period = 100us;

struct Mode {
    std::string kind;  // single, block, flag or kill.
    int bytes;
    bool fast;         // The functions whose names end in Ex.
    unsigned address = 1000;  // Where the block starts.
};
const std::map<std::string, Mode> modes = {
    {"single-normal", {"single", 4, false}},
    {"single-fast", {"single", 4, true}},
    {"block-4-normal", {"block", 4, false}},
    {"block-4-fast", {"block", 4, true}},
    {"block-8-normal", {"block", 8, false}},
    {"block-8-fast", {"block", 8, true}},
    {"block-8-at-1020-normal", {"block", 8, false, 1020}},
    {"block-8-at-1020-fast", {"block", 8, true, 1020}},
    {"block-64-normal", {"block", 64, false}},
    {"block-64-fast", {"block", 64, true}},
    {"block-64-at-1024-normal", {"block", 64, false, 1024}},
    {"block-64-at-1024-fast", {"block", 64, true, 1024}},
    {"block-1024-normal", {"block", 1024, false}},
    {"block-1024-fast", {"block", 1024, true}},
    {"flag-1024-normal", {"flag", 1024, false}},
    {"flag-1024-fast", {"flag", 1024, true}},
    {"kill-normal", {"kill", 4, false}},
    {"kill-fast", {"kill", 4, true}},
};

void check(int code, const std::string& operation) {
    if (code != 0) throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code));
}

// One connection and the functions of one kind.
struct Memory {
    WMX3Api api;
    UserMemory memory{&api};
    bool fast;
    Memory(const std::string& sdk, bool fast) : fast(fast) {
        for (int attempt = 1;; ++attempt) {
            const int code = api.CreateDevice((sdk + "/").c_str(), DeviceType::DeviceTypeNormal, 5000);
            if (code == 0) break;
            if (attempt == 5) check(code, "CreateDevice");
            std::this_thread::sleep_for(1s);
        }
    }
    ~Memory() { api.CloseDevice(); }
    void set(unsigned address, int32_t* data, unsigned bytes) {
        auto* p = reinterpret_cast<unsigned char*>(data);
        check(fast ? memory.SetMBytesEx(address, bytes, p) : memory.SetMBytes(address, bytes, p), "SetMBytes");
    }
    void get(unsigned address, int32_t* data, unsigned bytes) {
        auto* p = reinterpret_cast<unsigned char*>(data);
        check(fast ? memory.GetMBytesEx(address, bytes, p) : memory.GetMBytes(address, bytes, p), "GetMBytes");
    }
    void set_flag(unsigned char value) {
        check(fast ? memory.SetMBitEx(flag_address, 0, value) : memory.SetMBit(flag_address, 0, value), "SetMBit");
    }
    bool flag() {
        unsigned char value = 0;
        check(fast ? memory.GetMBitEx(flag_address, 0, &value) : memory.GetMBit(flag_address, 0, &value), "GetMBit");
        return value != 0;
    }
};

// What the two processes share besides the user memory. It only coordinates the measurement.
struct Shared {
    std::atomic<int> ready{0}, written{0}, answered{0};
    std::atomic<bool> stop{false};
    double write_us[reads + 1];
};

double us(Clock::duration time) { return std::chrono::duration<double, std::micro>(time).count(); }

template <class Work>
pid_t start(Shared* shared, Work work) {
    const pid_t pid = fork();
    if (pid) return pid;
    int code = 0;
    try {
        work();
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        code = 1;
    }
    shared->stop = true;  // Do not leave the other process waiting.
    _exit(code);
}

void wait_for(Shared* shared, const std::atomic<int>& value, int minimum) {
    while (value < minimum)
        if (shared->stop) throw std::runtime_error("The other process ended");
}

void save(const std::string& path, const std::vector<std::string>& rows, const std::string& header) {
    std::ofstream out(path + ".partial");
    out << header << '\n';
    for (const auto& row : rows) out << row << '\n';
    out.close();
    if (!out) throw std::runtime_error("Cannot write " + path);
    std::filesystem::rename(path + ".partial", path);
}

std::string row(int index, double time, const std::string& rest) {
    std::ostringstream out;
    out << index << ',' << std::fixed << std::setprecision(1) << time << ',' << rest;
    return out.str();
}

// The writer reports each value after the function returned. The reader then reads once.
void single(Shared* shared, const std::string& sdk, bool fast, bool writer, const std::string& path) {
    Memory memory(sdk, fast);
    ++shared->ready;
    wait_for(shared, shared->ready, 2);
    std::vector<std::string> rows;
    std::vector<double> write_us, read_us;
    int old = 0;
    const auto begin = Clock::now();
    for (int32_t i = 1; i <= reads; ++i) {
        if (writer) {
            const auto before = Clock::now();
            memory.set(single_address, &i, sizeof i);
            shared->write_us[i] = us(Clock::now() - before);
            shared->written = i;
            wait_for(shared, shared->answered, i);
            continue;
        }
        wait_for(shared, shared->written, i);
        int32_t value = 0;
        const auto before = Clock::now();
        memory.get(single_address, &value, sizeof value);
        const auto after = Clock::now();
        old += value != i;
        write_us.push_back(shared->write_us[i]);
        read_us.push_back(us(after - before));
        std::ostringstream rest;
        rest << i << ',' << value << ',' << std::fixed << std::setprecision(1) << write_us.back() << ',' << read_us.back();
        rows.push_back(row(i, us(after - begin), rest.str()));
        shared->answered = i;
    }
    if (writer) return;
    save(path, rows, "read,time_us,written,value,write_us,read_us");
    const auto middle = [](std::vector<double> v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
    std::cout << path << ": " << old << " of " << reads << " reads returned an old value, median write "
              << middle(write_us) << " us, read " << middle(read_us) << " us" << std::endl;
}

// Every four bytes of the block hold the same number. A read with two different numbers mixes two updates.
void write_blocks(Shared* shared, const std::string& sdk, const Mode& mode) {
    Memory memory(sdk, mode.fast);
    std::vector<int32_t> block(mode.bytes / 4);
    memory.set(mode.address, block.data(), mode.bytes);
    memory.set_flag(0);
    ++shared->ready;
    wait_for(shared, shared->ready, 2);
    for (int32_t i = 1; !shared->stop; ++i) {
        if (mode.kind == "flag") {
            while (memory.flag())  // The previous block has not been read yet.
                if (shared->stop) return;
        }
        std::fill(block.begin(), block.end(), i);
        memory.set(mode.address, block.data(), mode.bytes);
        if (mode.kind == "flag") memory.set_flag(1);
    }
}

void read_blocks(Shared* shared, const std::string& sdk, const Mode& mode, const std::string& path) {
    Memory memory(sdk, mode.fast);
    wait_for(shared, shared->ready, 1);
    std::vector<int32_t> block(mode.bytes / 4);
    std::vector<std::string> rows;
    int mixed = 0, skipped = 0;
    ++shared->ready;
    const auto begin = Clock::now();
    auto next = begin;
    for (int i = 1; i <= reads; ++i) {
        while (Clock::now() < next) {}
        next = std::max(next + read_period, Clock::now());
        if (mode.kind == "flag") {
            while (!memory.flag())
                if (shared->stop) throw std::runtime_error("The writer ended");
        }
        memory.get(mode.address, block.data(), mode.bytes);
        if (mode.kind == "flag") {
            memory.set_flag(0);
            skipped += block[0] != i;
        }
        const auto [low, high] = std::minmax_element(block.begin(), block.end());
        mixed += *low != *high;
        rows.push_back(row(i, us(Clock::now() - begin), std::to_string(*low) + ',' + std::to_string(*high)));
    }
    shared->stop = true;
    save(path, rows, "read,time_us,oldest,newest");
    std::cout << path << ": " << mixed << " of " << reads << " reads were mixed";
    if (mode.kind == "flag") std::cout << ", " << skipped << " were out of order, " << us(Clock::now() - begin) / reads << " us per block";
    std::cout << std::endl;
}

bool run(const std::string& sdk, const Mode& mode, const std::string& path) {
    void* page = mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (page == MAP_FAILED) throw std::runtime_error("mmap");
    auto* shared = new (page) Shared;
    bool good = true;
    const auto finish = [&](pid_t pid) {
        int status = 0;
        waitpid(pid, &status, 0);
        good = good && WIFEXITED(status) && WEXITSTATUS(status) == 0;
    };
    if (mode.kind == "kill") {
        const int32_t value = static_cast<int32_t>(Clock::now().time_since_epoch().count() / 1000000);  // New in every run.
        waitpid(start(shared, [&] {
            Memory memory(sdk, mode.fast);
            int32_t data = value;
            memory.set(single_address, &data, sizeof data);
            raise(SIGKILL);
        }), nullptr, 0);
        std::this_thread::sleep_for(1s);
        finish(start(shared, [&] {
            Memory memory(sdk, mode.fast);
            int32_t data = 0;
            memory.get(single_address, &data, sizeof data);
            std::cout << path << ": wrote " << value << " and was killed, a new application read " << data << std::endl;
        }));
    } else {
        const bool one = mode.kind == "single";
        const pid_t writer = start(shared, [&] { one ? single(shared, sdk, mode.fast, true, path) : write_blocks(shared, sdk, mode); });
        const pid_t reader = start(shared, [&] { one ? single(shared, sdk, mode.fast, false, path) : read_blocks(shared, sdk, mode, path); });
        finish(reader);
        finish(writer);
    }
    munmap(page, sizeof(Shared));
    return good;
}

int main(int argc, char** argv) {
    try {
        if (argc == 3 && std::string(argv[2]) == "read") {
            Memory memory(argv[1], false);
            int32_t value = 0;
            memory.get(single_address, &value, sizeof value);
            std::cout << "value " << value << std::endl;
            return 0;
        }
        if (argc < 4) throw std::runtime_error("Usage: user_memory <WMX3 directory> <output directory> <mode:run>... | user_memory <WMX3 directory> read");
        std::filesystem::create_directories(argv[2]);
        for (int i = 3; i < argc; ++i) {
            const std::string argument = argv[i], name = argument.substr(0, argument.find(':'));
            const auto mode = modes.find(name);
            if (mode == modes.end() || name.size() + 1 >= argument.size()) throw std::runtime_error("Unknown mode: " + argument);
            const std::string path = std::string(argv[2]) + "/" + name + "-" + argument.substr(name.size() + 1) + ".csv";
            if (std::filesystem::exists(path)) throw std::runtime_error("The file exists: " + path);
            if (!run(argv[1], mode->second, path)) throw std::runtime_error(name + " failed");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
