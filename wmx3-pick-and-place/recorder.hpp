// Records both axes, the inputs, and the outputs on every communication cycle and writes them as CSV.
#pragma once
#include "device.hpp"
#include "simulated_sensors.hpp"

#include <LogApi.h>

#include <atomic>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <thread>
#include <vector>

class Recorder {
public:
    using Place = std::function<double(int axis, int encoder)>;

    Recorder(wmx3Api::WMX3Api& api) : log_(&api) {}
    ~Recorder() {
        reading_ = false;
        if (reader_.joinable()) reader_.join();
        if (open_) {
            log_.StopMemoryLog(channel);
            log_.CloseMemoryLogBuffer(channel);
        }
    }

    void start() {
        using namespace wmx3Api;
        CoreMotionLogInput input;
        input.axisSelection.axisCount = 2;
        input.axisSelection.axis[0] = device::X;
        input.axisSelection.axis[1] = device::Z;
        auto& o = input.axisOptions;
        o.commandPos = o.feedbackPos = o.commandVelocity = o.encoderFeedbackPos = true;
        o.homeSwitch = o.homeDone = o.homeState = o.negativeLS = o.positiveLS = o.opState = true;
        MemoryLogOptions options;
        options.bufferExpandFactor = 5;
        device::check(settled([&] { return log_.OpenMemoryLogBuffer(channel); }), "OpenMemoryLogBuffer");
        open_ = true;
        device::check(settled([&] { return log_.SetMemoryLogOption(channel, &options); }), "SetMemoryLogOption");
        device::check(settled([&] { return log_.SetMemoryLog(channel, &input); }), "SetMemoryLog");
        IOLogInput bits;
        bits.inputIOAddress[0] = bits.outputIOAddress[0] = IOAddress(0, 0, 8);
        bits.inputSize = bits.outputSize = 1;
        device::check(settled([&] { return log_.SetMemoryLog(channel, &bits); }), "SetMemoryLog for I/O");
        device::check(settled([&] { return log_.StartMemoryLog(channel); }), "StartMemoryLog");
        reading_ = true;
        reader_ = std::thread([this] {
            try {
                while (reading_) {
                    read();
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
            } catch (...) { error_ = std::current_exception(); }
        });
    }

    void stop() {
        reading_ = false;
        if (reader_.joinable()) reader_.join();
        if (error_) std::rethrow_exception(error_);
        device::check(settled([&] { return log_.StopMemoryLog(channel); }), "StopMemoryLog");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        read();
        device::check(settled([&] { return log_.CloseMemoryLogBuffer(channel); }), "CloseMemoryLogBuffer");
        open_ = false;
    }

    // x and z are coordinates of the controller. x_place, z_place, part_x, and part_z are places on the machine.
    void write(const std::filesystem::path& file, double cycle_ms, const Place& place, Part part) const {
        if (std::filesystem::exists(file)) throw std::runtime_error("The file exists: " + file.string());
        for (size_t i = 1; i < rows_.size(); ++i) {
            if (rows_[i].cycle != rows_[i - 1].cycle + 1) throw std::runtime_error("The log has a gap after cycle " + std::to_string(rows_[i - 1].cycle));
        }
        std::ofstream csv(file);
        csv << std::setprecision(9) << "cycle,cycle_ms";
        for (const char* axis : {"x", "z"}) {
            for (const char* field : {"command", "feedback", "velocity", "place", "home_switch", "negative_limit", "positive_limit", "home_state", "home_done", "op_state"}) {
                csv << ',' << axis << '_' << field;
            }
        }
        csv << ",suction,call_lamp,part_held,reset_button,part,part_x,part_z\n";
        for (const auto& row : rows_) {
            csv << row.cycle << ',' << cycle_ms;
            for (int i = 0; i < 2; ++i) {
                const auto& a = row.axes[i];
                csv << ',' << a.commandPos << ',' << a.feedbackPos << ',' << a.commandVelocity << ',' << place(i, a.encoderFeedbackPos)
                    << ',' << a.homeSwitch << ',' << a.negativeLS << ',' << a.positiveLS << ',' << a.homeState << ',' << a.homeDone << ',' << a.opState;
            }
            const auto bit = [](char byte, int number) { return byte >> number & 1; };
            const int held = bit(row.input, device::PartHeld), reset = bit(row.input, device::ResetButton);
            part.follow(held, reset, {place(device::X, row.axes[0].encoderFeedbackPos), place(device::Z, row.axes[1].encoderFeedbackPos)});
            csv << ',' << bit(row.output, device::Suction) << ',' << bit(row.output, device::CallLamp) << ',' << held << ',' << reset
                << ',' << part.exists() << ',' << (part.exists() ? part.x : 0) << ',' << (part.exists() ? part.z : 0) << '\n';
        }
        csv.close();
        if (!csv) throw std::runtime_error("Cannot write " + file.string());
    }

private:
    using AxisData = std::remove_all_extents_t<decltype(wmx3Api::CoreMotionLogOutput::axisData)>;
    struct Row { long long cycle; AxisData axes[2]; char input, output; };
    static constexpr unsigned channel = 0;
    wmx3Api::Log log_;
    std::vector<Row> rows_;
    bool open_ = false;
    std::atomic<bool> reading_{false};
    std::exception_ptr error_;
    std::thread reader_;

    // A log setting is applied on the next cycle. Until then, calls on that channel return this code.
    template <class Call>
    static int settled(Call call) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
        int code;
        while ((code = call()) == wmx3Api::ErrorCode::PrevSettingsBeingApplied && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        return code;
    }

    void read() {
        auto data = std::make_unique<wmx3Api::CoreMotionLogOutput>();
        auto bits = std::make_unique<wmx3Api::IOLogOutput>();
        wmx3Api::LogOutput* outputs[] = {data.get(), bits.get()};
        do {
            device::check(settled([&] { return log_.GetMemoryLogData(channel, outputs, 2); }), "GetMemoryLogData");
            if (data->overflowFlag) throw std::runtime_error("The memory log overflowed");
            for (unsigned i = 0; i < data->count; ++i) {
                rows_.push_back({data->cycleCounter[i], {data->axisData[i][0], data->axisData[i][1]}, bits->input[i][0], bits->output[i][0]});
            }
        } while (data->count);
    }
};
