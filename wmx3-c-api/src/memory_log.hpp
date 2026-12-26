#pragma once

#include "wmx3c.h"
#include <CoreMotionApi.h>
#include <LogApi.h>
#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>
#include <utility>

// A channel belongs to the Log instance that opened it. Keep it open after
// stopping so callers can drain both the engine and the last partial batch.
class MemoryLog {
public:
    explicit MemoryLog(wmx3Api::WMX3Api* api) : log_(api) {}

    int start(uint32_t channel, uint32_t axis) {
        if (channel >= wmx3Api::constants::maxMemLogChannel ||
            axis >= wmx3Api::constants::maxAxes) return WMX3C_ERR_ARGUMENT;
        if (state_ != State::closed) return WMX3C_ERR_STATE;

        wmx3Api::CoreMotionLogInput input;
        input.axisSelection.axisCount = 1;
        input.axisSelection.axis[0] = static_cast<int>(axis);
        auto& fields = input.axisOptions;
        fields.commandPos = fields.feedbackPos = true;
        fields.commandVelocity = fields.feedbackVelocity = true;
        fields.opState = fields.detailOpState = true;

        // The SDK output occupies several MiB. Allocate once, before acquiring
        // the channel, and keep it off the calling thread's stack.
        auto batch = std::make_unique<wmx3Api::CoreMotionLogOutput>();
        int result = log_.OpenMemoryLogBuffer(channel);
        if (result) return result;
        channel_ = channel;
        state_ = State::opened;
        try {
            result = log_.SetMemoryLog(channel_, &input);
            if (!result) result = log_.StartMemoryLog(channel_);
            if (!result) {
                state_ = State::recording;
                result = confirm_change();
            }
        } catch (...) {
            close();
            throw;
        }
        if (result) {
            close();
            return result;
        }
        batch_ = std::move(batch);
        next_ = end_ = 0;
        return WMX3C_OK;
    }

    int read(wmx3c_log_sample* samples, uint32_t capacity, uint32_t* count, uint32_t* overflow) {
        if (!samples || !capacity || !count || !overflow || count == overflow)
            return WMX3C_ERR_ARGUMENT;
        if (!batch_) return WMX3C_ERR_STATE;

        // Fetch at most once per read. Do not overwrite a partially consumed
        // batch or report its overflow a second time.
        if (next_ == end_) {
            int result = log_.GetMemoryLogData(channel_, batch_.get());
            if (result) return result;
            if (batch_->count > wmx3Api::constants::maxLogOutputDataSize)
                return WMX3C_ERR_INTERNAL;
            next_ = 0;
            end_ = batch_->count;
        }
        const uint32_t n = std::min(capacity, end_ - next_);
        for (uint32_t i = 0; i < n; ++i) {
            const auto index = next_ + i;
            // Slot 0 is the first selected axis, even if its axis ID is nonzero.
            const auto& axis = batch_->axisData[index][0];
            samples[i] = {batch_->cycleCounter[index], axis.commandPos, axis.feedbackPos,
                          axis.commandVelocity, axis.feedbackVelocity, axis.opState, axis.detailOpState};
        }
        *overflow = next_ == 0 && batch_->overflowFlag;
        *count = n;
        next_ += n;
        return WMX3C_OK;
    }

    int stop() {
        if (state_ != State::recording) return WMX3C_ERR_STATE;
        // The stop command can still see the previous cycle's state just
        // after start, even when GetMemoryLogStatus reports Running.
        const int result = retry_log_change(wmx3Api::LogErrorCode::CurrentlyNotCollectingLogData,
                                            [&] { return log_.StopMemoryLog(channel_); });
        if (result) return result;
        state_ = State::stopped;
        return confirm_change();
    }

    int close() {
        if (state_ == State::closed) return WMX3C_OK;
        const int stopped = state_ == State::recording ? stop() : WMX3C_OK;
        // The channel can still be busy after the status reports Idle.
        const int closed = retry_log_change(wmx3Api::LogErrorCode::CurrentlyCollectingLogData,
                                            [&] { return log_.CloseMemoryLogBuffer(channel_); });
        if (!closed) {
            state_ = State::closed;
            batch_.reset();
            return WMX3C_OK;
        }
        return stopped ? stopped : closed;
    }

private:
    template<class F>
    static int retry_log_change(int transient, F change) {
        using namespace std::chrono;
        const auto deadline = steady_clock::now() + milliseconds(100);
        for (;;) {
            const int result = change();
            if ((result != transient &&
                 result != wmx3Api::ErrorCode::PrevSettingsBeingApplied) ||
                steady_clock::now() >= deadline) return result;
            std::this_thread::sleep_for(milliseconds(1));
        }
    }

    // Start/Stop are applied at a cycle boundary. Query until the change
    // is visible before permitting an immediate stop, final read or close.
    int confirm_change() {
        using namespace std::chrono;
        wmx3Api::MemoryLogStatus status;
        const auto deadline = steady_clock::now() + milliseconds(100);
        for (;;) {
            const int result = log_.GetMemoryLogStatus(channel_, &status);
            if (!result) {
                const bool running = status.logState == wmx3Api::LogState::Running;
                return running == (state_ == State::recording) ? WMX3C_OK : WMX3C_ERR_STATE;
            }
            if (result != wmx3Api::ErrorCode::PrevSettingsBeingApplied ||
                steady_clock::now() >= deadline) return result;
            std::this_thread::sleep_for(milliseconds(1));
        }
    }

    enum class State { closed, opened, recording, stopped };
    State state_ = State::closed;
    wmx3Api::Log log_;
    uint32_t channel_ = 0;
    std::unique_ptr<wmx3Api::CoreMotionLogOutput> batch_;
    uint32_t next_ = 0;
    uint32_t end_ = 0;
};
