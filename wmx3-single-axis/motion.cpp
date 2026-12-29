#include <WMX3Api.h>
#include <CoreMotionApi.h>
#include <AdvancedMotionApi.h>
#include <IOApi.h>
#include <EventApi.h>
#include <future>
#include <LogApi.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

using namespace wmx3Api;
using namespace std::chrono_literals;

namespace {
constexpr int axis = 0;
constexpr int follower = 1;
constexpr double follower_distance = 500;
constexpr unsigned channel = 0;
constexpr unsigned timeout_ms = 3000;
constexpr double distance = 1000;

void check(int code, const char* operation) {
    if (code != 0) {
        throw std::runtime_error(std::string(operation) + ": WMX3 error " + std::to_string(code));
    }
}

void report_cleanup(int code, const char* operation) {
    if (code != 0) {
        std::cerr << operation << ": WMX3 error " << code << '\n';
    }
}

struct Session {
    WMX3Api api;
    CoreMotion core{&api};
    Log log{&api};
    bool opened = false;
    bool communicating = false;
    bool servo = false;
    bool follower_servo = false;
    bool path_buffer = false;
    bool path_completed = false;
    bool signal_configured = false;
    int position_event = -1;
    bool output_byte_configured = false;
    unsigned char original_output_byte = 0;
    bool follower_feedback_configured = false;
    Config::FeedbackParam original_follower_feedback;
    unsigned char original_signal = 0;
    bool motion_configured = false;
    Config::MotionParam original_motion;
    bool buffer = false;
    bool recording = false;
    bool feedback_configured = false;
    Config::FeedbackParam original_feedback;

    ~Session() {
        if (position_event >= 0) {
            EventControl events(&api);
            report_cleanup(events.RemoveEvent(position_event), "Remove position event");
        }
        if (path_buffer) {
            AdvancedMotion advanced(&api);
            if (!path_completed) {
                report_cleanup(advanced.advMotion->StopPathIntplLookahead(channel), "Stop path");
            }
            report_cleanup(advanced.advMotion->FreePathIntplLookaheadBuffer(channel), "Free path buffer");
        }
        if (follower_servo) {
            report_cleanup(core.motion->Stop(follower), "Stop axis 1");
            report_cleanup(core.axisControl->SetServoOn(follower, false, timeout_ms), "Servo off axis 1");
        }
        if (servo) {
            report_cleanup(core.motion->Stop(axis), "Stop");
            report_cleanup(core.axisControl->SetServoOn(axis, false, timeout_ms), "Servo off");
        }
        if (recording) report_cleanup(log.StopMemoryLog(channel), "Stop memory log");
        if (buffer) report_cleanup(log.CloseMemoryLogBuffer(channel), "Close memory log");
        if (signal_configured) {
            IO io(&api);
            report_cleanup(io.SetOutBit(0, 0, original_signal), "Restore simulated output");
        }
        if (output_byte_configured) {
            IO io(&api);
            report_cleanup(io.SetOutByte(0, original_output_byte), "Restore simulated output byte");
        }
        if (follower_feedback_configured) {
            report_cleanup(core.config->SetFeedbackParam(follower, &original_follower_feedback), "Restore axis 1 feedback parameters");
        }
        if (motion_configured) {
            report_cleanup(core.config->SetMotionParam(axis, &original_motion), "Restore motion parameters");
        }
        if (feedback_configured) {
            report_cleanup(core.config->SetFeedbackParam(axis, &original_feedback), "Restore feedback parameters");
        }
        if (communicating) report_cleanup(api.StopCommunication(timeout_ms), "Stop communication");
        if (opened) report_cleanup(api.CloseDevice(), "Close device");
    }

    void open(const std::filesystem::path& sdk) {
#ifdef _WIN32
        const auto sdk_directory = sdk.wstring() + L"\\";
#else
        const auto sdk_directory = sdk.string() + "/";
#endif
        check(api.CreateDevice(sdk_directory.c_str(), DeviceType::DeviceTypeNormal, timeout_ms),
              "CreateDevice");
        opened = true;
        ModulesInfoA modules;
        check(api.GetModulesInfo(&modules), "GetModulesInfo");
        int platforms = 0;
        for (int i = 0; i < modules.numOfModule; ++i) {
            const auto& module = modules.modules[i];
            if (module.type != ModuleType::Platform) continue;
            if (module.id != ModuleId::SimuPlatform) {
                throw std::runtime_error("Only the simulation platform is supported");
            }
            ++platforms;
        }
        if (platforms != 1) throw std::runtime_error("Expected exactly one simulation platform");
        CoreMotionStatus status;
        check(core.GetStatus(&status), "GetStatus");
        if (status.engineState == EngineState::Communicating) {
            throw std::runtime_error("Stop existing communication before running this sample");
        }
        check(api.StartCommunication(timeout_ms), "StartCommunication");
        communicating = true;
        check(core.axisControl->SetServoOn(axis, true, timeout_ms), "Servo on");
        servo = true;
    }

    void move(const std::wstring& mode, double origin, double velocity, double acceleration) {
        const auto profile = Profile::SetupTrapezoidal(velocity, acceleration, acceleration);
        Motion::PosCommand outbound(axis, origin + distance, profile);
        Motion::PosCommand inbound(axis, origin, profile);
        check(core.motion->StartPos(&outbound), "Start outbound");

        if (mode == L"wait") {
            check(core.motion->Wait(axis, timeout_ms), "Wait until outbound is idle");
            check(core.motion->StartPos(&inbound), "Start return");
        } else if (mode == L"trigger") {
            Motion::WaitCondition started;
            started.axisCount = 1;
            started.axis[0] = axis;
            started.waitConditionType = Motion::WaitConditionType::MotionStarted;
            check(core.motion->Wait(&started, timeout_ms), "Wait for outbound start");
            inbound.SetTrigger(Trigger(axis, TriggerType::AxisIdle, 0));
            check(core.motion->StartPos(&inbound), "Arm return");
        }
    }

    void start_corner(double origin, double follower_origin, double radius, double middle = 0,
                      bool signal = false, bool engine_signal = false,
                      bool append = false, int corner_trigger = 0, bool auto_idle = false, double path_speed = 4000,
                      unsigned capacity = 0, bool timed_output = false, bool scan = false) {
        AdvancedMotion advanced(&api);
        auto& path = *advanced.advMotion;
        check(path.CreatePathIntplLookaheadBuffer(channel, capacity ? capacity : (middle > 0 ? 3000 : 1000)), "Create path buffer");
        path_buffer = true;
        AdvMotion::PathIntplLookaheadConfiguration config;
        config.axisCount = 2;
        config.axis[0] = axis;
        config.axis[1] = follower;
        config.compositeVel = path_speed;
        config.compositeAcc = 40000;
        config.sampleDistance = 2;
        config.coordinateType = AdvMotion::PathIntplLookaheadCoordinateType::Absolute;
        config.stopOnEmptyBuffer = !append || auto_idle;
        check(path.SetPathIntplLookaheadConfiguration(channel, &config), "Configure path");
        auto points = std::make_unique<AdvMotion::PathIntplLookaheadCommand>();
        const unsigned segments = middle > 0 ? 4 : (signal ? 1 : 2);
        // Queue ON/OFF pairs for three inspection marks on the first line.
        const unsigned first = scan ? 6 : (engine_signal || corner_trigger > 0) ? 1 : 0;
        const unsigned output_segment = corner_trigger == 120 ? 1 : 0;
        points->numPoints = segments + first;
        for (unsigned j = 0; j < first; ++j) {
            auto& point = points->point[output_segment + j];
            point.type = AdvMotion::PathIntplLookaheadSegmentType::SetOutputBit;
            auto& output = point.data.setOutputBit;
            output.type = timed_output ? AdvMotion::PathIntplOutputType::CompletedTime :
                AdvMotion::PathIntplOutputType::CompletedDist;
            output.triggerValue = timed_output ? 200 : (corner_trigger > 0 ? corner_trigger : 500);
            output.source = AdvMotion::PathIntplOutputSource::IOOutput;
            output.byteAddress = 0;
            output.bitAddress = 0;
            output.value = j % 2 == 0;
            if (scan) {
                // ON at 100, 150, 200 ms or 200, 400, 600 units. OFF after 10 ms or 40 units.
                output.triggerValue = timed_output ? 100 + 50 * (j / 2) + 10 * (j % 2)
                                                   : 200 + 200 * (j / 2) + 40 * (j % 2);
            }
        }
        for (unsigned i = 0; i < segments; ++i) {
            auto& point = points->point[i + (i >= output_segment ? first : 0)];
            point.type = AdvMotion::PathIntplLookaheadSegmentType::Linear;
            auto& line = point.data.linear;
            line.axisCount = 2;
            line.axis[0] = axis;
            line.axis[1] = follower;
            line.target[0] = origin + (i >= 2 ? 2 * distance : distance);
            line.target[1] = follower_origin + (i == 0 ? 0 : (i + 1 == segments ? follower_distance : middle));
            line.smoothRadius = i + 1 < segments ? radius : 0;
        }
        points->numPoints = append ? 1 : segments + first;
        check(path.AddPathIntplLookaheadCommand(channel, points.get()), "Queue lookahead path");
        check(path.StartPathIntplLookahead(channel), "Start lookahead path");
    }

    void capture(const std::wstring& mode, std::ostream& csv, double velocity, double acceleration) {
        const bool double_arm = mode == L"double-arm-ab" || mode == L"double-arm-ba";
        const bool edge_stop = mode == L"return-stop-before" || mode == L"return-stop-after";
        const bool retry_append = mode == L"append-retry-early" || mode == L"append-retry-late";
        const bool scan = mode.rfind(L"scan-", 0) == 0;
        const bool timed_output = mode.rfind(L"time-output-", 0) == 0 || mode.rfind(L"scan-time-", 0) == 0;
        const bool compare_output = scan || timed_output || mode.rfind(L"distance-output-", 0) == 0;
        const bool trigger_change = double_arm || edge_stop || mode == L"armed-override" || mode == L"armed-stop";
        const bool event_repeat = mode == L"event-once" || mode == L"event-repeat";
        const bool buffer_test = retry_append || mode == L"append-capacity-low" || mode == L"append-capacity-high";
        const bool axis_stop = mode == L"stop-paired-axis" || mode == L"stop-linear-axis";
        const bool new_probe = trigger_change || event_repeat || buffer_test || axis_stop;
        int setup_result = 0;
        int retry_first = -1;
        int retry_second = -1;
        long long retry_first_cycle = -1;
        long long retry_second_cycle = -1;
        unsigned remaining_before = 0;
        unsigned remaining_after = 0;
        const bool registration = event_repeat || mode.rfind(L"register-", 0) == 0;
        const bool delayed_repeat = mode.rfind(L"delayed-repeat-", 0) == 0;
        const bool speed_output = mode == L"path-output-normal" || mode == L"path-output-slow" || mode == L"path-output-preset";
        const bool concurrent_wait = mode.rfind(L"wait-race-", 0) == 0;
        long long probe_cycle = -1;
        long long result_cycle = -1;
        long long wait_entry = -1;
        int probe_result = 0;
        int wait_result = 0;
        const bool pause_override = mode == L"pause-target-ahead" || mode == L"pause-target-behind";
        const bool pause_cruise = pause_override || mode == L"pause-cruise";
        const double pause_target = mode == L"pause-target-ahead" ? 1200 : 600;
        const bool pause = pause_cruise || mode == L"pause-decel";
        const bool auto_idle = mode == L"path-append-idle";
        const bool append = buffer_test || auto_idle || mode == L"path-append" || mode == L"path-append-late";
        const bool wait_reissue = concurrent_wait || mode == L"completion-reissue";
        const bool completion = wait_reissue || mode == L"completion";
        const bool path_resume = mode == L"path-stop-before" || mode == L"path-stop-after";
        const bool corner_output = compare_output || speed_output || path_resume || mode.rfind(L"output-", 0) == 0;
        long long event_cycle = -1;
        long long second_event = -1;
        long long completion_idle = -1;
        const bool signal = mode == L"signal-app" || mode == L"signal-engine";
        const bool zigzag = mode == L"zigzag-long" || mode == L"zigzag-short";
        const bool axis_limit = mode == L"linear-free" || mode == L"linear-limit";
        const bool retarget_edge = mode == L"retarget-close" || mode == L"retarget-passed";
        int override_result = 0;
        const bool same_target_stop = mode == L"pause-compare-cruise" || mode == L"pause-compare-decel";
        const bool restart = same_target_stop || mode == L"stop-cruise" || mode == L"stop-decel";
        const bool stop_cruise = mode == L"stop-cruise" || mode == L"pause-compare-cruise";
        const double stop_threshold = stop_cruise ? 500 : (same_target_stop ? 900 : 925);
        long long restart_cycle = -1;
        const bool retarget = retarget_edge || mode == L"retarget-far" || mode == L"retarget-near";
        const double revised_distance = mode == L"retarget-far" ? 1500 :
            (mode == L"retarget-close" ? 570 : (mode == L"retarget-passed" ? 450 : 650));
        long long request_cycle = -1;
        const bool corner = append || corner_output || zigzag || signal || mode == L"corner-stop" || mode == L"corner-blend";
        const bool two_axes = axis_stop || corner || completion || axis_limit || mode == L"paired" || mode == L"coordinated" || mode == L"linear";
        if (two_axes) {
            check(core.axisControl->SetServoOn(follower, true, timeout_ms), "Servo on axis 1");
            follower_servo = true;
        }
        if (mode == L"status" || completion || delayed_repeat) {
            check(core.config->GetFeedbackParam(axis, &original_feedback), "GetFeedbackParam");
            auto feedback = original_feedback;
            feedback.inPosWidth = 20;
            feedback.posSetWidth = 1;
            feedback.delayedPosSetWidth = 1;
            feedback.delayedPosSetMilliseconds = 20;
            check(core.config->SetFeedbackParam(axis, &feedback), "SetFeedbackParam");
            feedback_configured = true;
            if (completion) {
                check(core.config->GetFeedbackParam(follower, &original_follower_feedback), "Read axis 1 feedback parameters");
                auto other = original_follower_feedback;
                other.inPosWidth = 20;
                other.posSetWidth = 1;
                other.delayedPosSetWidth = 1;
                other.delayedPosSetMilliseconds = 20;
                check(core.config->SetFeedbackParam(follower, &other), "Set axis 1 feedback parameters");
                follower_feedback_configured = true;
            }
        }
        if (axis_limit) {
            check(core.config->GetMotionParam(axis, &original_motion), "Read motion parameters");
            auto motion = original_motion;
            motion.linearIntplProfileCalcMode = Config::LinearIntplProfileCalcMode::AxisLimit;
            check(core.config->SetMotionParam(axis, &motion), "Select AxisLimit profile mode");
            motion_configured = true;
        }
        IO io(&api);
        if (corner_output) {
            check(io.GetOutByte(0, &original_output_byte), "Read simulated output byte");
            output_byte_configured = true;
            check(io.SetOutByte(0, original_output_byte & ~7u), "Clear simulated output bits");
        } else if (signal || registration) {
            check(io.GetOutBit(0, 0, &original_signal), "Read simulated output");
            signal_configured = true;
            check(io.SetOutBit(0, 0, 0), "Clear simulated output");
        }
        CoreMotionStatus initial;
        check(core.GetStatus(&initial), "GetStatus");
        const double origin = initial.axesStatus[axis].posCmd;
        const double follower_origin = initial.axesStatus[follower].posCmd;
        AxisSelection axes;
        axes.axisCount = 1;
        axes.axis[0] = axis;
        if (two_axes) {
            axes.axisCount = 2;
            axes.axis[1] = follower;
        }
        MemoryLogOptions options;
        check(log.OpenMemoryLogBuffer(channel), "OpenMemoryLogBuffer");
        buffer = true;
        check(log.SetMemoryLog(channel, &axes, &options), "SetMemoryLog");
        if (signal || corner_output || registration) {
            IOAddress output(0, 0, 1);
            check(log.SetMemoryIOLog(channel, nullptr, 0, &output, 1), "Log simulated output");
        }
        check(log.StartMemoryLog(channel), "StartMemoryLog");
        recording = true;

        std::this_thread::sleep_for(30ms);
        if (corner) {
            const double middle = zigzag ? (mode == L"zigzag-long" ? 350 : 100) : 0;
            const double radius = zigzag ? 40 :
                (mode == L"corner-blend" || mode.rfind(L"output-rounded", 0) == 0 || append || path_resume || speed_output || compare_output ? 150 : 0);
            const int trigger = !corner_output ? 0 : (compare_output ? 600 : speed_output || path_resume || mode.back() == L'1' ? 850 : (mode.back() == L'2' ? 970 : 120));
            start_corner(origin, follower_origin, radius, middle, signal, mode == L"signal-engine", append, trigger,
                         auto_idle, mode == L"path-output-preset" ||
                         (compare_output && mode.find(L"-slow") != std::wstring::npos) ? 2000 : 4000,
                         buffer_test ? (retry_append || mode == L"append-capacity-low" ? 600 : 3000) : 0,
                         timed_output, scan);
        } else if (two_axes) {
            const auto profile = Profile::SetupTrapezoidal(velocity, acceleration, acceleration);
            if (mode == L"paired" || mode == L"stop-paired-axis" || completion) {
                Motion::PosCommand commands[] = {
                    {axis, origin + distance, profile},
                    {follower, follower_origin + follower_distance, profile},
                };
                check(core.motion->StartPos(2, commands), "Start both position commands");
            } else if (mode == L"linear" || mode == L"stop-linear-axis" || axis_limit) {
                Motion::LinearIntplCommand command;
                command.axisCount = 2;
                command.axis[0] = axis;
                command.axis[1] = follower;
                command.target[0] = origin + distance;
                command.target[1] = follower_origin + follower_distance;
                command.profile = profile;
                if (axis_limit) {
                    command.maxVelocity[0] = 10000;
                    command.maxVelocity[1] = mode == L"linear-limit" ? 1000 : 10000;
                }
                check(core.motion->StartLinearIntplPos(&command), "Start linear interpolation");
            } else {
                AdvancedMotion advanced(&api);
                AdvMotion::CoordinatedPosCommand command;
                command.posCommand.axis = axis;
                command.posCommand.target = origin + distance;
                command.posCommand.profile = profile;
                command.axis2 = follower;
                command.axis2Target = follower_origin + follower_distance;
                command.axis2SmoothRatio = 0;
                check(advanced.advMotion->StartCoordinatedPos(&command), "Start coordinated positioning");
            }
        } else {
            move(mode, origin, velocity, acceleration);
        }
        int action_result = 0;
        int resume_result = 0;
        if (trigger_change || buffer_test || axis_stop) {
            CoreMotionStatus status;
            const auto profile = Profile::SetupTrapezoidal(velocity, acceleration, acceleration);
            if (trigger_change) {
                Motion::WaitCondition started;
                started.axisCount = 1;
                started.axis[0] = axis;
                started.waitConditionType = Motion::WaitConditionType::MotionStarted;
                check(core.motion->Wait(&started, timeout_ms), "Wait before arming");
                Motion::PosCommand inbound(axis, origin + (double_arm ? (mode == L"double-arm-ab" ? 100 : 200) : 0), profile);
                inbound.SetTrigger(Trigger(axis, TriggerType::AxisIdle, 0));
                setup_result = core.motion->StartPos(&inbound);
                check(setup_result, "Arm return");
            }
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            do {
                check(core.GetStatus(&status), "Observe action threshold");
                const auto& x = status.axesStatus[axis];
                const bool ready = mode == L"return-stop-after" ? x.velocityCmd < -1 :
                    x.posCmd - origin >= (buffer_test ? 120 : mode == L"return-stop-before" ? 999 : 300);
                if (ready) {
                    probe_cycle = status.cycleCounter[0];
                    break;
                }
                std::this_thread::yield();
            } while (std::chrono::steady_clock::now() < deadline);
            if (probe_cycle < 0) throw std::runtime_error("Action threshold timed out");
            if (buffer_test) {
                AdvancedMotion advanced(&api);
                auto& path = *advanced.advMotion;
                AdvMotion::PathIntplLookaheadStatus before, after;
                check(path.GetPathIntplLookaheadStatus(channel, &before), "Read buffer before append");
                auto next = std::make_unique<AdvMotion::PathIntplLookaheadCommand>();
                next->numPoints = 2;
                for (unsigned i = 0; i < 2; ++i) {
                    auto& point = next->point[i];
                    point.type = AdvMotion::PathIntplLookaheadSegmentType::Linear;
                    auto& line = point.data.linear;
                    line.axisCount = 2;
                    line.axis[0] = axis;
                    line.axis[1] = follower;
                    line.target[0] = origin + distance;
                    line.target[1] = follower_origin + 500 * (i + 1);
                }
                probe_result = path.AddPathIntplLookaheadCommand(channel, next.get());
                check(path.GetPathIntplLookaheadStatus(channel, &after), "Read buffer after append");
                remaining_before = before.remainCommandCount;
                remaining_after = after.remainCommandCount;
                check(core.GetStatus(&status), "Read after append");
                result_cycle = status.cycleCounter[0];
                if (retry_append) {
                    if (probe_result == 0) throw std::runtime_error("Expected the original append to exceed capacity");
                    const auto retry_deadline = std::chrono::steady_clock::now() + 2s;
                    auto add_when = [&](double x, double y, long long& marker) {
                        do {
                            check(core.GetStatus(&status), "Read before retry");
                            if (status.axesStatus[axis].posCmd - origin >= x &&
                                status.axesStatus[follower].posCmd - follower_origin >= y) {
                                marker = status.cycleCounter[0];
                                return path.AddPathIntplLookaheadCommand(channel, next.get());
                            }
                            std::this_thread::yield();
                        } while (std::chrono::steady_clock::now() < retry_deadline);
                        throw std::runtime_error("Retry threshold timed out");
                    };
                    next->numPoints = 1;
                    retry_first = add_when(mode == L"append-retry-early" ? 500 : 1000, 0, retry_first_cycle);
                    check(retry_first, "Retry first segment");
                    next->point[0].data.linear.target[1] = follower_origin + 1000;
                    retry_second = add_when(1000, mode == L"append-retry-early" ? 250 : 500, retry_second_cycle);
                    check(retry_second, "Retry second segment");
                }
                const auto end = std::chrono::steady_clock::now() + 2s;
                do {
                    check(core.GetStatus(&status), "Read path endpoint");
                    const auto& y = status.axesStatus[follower];
                    if (std::abs(y.posCmd - follower_origin - (probe_result == 0 || retry_append ? 1000 : 0)) < 0.001 &&
                        status.axesStatus[axis].posCmd - origin >= distance - 0.001 &&
                        std::abs(y.velocityCmd) < 0.001) break;
                    std::this_thread::sleep_for(1ms);
                } while (std::chrono::steady_clock::now() < end);
                check(path.StopPathIntplLookahead(channel), "Finish path");
            } else {
                if (double_arm) {
                    Motion::PosCommand next(axis, origin + (mode == L"double-arm-ab" ? 200 : 100), profile);
                    next.SetTrigger(Trigger(axis, TriggerType::AxisIdle, 0));
                    probe_result = core.motion->StartPos(&next);
                } else if (mode == L"armed-override") {
                    Motion::PosCommand update(axis, origin + 700, profile);
                    probe_result = core.motion->OverridePos(&update);
                } else {
                    probe_result = core.motion->Stop(axis_stop ? follower : axis);
                }
                check(core.GetStatus(&status), "Read after motion action");
                result_cycle = status.cycleCounter[0];
            }
        } else if (registration || speed_output || delayed_repeat) {
            CoreMotionStatus status;
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            const double threshold = mode == L"register-before" || event_repeat ? 400 : mode == L"register-return" ? 750 :
                registration ? 550 : 500;
            do {
                check(core.GetStatus(&status), "Read before probe");
                const auto& state = status.axesStatus[axis];
                const bool ready = delayed_repeat ? state.delayedPosSet && state.posCmd - origin >= distance - 0.01 :
                    state.posCmd - origin >= threshold && state.velocityCmd > 0;
                if (ready) {
                    probe_cycle = status.cycleCounter[0];
                    break;
                }
                std::this_thread::yield();
            } while (std::chrono::steady_clock::now() < deadline);
            if (probe_cycle < 0) throw std::runtime_error("Probe did not reach its condition");
            if (registration) {
                EventControl events(&api);
                CoreMotionEventInput condition;
                condition.inputFunction = CoreMotionEventInput::GreaterPos;
                condition.input.greaterPos = {axis, origin + 500, false, false, false, false};
                IOEventOutput output;
                output.outputFunction = IOEventOutput::SetIOOutBit;
                output.output.setIOOutBit = {0, 0, false, event_repeat};
                EventOption options;
                options.enable = true;
                options.singleShot = false;
                options.disableAfterActivate = mode != L"event-repeat";
                probe_result = events.SetEvent(&position_event, &condition, &output, &options);
            } else if (delayed_repeat) {
                const double target = mode == L"delayed-repeat-short" ? 1010 : 1500;
                Motion::PosCommand next(axis, origin + target, Profile::SetupTrapezoidal(velocity, acceleration, acceleration));
                probe_result = core.motion->StartPos(&next);
            } else if (mode == L"path-output-slow") {
                AdvancedMotion advanced(&api);
                probe_result = advanced.advMotion->OverridePathIntplVelocityMultiplier(axis, 0.5);
            }
            check(core.GetStatus(&status), "Read after probe");
            result_cycle = status.cycleCounter[0];
            if (mode == L"register-return" || event_repeat) {
                check(core.motion->Wait(axis, timeout_ms), "Wait before return");
                Motion::PosCommand back(axis, origin, Profile::SetupTrapezoidal(velocity, acceleration, acceleration));
                check(core.motion->StartPos(&back), "Cross threshold on return");
                if (event_repeat) {
                    check(core.motion->Wait(axis, timeout_ms), "Wait before third crossing");
                    Motion::PosCommand again(axis, origin + distance, Profile::SetupTrapezoidal(velocity, acceleration, acceleration));
                    check(core.motion->StartPos(&again), "Cross threshold again");
                }
            }
        } else if (pause || append || path_resume) {
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            bool ready = false;
            CoreMotionStatus status;
            while (std::chrono::steady_clock::now() < deadline) {
                check(core.GetStatus(&status), "Read motion before action");
                const auto& state = status.axesStatus[axis];
                const bool cruise = state.velocityCmd >= velocity - 1;
                if (path_resume ? state.posCmd - origin >= (mode == L"path-stop-before" ? 780 : 860) :
                    append ? (mode == L"path-append-late" || auto_idle ?
                    state.posCmd - origin >= distance && std::abs(state.velocityCmd) < 0.001 :
                    state.posCmd - origin >= 300) :
                    (state.opState == OperationState::Pos && state.velocityCmd > 0 &&
                     state.posCmd - origin >= (pause_cruise ? 500 : 900) &&
                     cruise == pause_cruise)) {
                    ready = true;
                    break;
                }
                std::this_thread::yield();
            }
            if (!ready) throw std::runtime_error("Motion action window timed out");
            event_cycle = status.cycleCounter[0];
            if (pause) {
                check(core.motion->Pause(axis), "Pause positioning");
                const auto stop_deadline = std::chrono::steady_clock::now() + 1s;
                do {
                    check(core.GetStatus(&status), "Read paused state");
                    if (status.axesStatus[axis].motionPaused && std::abs(status.axesStatus[axis].velocityCmd) < 0.001) break;
                    std::this_thread::sleep_for(1ms);
                } while (std::chrono::steady_clock::now() < stop_deadline);
                if (!status.axesStatus[axis].motionPaused || std::abs(status.axesStatus[axis].velocityCmd) >= 0.001) {
                    throw std::runtime_error("Axis did not pause at rest");
                }
                std::this_thread::sleep_for(100ms);
                check(core.GetStatus(&status), "Read state before Resume");
                second_event = status.cycleCounter[0];
                if (pause_override) {
                    Motion::PosCommand update;
                    update.axis = axis;
                    update.target = origin + pause_target;
                    action_result = core.motion->OverridePos(&update);
                }
                resume_result = core.motion->Resume(axis);
                if (!pause_override) check(resume_result, "Resume positioning");
            } else if (path_resume) {
                AdvancedMotion advanced(&api);
                auto& path = *advanced.advMotion;
                check(path.StopPathIntplLookahead(channel), "Stop path");
                const auto end = std::chrono::steady_clock::now() + 1s;
                AdvMotion::PathIntplLookaheadStatus state;
                do {
                    check(path.GetPathIntplLookaheadStatus(channel, &state), "Read stopped path");
                    if (state.state == AdvMotion::PathIntplLookaheadState::Stopped) break;
                    std::this_thread::sleep_for(1ms);
                } while (std::chrono::steady_clock::now() < end);
                if (state.state != AdvMotion::PathIntplLookaheadState::Stopped) throw std::runtime_error("Path stop timed out");
                check(core.GetStatus(&status), "Read before path restart");
                second_event = status.cycleCounter[0];
                resume_result = path.StartPathIntplLookahead(channel);
                check(resume_result, "Restart path");
            } else {
                AdvancedMotion advanced(&api);
                auto& path = *advanced.advMotion;
                auto next = std::make_unique<AdvMotion::PathIntplLookaheadCommand>();
                next->numPoints = 1;
                auto& point = next->point[0];
                point.type = AdvMotion::PathIntplLookaheadSegmentType::Linear;
                auto& line = point.data.linear;
                line.axisCount = 2;
                line.axis[0] = axis;
                line.axis[1] = follower;
                line.target[0] = origin + distance;
                line.target[1] = follower_origin + follower_distance;
                check(path.AddPathIntplLookaheadCommand(channel, next.get()), "Append second segment");
                if (auto_idle) {
                    std::this_thread::sleep_for(80ms);
                    check(core.GetStatus(&status), "Read after append without Start");
                    if (status.axesStatus[follower].posCmd - follower_origin < 0.001) {
                        second_event = status.cycleCounter[0];
                        resume_result = path.StartPathIntplLookahead(channel);
                        check(resume_result, "Restart after empty buffer");
                    }
                }
                const auto end = std::chrono::steady_clock::now() + 2s;
                do {
                    check(core.GetStatus(&status), "Read appended path status");
                    if (std::abs(status.axesStatus[follower].posCmd - follower_origin - follower_distance) < 0.001) break;
                    std::this_thread::sleep_for(1ms);
                } while (std::chrono::steady_clock::now() < end);
                if (!auto_idle) check(path.StopPathIntplLookahead(channel), "Finish appended path");
            }
        } else if (completion) {
            if (concurrent_wait) {
                auto waiter = std::async(std::launch::async, [&] {
                    CoreMotion wait_core(&api);
                    Motion::WaitCondition both;
                    both.axisCount = 2;
                    both.axis[0] = axis;
                    both.axis[1] = follower;
                    both.waitConditionType = Motion::WaitConditionType::AxisIdle;
                    CoreMotionStatus status;
                    check(wait_core.GetStatus(&status), "Read before dual Wait");
                    wait_entry = status.cycleCounter[0];
                    wait_result = wait_core.motion->Wait(&both, timeout_ms);
                    check(wait_core.GetStatus(&status), "Read after dual Wait");
                    completion_idle = status.cycleCounter[0];
                });
                CoreMotionStatus status;
                const double threshold = mode == L"wait-race-early" ? 900 : mode == L"wait-race-edge" ? 999 : 1000;
                const auto deadline = std::chrono::steady_clock::now() + 1s;
                do {
                    check(core.GetStatus(&status), "Read before concurrent reissue");
                    if (status.axesStatus[follower].opState == OperationState::Idle &&
                        status.axesStatus[follower].posCmd >= follower_origin + follower_distance - 0.01 &&
                        status.axesStatus[axis].posCmd >= origin + threshold &&
                        (mode != L"wait-race-late" || status.axesStatus[axis].opState == OperationState::Idle)) {
                        probe_cycle = status.cycleCounter[0];
                        break;
                    }
                    std::this_thread::yield();
                } while (std::chrono::steady_clock::now() < deadline);
                if (probe_cycle < 0) throw std::runtime_error("Concurrent reissue timed out");
                Motion::PosCommand next(follower, follower_origin + 1500,
                    Profile::SetupTrapezoidal(velocity, acceleration, acceleration));
                probe_result = core.motion->StartPos(&next);
                check(core.GetStatus(&status), "Read after concurrent reissue");
                result_cycle = status.cycleCounter[0];
                waiter.get();
            } else {
            if (wait_reissue) {
                check(core.motion->Wait(follower, timeout_ms), "Wait for axis 1 first move");
                CoreMotionStatus status;
                check(core.GetStatus(&status), "Read before axis 1 reissue");
                if (status.axesStatus[axis].opState == OperationState::Idle) throw std::runtime_error("Axis 0 already completed");
                event_cycle = status.cycleCounter[0];
                Motion::PosCommand next(follower, follower_origin + 1500,
                    Profile::SetupTrapezoidal(velocity, acceleration, acceleration));
                check(core.motion->StartPos(&next), "Reissue axis 1 move");
                Motion::WaitCondition started;
                started.axisCount = 1;
                started.axis[0] = follower;
                started.waitConditionType = Motion::WaitConditionType::MotionStarted;
                check(core.motion->Wait(&started, timeout_ms), "Confirm second move started before dual wait");
            }
            Motion::WaitCondition both;
            both.axisCount = 2;
            both.axis[0] = axis;
            both.axis[1] = follower;
            both.waitConditionType = Motion::WaitConditionType::AxisIdle;
            check(core.motion->Wait(&both, timeout_ms), "Wait for both axes");
            CoreMotionStatus status;
            check(core.GetStatus(&status), "Read first status after Wait");
            completion_idle = status.cycleCounter[0];
            }
        } else if (mode == L"signal-app") {
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (std::chrono::steady_clock::now() < deadline) {
                CoreMotionStatus status;
                check(core.GetStatus(&status), "Read position for software output");
                if (status.axesStatus[axis].posCmd - origin >= 500) {
                    request_cycle = status.cycleCounter[0];
                    check(io.SetOutBit(0, 0, 1), "Set simulated output from app");
                    break;
                }
                std::this_thread::sleep_for(1ms);
            }
            if (request_cycle < 0) throw std::runtime_error("Software output timed out");
        } else if (restart) {
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (std::chrono::steady_clock::now() < deadline) {
                CoreMotionStatus status;
                check(core.GetStatus(&status), "Read position before Stop");
                const auto& state = status.axesStatus[axis];
                const double offset = state.posCmd - origin;
                if (offset >= stop_threshold && state.opState == OperationState::Pos) {
                    const bool cruising = state.velocityCmd >= velocity - 1;
                    if (state.velocityCmd <= 0 || cruising != stop_cruise) {
                        throw std::runtime_error("Missed the requested motion phase");
                    }
                    request_cycle = status.cycleCounter[0];
                    check(core.motion->Stop(axis, same_target_stop ? acceleration : 20000), "Stop with explicit deceleration");
                    check(core.motion->Wait(axis, timeout_ms), "Wait for Idle after Stop");
                    check(core.GetStatus(&status), "Read state before restart");
                    if (status.axesStatus[axis].opState != OperationState::Idle) {
                        throw std::runtime_error("Axis must be Idle before reissuing StartPos");
                    }
                    restart_cycle = status.cycleCounter[0];
                    const auto profile = Profile::SetupTrapezoidal(velocity, acceleration, acceleration);
                    if (same_target_stop && std::abs(status.axesStatus[axis].posCmd - origin - distance) < 0.01) break;
                    Motion::PosCommand next(axis, origin + (same_target_stop ? distance : 1400), profile);
                    check(core.motion->StartPos(&next), "Start next positioning move");
                    break;
                }
                std::this_thread::yield();
            }
            if (restart_cycle < 0) throw std::runtime_error("Stop position threshold timed out");
        } else if (retarget) {
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (std::chrono::steady_clock::now() < deadline) {
                CoreMotionStatus status;
                check(core.GetStatus(&status), "Read position before override");
                const auto& state = status.axesStatus[axis];
                if (state.opState == OperationState::Pos && state.posCmd - origin >= 500) {
                    if (state.posCmd - origin >= (mode == L"retarget-close" ? 570 : 620)) {
                        throw std::runtime_error("Missed the override window");
                    }
                    Motion::PosCommand update;
                    update.axis = axis;
                    update.target = origin + revised_distance;
                    request_cycle = status.cycleCounter[0];
                    override_result = core.motion->OverridePos(&update);
                    if (!retarget_edge) check(override_result, "Override target position");
                    break;
                }
                std::this_thread::sleep_for(1ms);
            }
            if (request_cycle < 0) throw std::runtime_error("Override position threshold timed out");
        }
        csv << "cycle,cycle_ms,command,feedback,velocity,op_state,detail_op_state";
        if (retarget) csv << ",before_override";
        if (retarget_edge) csv << ",override_result";
        if (signal) csv << ",output_bit";
        if (registration) csv << ",output_bit";
        if (registration || delayed_repeat || speed_output || concurrent_wait || new_probe) {
            csv << ",before_probe,after_probe,probe_result";
        }
        if (new_probe) csv << ",setup_result,remaining_before,remaining_after";
        if (retry_append) csv << ",before_retry_first,before_retry_second,retry_first_result,retry_second_result";
        if (concurrent_wait) csv << ",before_wait,wait_result";
        if (delayed_repeat) csv << ",pos_set,delayed_pos_set";
        if (corner_output) csv << ",output_bit";
        if (pause || append || path_resume) csv << ",before_action,before_resume";
        if (pause_override || path_resume || auto_idle) csv << ",action_result,resume_result";
        if (wait_reissue) csv << ",before_reissue";
        if (completion) csv << ",inpos,pos_set,delayed_pos_set,axis1_inpos,axis1_pos_set,axis1_delayed_pos_set,after_wait";
        if (restart) csv << ",before_stop,before_restart";
        if (mode == L"status") {
            csv << ",in_pos,distribution_end,pos_set,delayed_pos_set";
        }
        if (two_axes) {
            csv << ",axis1_command,axis1_feedback,axis1_velocity,axis1_op_state,axis1_detail_op_state";
        }
        csv << '\n' << std::setprecision(17);
        auto data = std::make_unique<MemoryLogData>();
        long long previous = -1;
        int count = 0;
        bool reached_peak = false;
        bool reversed = false;
        bool signal_seen = false;
        for (int poll = 0; poll < (new_probe ? 30 : 24); ++poll) {
            // The engine samples every cycle; Windows only drains the buffer.
            std::this_thread::sleep_for(50ms);
            do {
                check(log.GetMemoryLogData(channel, data.get()), "GetMemoryLogData");
                if (data->overflowFlag) throw std::runtime_error("Memory log overflow");
                for (unsigned i = 0; i < data->count; ++i) {
                    const auto& frame = data->logData[i];
                    const auto& sample = frame.logAxisData[0];
                    if (count && frame.cycleCounter != previous + 1) {
                        throw std::runtime_error("Cycle gap in memory log");
                    }
                    previous = frame.cycleCounter;
                    reached_peak |= sample.commandPos - origin >= distance - 1;
                    reversed |= sample.commandVelocity < -0.001;
                    ++count;
                    csv << previous << ',' << initial.cycleTimeMilliseconds[0] << ','
                        << sample.commandPos - origin << ',' << sample.feedbackPos - origin << ','
                        << sample.commandVelocity << ',' << sample.opState << ',' << sample.detailOpState;
                    if (retarget) csv << ',' << (previous == request_cycle);
                    if (retarget_edge) csv << ',' << override_result;
                    if (signal || registration) {
                        const int bit = frame.logIOData.output[0] & 1;
                        signal_seen |= bit != 0;
                        csv << ',' << bit;
                    }
                    if (registration || delayed_repeat || speed_output || concurrent_wait || new_probe) {
                        csv << ',' << (previous == probe_cycle) << ',' << (previous == result_cycle) << ',' << probe_result;
                    }
                    if (new_probe) csv << ',' << setup_result << ',' << remaining_before << ',' << remaining_after;
                    if (retry_append) csv << ',' << (previous == retry_first_cycle) << ',' << (previous == retry_second_cycle)
                        << ',' << retry_first << ',' << retry_second;
                    if (concurrent_wait) csv << ',' << (previous == wait_entry) << ',' << wait_result;
                    if (delayed_repeat) csv << ',' << sample.posSetFlag << ',' << sample.delayedPosSetFlag;
                    if (corner_output) {
                        const int bit = frame.logIOData.output[0] & 1;
                        signal_seen |= bit != 0;
                        csv << ',' << bit;
                    }
                    if (pause || append || path_resume) csv << ',' << (previous == event_cycle) << ',' << (previous == second_event);
                    if (pause_override || path_resume || auto_idle) csv << ',' << action_result << ',' << resume_result;
                    if (wait_reissue) csv << ',' << (previous == event_cycle);
                    if (completion) {
                        const auto& other = frame.logAxisData[1];
                        csv << ',' << sample.inPosFlag << ',' << sample.posSetFlag << ',' << sample.delayedPosSetFlag
                            << ',' << other.inPosFlag << ',' << other.posSetFlag << ',' << other.delayedPosSetFlag
                            << ',' << (previous == completion_idle);
                    }
                    if (restart) csv << ',' << (previous == request_cycle) << ',' << (previous == restart_cycle);
                    if (mode == L"status") {
                        csv << ',' << sample.inPosFlag << ',' << sample.commandDistributionEndFlag
                            << ',' << sample.posSetFlag << ',' << sample.delayedPosSetFlag;
                    }
                    if (two_axes) {
                        const auto& second = frame.logAxisData[1];
                        csv << ',' << second.commandPos - follower_origin
                            << ',' << second.feedbackPos - follower_origin
                            << ',' << second.commandVelocity << ',' << second.opState << ',' << second.detailOpState;
                    }
                    csv << '\n';
                }
            } while (data->count == constants::maxMemLogDataSize);
        }
        check(log.StopMemoryLog(channel), "StopMemoryLog");
        recording = false;

        CoreMotionStatus final;
        check(core.GetStatus(&final), "GetStatus final");
        const auto& state = final.axesStatus[axis];
        const bool round_trip = mode == L"wait" || mode == L"trigger";
        const double target = origin + (mode == L"register-return" ? 0 :
            delayed_repeat && probe_result == 0 ? (mode == L"delayed-repeat-short" ? 1010 : 1500) :
            pause_override && action_result == 0 ? pause_target : restart ? (same_target_stop ? distance : 1400) :
            (retarget && override_result == 0 ? revised_distance : (round_trip ? 0 : (zigzag ? 2000 : distance))));
        if ((!new_probe && !retarget && !pause_override && !reached_peak) || (round_trip && !reversed) ||
            state.opState != OperationState::Idle || (!trigger_change && !axis_stop && std::abs(state.posCmd - target) > 0.01)) {
            throw std::runtime_error("The recorded motion did not complete as expected");
        }
        if (two_axes) {
            const auto& second = final.axesStatus[follower];
            if (second.opState != OperationState::Idle ||
                (!axis_stop && std::abs(second.posCmd - (follower_origin +
                    (buffer_test ? (probe_result == 0 || retry_append ? 1000 : 0) : signal ? 0 : wait_reissue ? 1500 : follower_distance))) > 0.01)) {
                throw std::runtime_error("Axis 1 did not finish at its target");
            }
        }
        if ((signal || corner_output) && !signal_seen) throw std::runtime_error("Output did not turn on in the cycle log");
        path_completed = corner;
        std::cout << "Captured " << count << " cycles\n";
    }
};
}

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) {
#else
int main(int argc, char** argv) {
#endif
    if (argc != 4 && argc != 6) {
        std::cerr << "Usage: motion <SDK directory> <mode> <new CSV> [velocity acceleration]\n"
                  << "See README.md for supported modes.\n";
        return 2;
    }
    try {
        const std::wstring mode = std::filesystem::path(argv[2]).wstring();
        if (mode != L"position" && mode != L"wait" && mode != L"trigger" && mode != L"status" &&
            mode != L"paired" && mode != L"coordinated" && mode != L"linear" &&
            mode != L"corner-stop" && mode != L"corner-blend" &&
            mode != L"retarget-far" && mode != L"retarget-near" &&
            mode != L"stop-cruise" && mode != L"stop-decel" &&
            mode != L"retarget-close" && mode != L"retarget-passed" &&
            mode != L"zigzag-long" && mode != L"zigzag-short" &&
            mode != L"signal-app" && mode != L"signal-engine" &&
            mode != L"linear-free" && mode != L"linear-limit" &&
            mode != L"pause-cruise" && mode != L"pause-decel" && mode != L"path-append" &&
            mode != L"path-append-late" && mode != L"completion" &&
            mode != L"output-sharp-1" && mode != L"output-sharp-2" && mode != L"output-sharp-3" &&
            mode != L"output-rounded-1" && mode != L"output-rounded-2" && mode != L"output-rounded-3" &&
            mode != L"pause-compare-cruise" && mode != L"pause-compare-decel" &&
            mode != L"pause-target-ahead" && mode != L"pause-target-behind" && mode != L"path-append-idle" &&
            mode != L"completion-reissue" && mode != L"path-stop-before" && mode != L"path-stop-after" &&
            mode != L"register-before" && mode != L"register-after" && mode != L"register-return" &&
            mode != L"delayed-repeat-short" && mode != L"delayed-repeat-long" &&
            mode != L"path-output-normal" && mode != L"path-output-slow" && mode != L"path-output-preset" &&
            mode != L"wait-race-early" && mode != L"wait-race-edge" && mode != L"wait-race-late" &&
            mode != L"armed-override" && mode != L"armed-stop" &&
            mode != L"event-once" && mode != L"event-repeat" &&
            mode != L"append-capacity-low" && mode != L"append-capacity-high" &&
            mode != L"stop-paired-axis" && mode != L"stop-linear-axis" &&
            mode != L"double-arm-ab" && mode != L"double-arm-ba" &&
            mode != L"return-stop-before" && mode != L"return-stop-after" &&
            mode != L"append-retry-early" && mode != L"append-retry-late" &&
            mode != L"scan-time-fast" && mode != L"scan-time-slow" &&
            mode != L"scan-distance-fast" && mode != L"scan-distance-slow" &&
            mode != L"time-output-fast" && mode != L"time-output-slow" &&
            mode != L"distance-output-fast" && mode != L"distance-output-slow") {
            throw std::runtime_error("Unknown mode");
        }
        double velocity = 4000;
        double acceleration = 40000;
        if (argc == 6) {
            if (mode != L"position") throw std::runtime_error("Profile options require position mode");
            const auto positive = [](const std::wstring& input) {
                std::size_t end = 0;
                const double value = std::stod(input, &end);
                if (end != input.size() || !std::isfinite(value) || value <= 0) {
                    throw std::runtime_error("Velocity and acceleration must be positive finite numbers");
                }
                return value;
            };
            velocity = positive(std::filesystem::path(argv[4]).wstring());
            acceleration = positive(std::filesystem::path(argv[5]).wstring());
        }
        const std::filesystem::path output = argv[3];
        auto temporary = output;
        temporary += L".partial";
        if (std::filesystem::exists(output) || std::filesystem::exists(temporary)) {
            throw std::runtime_error("Choose a new output file");
        }
        std::ofstream csv(temporary);
        if (!csv) throw std::runtime_error("Cannot open CSV");
        {
            Session session;
            session.open(std::filesystem::absolute(argv[1]));
            session.capture(mode, csv, velocity, acceleration);
        }
        csv.close();
        if (!csv) throw std::runtime_error("Cannot write CSV");
        std::filesystem::rename(temporary, output);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
