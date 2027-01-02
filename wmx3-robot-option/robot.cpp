// Moves a six-axis arm (Dobot CR3A) with the WMX3 Robot Option and records the command of the six joints in every engine cycle.
// Usage: robot <WMX3 directory> <axis parameter file> <robot parameter file> <output directory> <mode>...
//   A to B, 550 mm apart:
//     joints      StartPTPPos with the joint angles of B
//     line        a line motion, trapezoidal speed
//     line-s      a line motion, S-curve speed
//     points      31 points on the line, converted to joint angles and sent as one spline of the AdvancedMotion API
//   Other motions and checks, for the guide:
//     arc cspline bspline   from A through the same two points to B
//     override    the line, at 30 % of the speed for a second in the middle
//     stop        StopMotion in the middle of the line
//     pause       PauseMotion in the middle of the line, and ResumeMotion after half a second
//     far         a line to a pose that the arm cannot reach
//     second      a second line while the first one is still running
//     reach       whether the joint angles of A and B are found, from three poses of the arm (no CSV file)
//     poses       how the tool and work coordinates change the pose that is reported (no CSV file)
//   Lines that the arm may not finish, at a speed in mm/s:
//     out@200     goes out of reach of the arm
//     near@200    passes the base so closely that a joint reaches the end of its range
//     base@200    passes the base a little further away
//     wrist@200   passes a pose where joint 4 and joint 6 turn about the same axis
//     out@200+range    the same line, but line motions must stay within 480 mm of the axis of joint 1
//     base@200+keepout the same line, but line motions must stay 100 mm away from that axis
//   An L with legs of 150 and 300 mm, at 200 mm/s and 400 mm/s^2:
//     corner-wait      two line motions, the second one after Wait
//     corner-3         one C-spline through the start, the corner and the end
//     corner-sharp     one C-spline through a point every 10 mm of the L ("corner-sharp-30": every 30 mm)
//     corner-round-20  the same, with the corner replaced by an arc with a radius of 20 mm
//                      in 4 parts ("corner-round-10-16": 10 mm in 16 parts)
//     corner-bspline   one B-spline with the points of corner-sharp
//     corner-ptp       two PTP moves, the second one starts 300 ms before the first one ends
//     corner-overlap-500  two lines added up, the second one starts 500 ms before the first one ends
//   The arm and an XY stage (axes 6 and 7) move by 300 mm side by side:
//     stage-calls      StartMotion of the arm, then StartLinearIntplPos of the stage
//     stage-event      an event starts the stage when the motion of the arm starts
//     stage-buffer     both calls in one API buffer
//     stage-buffers    each call in its own API buffer, executed together
//     stage-spline     one spline for all eight axes
//                      "stage-buffers-stop" stops both after about 1 s, "stage-buffers-x100" starts 100 moves of 20 mm
//   An electronic cam keeps them together (the joint angles are calculated before the move):
//     cam-line         a virtual axis drives all eight axes along 300 mm
//     cam-circle       the same along a circle with a radius of 60 mm
//     cam-follow       the Y axis of the stage drives the six joints
//                      "-stop" stops on the way and goes on, "-override" changes the speed, "-back" goes back and forth,
//                      "-past" goes 50 mm past the end of the table and comes back,
//                      "@10" puts a point every 10 mm (0.1 mm without it)
//   ik: what CalcInverseKinematics depends on
// Simulation only. The files are never overwritten.
#include <AdvancedMotionApi.h>
#include <ApiBufferApi.h>
#include <EventApi.h>
#include <LogApi.h>
#include <RobotMotionApi.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace wmx3Api;
using namespace std::chrono_literals;
using coordinate::CartesianPose;

constexpr int joint_count = 6;
struct Angles { double value[joint_count]; };
constexpr Angles ready{{0, 0, -90, 0, 90, 0}};  // The flange points down [deg].

void check(int code, const std::string& operation) {
    if (code == 0) return;
    char text[256] = "";
    kinematics::Kinematics::ErrorToString(code, text, sizeof(text));
    throw std::runtime_error(operation + ": WMX3 error " + std::to_string(code) + " " + text);
}

// The memory log of the six joints, from Start to Save.
class Recorder {
public:
    // Axes 0 to 5 are the arm, 6 and 7 the XY stage.
    explicit Recorder(WMX3Api& api, int count = joint_count) : log(&api), axis_count(count) {
        check(log.OpenMemoryLogBuffer(0), "OpenMemoryLogBuffer");
        const int selected[] = {0, 1, 2, 3, 4, 5, 6, 7};
        AxisSelection axes(axis_count, selected);
        MemoryLogOptions options;
        check(log.SetMemoryLog(0, &axes, &options), "SetMemoryLog");
        check(log.StartMemoryLog(0), "StartMemoryLog");
        reader = std::thread([this] {
            auto data = std::make_unique<MemoryLogData>();
            while (!done) {
                do {
                    if (log.GetMemoryLogData(0, data.get()) != 0 || data->overflowFlag) failed = true;
                    for (unsigned int n = 0; n < static_cast<unsigned int>(data->count); ++n) frames.push_back(data->logData[n]);
                } while (!failed && data->count == constants::maxMemLogDataSize);
                std::this_thread::sleep_for(5ms);
            }
        });
        std::this_thread::sleep_for(100ms);
    }
    ~Recorder() {
        finish();
        log.StopMemoryLog(0);
        std::this_thread::sleep_for(20ms);
        log.CloseMemoryLogBuffer(0);
        std::this_thread::sleep_for(20ms);
    }
    void save(const std::filesystem::path& path) {
        std::this_thread::sleep_for(300ms);
        finish();
        if (failed) throw std::runtime_error("The memory log is incomplete");
        std::ofstream csv(path);
        csv << "cycle";
        for (const char* name : {"position", "velocity"})
            for (int i = 1; i <= axis_count; ++i) csv << (i > joint_count ? ",stage" : ",joint") << (i > joint_count ? i - joint_count : i) << '_' << name;
        csv << '\n' << std::fixed << std::setprecision(9);
        for (std::size_t n = 0; n < frames.size(); ++n) {
            if (n && frames[n].cycleCounter != frames[n - 1].cycleCounter + 1) throw std::runtime_error("Cycle gap in the memory log");
            csv << n;
            for (int i = 0; i < axis_count; ++i) csv << ',' << frames[n].logAxisData[i].commandPos;
            for (int i = 0; i < axis_count; ++i) csv << ',' << frames[n].logAxisData[i].commandVelocity;
            csv << '\n';
        }
        csv.close();
        if (!csv) throw std::runtime_error("Cannot write " + path.string());
        std::cout << "  " << path.string() << ", " << frames.size() << " cycles\n";
    }

private:
    void finish() {
        done = true;
        if (reader.joinable()) reader.join();
    }
    Log log;
    int axis_count;
    std::thread reader;
    std::vector<MemoryLogDatas> frames;
    std::atomic<bool> done{false}, failed{false};
};

void print(const char* name, const CartesianPose& p) {
    std::cout << "  " << name << std::fixed << std::setprecision(3) << ": x " << p.point.x << " y " << p.point.y << " z " << p.point.z
              << " u " << p.rotation.u << " v " << p.rotation.v << " w " << p.rotation.w << '\n';
}

void run(int argc, char** argv) {
    const std::filesystem::path folder = argv[4];
    WMX3Api api;
    const std::string sdk = std::string(argv[1]) + "/";  // CreateDevice needs the slash at the end.
    check(api.CreateDevice(sdk.c_str(), DeviceType::DeviceTypeNormal, 10000), "CreateDevice");
    struct Device {
        WMX3Api& api;
        bool communicating = false;
        ~Device() {
            if (communicating) api.StopCommunication();
            api.CloseDevice();
        }
    } device{api};
    ModulesInfoA modules;
    check(api.GetModulesInfo(&modules), "GetModulesInfo");
    for (int i = 0; i < modules.numOfModule; ++i) {
        if (modules.modules[i].type == ModuleType::Platform && modules.modules[i].id != ModuleId::SimuPlatform)
            throw std::runtime_error("Only the simulation platform is supported");
    }
    EngineStatus engine;
    check(api.GetEngineStatus(&engine), "GetEngineStatus");
    if (engine.state == EngineState::Communicating) throw std::runtime_error("Another WMX3 session is running");

    // The axis parameters turn the encoder counts into degrees. The robot parameters describe the arm.
    RobotMotion robot(&api);
    check(robot.mCoreMotion.config->ImportAndSetAll(argv[2]), "ImportAndSetAll");
    check(api.StartCommunication(10000), "StartCommunication");
    device.communicating = true;
    RobotMotionParam param;
    check(robot.mRobotConfig.ImportParamXML(argv[3], param), "ImportParamXML");
    param.robotParam.toolCoordinate[0] = CartesianPose();  // Control the flange itself.
    param.profile.velOverride = param.profile.accOverride = 1;  // The file has 0.1.
    param.profile.toolLinearVelocity = 275;      // [mm/s], so that 550 mm take 3 s
    param.profile.toolLinearAcceleration = 275;  // [mm/s^2]
    for (int i = 0; i < joint_count; ++i) param.profile.jointVelocity[i] = param.profile.jointAcceleration[i] = 40;  // [deg/s], [deg/s^2]
    check(robot.mKinematics.SetRobotParam(param.robotParam), "SetRobotParam");
    const int id = param.robotParam.robotId;
    auto& arm = robot.mKinematics;

    for (int i = 0; i < joint_count; ++i) check(robot.mCoreMotion.axisControl->SetServoOn(i, 1, 5000), "SetServoOn");

    RobotStatus status;
    auto pose = [&] {
        robot.UpdateRobotStatus(id, status);
        return status.stateCommand.toolPose[0];
    };
    auto to_angles = [&](const Angles& target) {
        check(arm.StartPTPPos(PtpMotionParam::PtpPosParam(param.robotParam, param.profile, target.value)), "StartPTPPos");
        check(arm.Wait(id), "Wait");
    };
    auto angles_of = [&](const CartesianPose& target) {
        Angles angles;
        check(arm.CalcInverseKinematics(id, target, angles.value, joint_count), "CalcInverseKinematics");
        return angles;
    };
    auto start_line = [&](const CartesianPose& target) {
        check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(param.profile, target)), "SetMotion");
        check(arm.StartMotion(id), "StartMotion");
    };

    to_angles(ready);
    CartesianPose a = pose(), b = a;
    a.point.x = b.point.x = 330;
    a.point.z = b.point.z = 250;
    a.point.y = 250;
    b.point.y = -300;
    // Found here, while the arm is at "ready": from A, the calculation fails for B (see the mode "reach").
    const Angles angles_a = angles_of(a), angles_b = angles_of(b);
    constexpr unsigned int point_count = 31;
    std::vector<AdvMotion::SplinePoint> points(point_count);
    std::vector<double> milliseconds(point_count);
    for (unsigned int n = 0; n < point_count; ++n) {
        const double t = n / (point_count - 1.0);
        CartesianPose target = a;
        target.point.y += (b.point.y - a.point.y) * t * t * t * (10 - 15 * t + 6 * t * t);  // Starts and ends without acceleration.
        const Angles angles = angles_of(target);
        std::copy(std::begin(angles.value), std::end(angles.value), points[n].pos);
        milliseconds[n] = 3000 * t;
    }
    // Two points beside the line, for the curves.
    std::vector<CartesianPose> between(2, a);
    between[0].point.x = 400;
    between[0].point.y = 80;
    between[1].point.x = 260;
    between[1].point.y = -130;

    auto curve = [&](auto motion) {
        std::vector<CartesianPose> through = between;
        through.insert(through.begin(), a);
        through.push_back(b);
        coordinate::PoseArray poses;
        poses.numPoints = static_cast<int>(through.size());
        poses.poseArray = through.data();
        check(arm.SetMotion(id, motion, poses), "SetMotion");
        check(arm.StartMotion(id), "StartMotion");
        check(arm.Wait(id), "Wait");
    };

    const std::map<std::string, std::function<void()>> motions{
        {"joints", [&] { to_angles(angles_b); }},
        {"line", [&] { start_line(b); check(arm.Wait(id), "Wait"); }},
        {"line-s", [&] {
            auto trapezoidal = param.profile.profileType;
            param.profile.profileType = ProfileType::SCurve;
            start_line(b);
            param.profile.profileType = trapezoidal;
            check(arm.Wait(id), "Wait");
        }},
        {"points", [&] {
            AdvancedMotion advanced(&api);
            AdvMotion::PointTimeSplineCommand spline;
            spline.dimensionCount = joint_count;
            for (int i = 0; i < joint_count; ++i) spline.axis[i] = i;
            check(advanced.advMotion->CreateSplineBuffer(0, 1000), "CreateSplineBuffer");
            check(advanced.advMotion->StartCSplinePos(0, &spline, point_count, points.data(), milliseconds.data(), nullptr), "StartCSplinePos");
            AxisSelection axes(joint_count, spline.axis);
            check(robot.mCoreMotion.motion->Wait(&axes), "Wait");
            check(advanced.advMotion->FreeSplineBuffer(0), "FreeSplineBuffer");
        }},
        {"arc", [&] {
            CartesianPose middle = a;
            middle.point.x = 430;
            middle.point.y = -25;
            coordinate::PoseArray poses;
            poses.numPoints = 1;
            poses.poseArray = &middle;
            check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryArcMotionParam(param.profile, b), poses), "SetMotion");
            check(arm.StartMotion(id), "StartMotion");
            check(arm.Wait(id), "Wait");
        }},
        {"cspline", [&] { curve(TrajectoryMotionParam::TrajectoryCSplineMotionParam(param.profile)); }},
        {"bspline", [&] { curve(TrajectoryMotionParam::TrajectoryBSplineMotionParam(param.profile)); }},
        {"override", [&] {
            start_line(b);
            std::this_thread::sleep_for(1300ms);
            check(arm.OverrideVelocityByRatio(id, 0.3, 1, 1), "OverrideVelocityByRatio");
            std::this_thread::sleep_for(1s);
            check(arm.OverrideVelocityByRatio(id, 1, 1, 1), "OverrideVelocityByRatio");
            check(arm.Wait(id), "Wait");
        }},
        {"stop", [&] {
            start_line(b);
            std::this_thread::sleep_for(1500ms);
            check(arm.StopMotion(id), "StopMotion");
            std::cout << "  Wait returns " << arm.Wait(id) << '\n';
            print("stopped at", pose());
        }},
        {"pause", [&] {
            start_line(b);
            std::this_thread::sleep_for(1500ms);
            check(arm.PauseMotion(id), "PauseMotion");
            std::this_thread::sleep_for(1500ms);
            pose();
            std::cout << "  motion state " << status.motionState << '\n';
            check(arm.ResumeMotion(id), "ResumeMotion");
            check(arm.Wait(id), "Wait");
        }},
        {"far", [&] {
            CartesianPose target = a;
            target.point.y = 900;
            double angles[joint_count];
            std::cout << "  CalcInverseKinematics returns " << arm.CalcInverseKinematics(id, target, angles, joint_count) << '\n';
            const int set = arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(param.profile, target));
            const int start = arm.StartMotion(id);
            const int wait = arm.Wait(id);
            print("stopped at", pose());
            std::cout << "  SetMotion " << set << ", StartMotion " << start << ", Wait " << wait << ", state " << status.motionState
                      << ", error " << status.motionErrorInfo.errorCode << " on joint " << status.motionErrorInfo.errorJoint << '\n';
            const int refused = arm.StartPTPPos(PtpMotionParam::PtpPosParam(param.robotParam, param.profile, ready.value));
            std::cout << "  the next StartPTPPos returns " << refused << '\n';
            arm.ClearMotion(id);
            check(arm.ClearMotionError(id), "ClearMotionError");
            std::this_thread::sleep_for(500ms);
        }},
        {"second", [&] {
            start_line(b);
            std::this_thread::sleep_for(1s);
            std::cout << "  SetMotion returns " << arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(param.profile, a)) << '\n';
            check(arm.Wait(id), "Wait");
        }},
    };

    // Where each line starts, and how far it goes in Y [mm]. The flange keeps its direction.
    struct Line { Angles start; double y; };
    const std::map<std::string, Line> lines{
        {"out", {{{55.1999, -10.8474, -89.7764, 10.6241, 90.0005, 55.1999}}, 650}},        // x 330, y 250 to 900, z 250
        {"near", {{{92.5629, 10.7951, -98.9142, -1.8802, 90.0006, 92.5629}}, -600}},       // x 115, y 300 to -300, z 300
        {"base", {{{87.7849, 8.5512, -97.1196, -1.4310, 90.0006, 87.7849}}, -600}},        // x 140, y 300 to -300, z 300
        {"wrist", {{{-14.9180, -29.6359, -87.1520, 88.1574, 16.8848, -152.4181}}, 360}},  // x 350, y -330 to 30, z 350, the flange points to -Y
    };

    for (int n = 5; n < argc; ++n) {
        const std::string mode = argv[n];
        std::cout << mode << std::endl;
        if (mode == "poses") {
            to_angles(ready);
            print("flange", pose());
            check(arm.SetToolCoordinate(id, CartesianPose(0, 0, 134, 0, 0, 0)), "SetToolCoordinate");
            print("tool z 134", pose());
            check(arm.SetWorkCoordinate(id, CartesianPose(300, 0, 0, 0, 0, 90)), "SetWorkCoordinate");
            print("and work x 300 w 90", pose());
            check(arm.SetToolCoordinate(id, CartesianPose()), "SetToolCoordinate");
            check(arm.SetWorkCoordinate(id, CartesianPose()), "SetWorkCoordinate");
            continue;
        }
        if (mode == "reach") {
            for (const auto& [name, start] : {std::pair{"ready", ready}, std::pair{"A", angles_a}, std::pair{"B", angles_b}}) {
                to_angles(start);
                double angles[joint_count];
                const int first = arm.CalcInverseKinematics(id, a, angles, joint_count);
                const int second = arm.CalcInverseKinematics(id, b, angles, joint_count);
                std::cout << "  from " << name << ": A " << first << ", B " << second << '\n';
            }
            std::cout << "  StartPTPPos from B with the pose of A returns "
                      << arm.StartPTPPos(PtpMotionParam::PtpPosParam(param.robotParam, param.profile), a) << '\n';
            continue;
        }
        if (mode.rfind("stage-", 0) == 0) {
            // "stage-buffers-stop.2" writes stage-buffers-stop-2.csv.
            std::string name = mode;
            std::replace(name.begin(), name.end(), '.', '-');
            const auto path = folder / (name + ".csv");
            if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
            const std::string way = mode.substr(6, mode.find_first_of("-.", 6) - 6);
            const bool stop = mode.find("-stop") != std::string::npos;
            const auto many = mode.find("-x");
            const int repeats = many == std::string::npos ? 1 : std::stoi(mode.substr(many + 2));
            const double length = repeats > 1 ? 20 : 300, speed = 200, strength = 400;  // [mm], [mm/s], [mm/s^2]

            auto& core = robot.mCoreMotion;
            const int all[] = {0, 1, 2, 3, 4, 5, 6, 7};
            AxisSelection stage(2, all + joint_count), eight(8, all);
            for (int i = 6; i < 8; ++i) {
                check(core.config->SetGearRatio(i, 1000, 1), "SetGearRatio");  // [mm]
                check(core.axisControl->SetServoOn(i, 1, 5000), "SetServoOn");
                check(core.home->SetCommandPos(i, 0), "SetCommandPos");
            }
            to_angles(ready);
            auto at = [&](double y) {
                CartesianPose p = a;
                p.point.x = 400;
                p.point.y = 150 - y;
                return p;
            };
            const Angles first = angles_of(at(0));
            auto profile = param.profile;
            profile.toolLinearVelocity = speed;
            profile.toolLinearAcceleration = strength;
            Motion::LinearIntplCommand line;
            line.axisCount = 2;
            line.axis[0] = 6;
            line.axis[1] = 7;
            line.target[0] = 0;
            line.profile.type = ProfileType::Trapezoidal;
            line.profile.velocity = speed;
            line.profile.acc = line.profile.dec = strength;

            // For the spline: the same trapezoidal move, a point every 10 ms. Axis 7 moves towards -Y, like the hand.
            std::vector<AdvMotion::SplinePoint> points;
            std::vector<double> milliseconds;
            if (way == "spline") {
                if (repeats > 1) throw std::runtime_error("stage-spline has no repeats");
                const double ramp = speed / strength, whole = length / speed + ramp;
                for (int n = 0; n <= std::lround(whole * 100); ++n) {
                    const double t = n * 0.01;
                    const double moved = t < ramp           ? strength * t * t / 2
                                         : t > whole - ramp ? length - strength * (whole - t) * (whole - t) / 2
                                                            : speed * (t - ramp / 2);
                    AdvMotion::SplinePoint point;
                    const Angles angles = angles_of(at(moved));
                    std::copy(std::begin(angles.value), std::end(angles.value), point.pos);
                    point.pos[6] = 0;
                    point.pos[7] = -moved;
                    points.push_back(point);
                    milliseconds.push_back(n * 10.0);
                }
            }
            to_angles(first);

            ApiBuffer buffer(&api);
            EventControl events(&api);
            AdvancedMotion advanced(&api);
            for (unsigned int channel = 0; channel < 2; ++channel) check(buffer.CreateApiBuffer(channel, 1024 * 1024), "CreateApiBuffer");
            check(advanced.advMotion->CreateSplineBuffer(0, 1000), "CreateSplineBuffer");
            std::this_thread::sleep_for(200ms);
            Recorder recorder(api, 8);
            for (int n = 0; n < repeats; ++n) {
                const double target = n % 2 ? 0 : length;
                line.target[1] = -target;
                if (way != "spline") check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(profile, at(target))), "SetMotion");
                auto start_arm = [&] { check(arm.StartMotion(id), "StartMotion"); };
                auto start_stage = [&] { check(core.motion->StartLinearIntplPos(&line), "StartLinearIntplPos"); };
                auto record = [&](unsigned int channel, auto calls) {
                    check(buffer.Halt(channel), "Halt");
                    check(buffer.Clear(channel), "Clear");
                    check(buffer.StartRecordBufferChannel(channel), "StartRecordBufferChannel");
                    calls();
                    check(buffer.EndRecordBufferChannel(), "EndRecordBufferChannel");
                };
                if (way == "calls") {
                    start_arm();
                    start_stage();
                } else if (way == "event") {
                    kinematics::KinematicsEventInput started;
                    started.robotId = id;
                    started.triggerType = kinematics::KinematicsEventData::EventTriggerMotionStart;
                    CoreMotionEventOutput move;
                    move.outputFunction = CoreMotionEventOutput::StartSinglePos;
                    auto& command = move.output.startSinglePos;
                    command = {};
                    command.axis = 7;
                    command.target = -target;
                    command.type = ProfileType::Trapezoidal;
                    command.velocity = speed;
                    command.acc = command.dec = strength;
                    EventOption once;
                    once.singleShot = once.enable = true;
                    int event = -1;
                    check(events.SetEvent(&event, &started, &move, &once), "SetEvent");
                    std::this_thread::sleep_for(20ms);
                    start_arm();
                } else if (way == "buffer") {
                    record(0, [&] { start_arm(); start_stage(); });
                    check(buffer.Execute(0u), "Execute");
                } else if (way == "buffers") {
                    record(0, start_arm);
                    record(1, start_stage);
                    ApiBufferChannelSelection both;
                    both.channelCount = 2;
                    both.channel[0] = 0;
                    both.channel[1] = 1;
                    check(buffer.Execute(&both), "Execute");
                } else if (way == "spline") {
                    AdvMotion::PointTimeSplineCommand command;
                    command.dimensionCount = 8;
                    std::copy(std::begin(all), std::end(all), command.axis);
                    check(advanced.advMotion->StartCSplinePos(0, &command, static_cast<unsigned int>(points.size()), points.data(), milliseconds.data(), nullptr), "StartCSplinePos");
                } else {
                    throw std::runtime_error("Unknown mode: " + mode);
                }
                if (stop) {
                    std::this_thread::sleep_for(1000ms);
                    if (way == "spline") {
                        check(core.motion->Stop(&eight), "Stop");
                    } else {
                        check(arm.StopMotion(id), "StopMotion");
                        check(core.motion->Stop(&stage), "Stop");
                    }
                }
                std::this_thread::sleep_for(50ms);
                if (way != "spline") check(arm.Wait(id), "Wait");
                std::this_thread::sleep_for(20ms);
                check(core.motion->Wait(&eight), "Wait");
                std::this_thread::sleep_for(std::chrono::microseconds(20000 + n * 370 % 1000));  // Not always at the same point of the cycle.
            }
            print("end", pose());
            std::cout << "  state " << status.motionState << ", error " << status.motionErrorInfo.errorCode << '\n';
            recorder.save(path);
            events.ClearAllEvent();
            for (unsigned int channel = 0; channel < 2; ++channel) {
                buffer.Halt(channel);
                buffer.FreeApiBuffer(channel);
            }
            advanced.advMotion->FreeSplineBuffer(0);
            continue;
        }
        if (mode.rfind("cam-", 0) == 0) {
            // cam-<line|circle|follow>[-stop|-override|-back|-past][@spacing in mm] or [.run]. "@10" writes ...-10mm.csv, ".2" writes ...-2.csv.
            std::string name = mode;
            std::replace(name.begin(), name.end(), '.', '-');
            if (const auto at = name.find('@'); at != std::string::npos) name = name.substr(0, at) + "-" + name.substr(at + 1) + "mm";
            const auto path = folder / (name + ".csv");
            if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
            const auto has = [&](const char* word) { return mode.find(word) != std::string::npos; };
            const bool follow = has("-follow"), circle = has("-circle");
            const double spacing = has("@") ? std::stod(mode.substr(mode.find('@') + 1)) : 0.1;
            const double pi = std::acos(-1.0), radius = 60;
            const double length = circle ? 2 * pi * radius : 300;
            auto& core = robot.mCoreMotion;
            constexpr int master_axis = 8;  // A virtual axis: the distance along the path [mm].
            for (int i = 6; i < 9; ++i) {
                check(core.config->SetGearRatio(i, 1000, 1), "SetGearRatio");  // [mm]
                check(core.axisControl->SetServoOn(i, 1, 5000), "SetServoOn");
                check(core.home->SetCommandPos(i, 0), "SetCommandPos");
            }
            // The place of the stage after a distance, and the pose of the hand above it.
            auto place = [&](double moved, double& x, double& y) {
                x = circle ? radius * std::sin(moved / radius) : 0;
                y = circle ? radius * (std::cos(moved / radius) - 1) : -moved;
            };
            auto hand = [&](double x, double y) {
                CartesianPose p = a;
                p.point.x = 400 + x;
                p.point.y = (circle ? radius : 150) + y;
                return p;
            };
            to_angles(ready);
            to_angles(angles_of(hand(0, 0)));
            const int count = static_cast<int>(std::lround(length / spacing)) + 1;
            if (count > static_cast<int>(constants::maxECAMPoints)) throw std::runtime_error("Too many points");
            auto master = std::make_unique<AdvSync::ECAMMasterData>();
            master->axis = follow ? 7 : master_axis;
            master->option.source.type = AdvSync::ECAMSourceType::MasterCommandPos;
            master->numPoints = count;
            const int slaves = follow ? 6 : 8;
            std::vector<std::unique_ptr<AdvSync::ECAMSlaveData>> cams;
            for (int i = 0; i < slaves; ++i) {
                cams.push_back(std::make_unique<AdvSync::ECAMSlaveData>());
                cams[i]->masterChannel = 0;
                cams[i]->axisSelection.axisCount = 1;
                cams[i]->axisSelection.axis[0] = i;
                cams[i]->option.type = AdvSync::ECAMType::Normal;
                cams[i]->option.clutch.type = AdvSync::ECAMClutchType::None;
                cams[i]->numPoints = count;
            }
            const auto began = std::chrono::steady_clock::now();
            for (int n = 0; n < count; ++n) {
                const double moved = length * n / (count - 1);
                double x, y;
                place(moved, x, y);
                const Angles angles = angles_of(hand(x, y));
                // The positions of the master have to rise. The stage moves towards -Y.
                const int at = follow ? count - 1 - n : n;
                master->pos[at] = follow ? y : moved;
                for (int i = 0; i < 6; ++i) cams[i]->pos[at] = angles.value[i];
                if (!follow) {
                    cams[6]->pos[at] = x;
                    cams[7]->pos[at] = y;
                }
            }
            std::cout << "  " << count << " points in " << std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - began).count() << " ms\n";
            AdvancedMotion advanced(&api);
            int channels[8] = {0, 1, 2, 3, 4, 5, 6, 7};
            check(advanced.advSync->SetECAMMaster(0, master.get()), "SetECAMMaster");
            for (int i = 0; i < slaves; ++i) check(advanced.advSync->SetECAMSlave(i, cams[i].get()), "SetECAMSlave");
            Recorder recorder(api, 8);
            check(advanced.advSync->StartECAM(slaves, channels), "StartECAM");
            std::this_thread::sleep_for(50ms);
            Motion::PosCommand go;
            go.axis = master->axis;
            go.profile.type = ProfileType::Trapezoidal;
            go.profile.velocity = 200;
            go.profile.acc = go.profile.dec = 400;
            auto start = [&](double moved) {
                go.target = follow ? -moved : moved;
                check(core.motion->StartPos(&go), "StartPos");
            };
            auto wait = [&] { check(core.motion->Wait(master->axis), "Wait"); std::this_thread::sleep_for(50ms); };
            start(length);
            if (has("-stop")) {
                std::this_thread::sleep_for(1000ms);
                check(core.motion->Stop(master->axis), "Stop");
                wait();
                std::this_thread::sleep_for(300ms);
                start(length);
            } else if (has("-past")) {
                wait();
                start(length + 50);  // 50 mm further than the table.
                wait();
                start(length - 50);
            } else if (has("-override")) {
                for (double velocity : {50.0, 300.0}) {
                    std::this_thread::sleep_for(700ms);
                    go.profile.velocity = velocity;
                    check(core.motion->OverrideVel(&go), "OverrideVel");
                }
            } else if (has("-back")) {
                std::this_thread::sleep_for(1000ms);
                check(core.motion->Stop(master->axis), "Stop");
                wait();
                start(60);
                wait();
                start(length);
            }
            wait();
            std::this_thread::sleep_for(50ms);
            print("end", pose());
            check(advanced.advSync->StopECAM(slaves, channels), "StopECAM");
            recorder.save(path);
            check(advanced.advSync->ClearECAMMaster(0), "ClearECAMMaster");
            continue;
        }
        if (mode == "ik") {
            std::cout << std::fixed << std::setprecision(4);
            auto show = [&](const char* when, const CartesianPose& target) {
                double angles[joint_count] = {};
                const int error = arm.CalcInverseKinematics(id, target, angles, joint_count);
                std::cout << "  " << when << ": " << error;
                if (error == 0) {
                    CartesianPose back;
                    arm.CalcForwardKinematics(id, angles, back);
                    for (double angle : angles) std::cout << ' ' << angle;
                    std::cout << " | off by " << std::hypot(back.point.x - target.point.x, back.point.y - target.point.y, back.point.z - target.point.z) << " mm";
                }
                std::cout << '\n';
            };
            CartesianPose p = a, q = b;
            p.point.x = q.point.x = 400;
            p.point.y = 150;
            q.point.y = -150;
            to_angles(ready);
            show("P, arm at ready", p);
            show("P again", p);
            show("Q", q);
            show("P after Q", p);
            const Angles at_p = angles_of(p), at_q = angles_of(q);
            to_angles(at_p);
            show("P, arm at P", p);
            show("Q, arm at P", q);
            to_angles(at_q);
            show("P, arm at Q", p);
            Angles turned = at_p;
            turned.value[0] = -170;
            to_angles(turned);
            show("P, arm with joint 1 at -170", p);
            to_angles(at_p);
            turned = at_p;
            turned.value[3] = -100;
            to_angles(turned);
            show("P, arm with joint 4 at -100", p);
            to_angles(ready);
            show("B, arm at ready", b);
            to_angles(angles_a);
            show("B, arm at A", b);
            to_angles(at_p);
            check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(param.profile, q)), "SetMotion");
            show("between SetMotion to Q and StartMotion, P", p);
            print("command after the calculation", pose());
            check(arm.StartMotion(id), "StartMotion");
            for (int n = 0; n < 3; ++n) {
                std::this_thread::sleep_for(400ms);
                show("P while the arm moves to Q", p);
            }
            check(arm.Wait(id), "Wait");
            print("end of the move to Q", pose());
            // A tool of 100 mm. P is the place of its tip now.
            to_angles(at_p);
            CartesianPose tool;
            tool.point.z = 100;
            check(arm.SetToolCoordinate(id, tool), "SetToolCoordinate");
            std::this_thread::sleep_for(100ms);
            CartesianPose tip;
            check(arm.CalcForwardKinematics(id, at_p.value, tip), "CalcForwardKinematics");
            print("tip of the tool, arm at P", tip);
            print("robot status", pose());
            show("P with the tool", p);
            show("place of the tip with the tool", tip);
            double angles[joint_count];
            CartesianPose back;
            const int error = arm.CalcInverseKinematicsEx(id, &tip, 0, angles, joint_count);
            if (error == 0) check(arm.CalcForwardKinematics(id, angles, back), "CalcForwardKinematics");
            std::cout << "  CalcInverseKinematicsEx for the place of the tip: " << error << '\n';
            print("reaches", back);
            CartesianPose beside = tip;
            beside.point.y -= 50;
            check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(param.profile, beside)), "SetMotion");
            check(arm.StartMotion(id), "StartMotion");
            check(arm.Wait(id), "Wait");
            print("after a line of 50 mm with the tool", pose());
            check(arm.SetToolCoordinate(id, CartesianPose()), "SetToolCoordinate");
            std::cout << "  unknown robot: " << arm.CalcInverseKinematics(id + 1, p, angles, joint_count) << '\n';
            WMX3Api other_api;
            kinematics::Kinematics unconnected(&other_api);
            std::cout << "  without CreateDevice: " << unconnected.CalcInverseKinematics(id, p, angles, joint_count) << '\n';
            continue;
        }
        // The L: "corner-wait.2" writes corner-wait-2.csv.
        if (mode.rfind("corner-", 0) == 0) {
            const auto dot = mode.find('.');
            std::string way = mode.substr(7, dot == std::string::npos ? dot : dot - 7);
            const auto path = folder / ("corner-" + way + (dot == std::string::npos ? "" : "-" + mode.substr(dot + 1)) + ".csv");
            if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
            double amount = 0;  // The radius [mm], the overlap [ms] or the distance between the points [mm].
            int parts = 4;      // Of the arc.
            if (const auto dash = way.find('-'); dash != std::string::npos) {
                std::size_t used = 0;
                amount = std::stod(way.substr(dash + 1), &used);
                if (const auto rest = way.substr(dash + 1 + used); !rest.empty()) parts = std::stoi(rest.substr(1));
                way.resize(dash);
            }
            if (way == "round" && (amount <= 0 || parts < 1)) throw std::runtime_error("corner-round needs a radius: corner-round-20");
            if (way == "overlap" && (amount < 0 || amount > 500)) throw std::runtime_error("The overlap is 0 to 500 ms");
            to_angles(ready);
            auto at = [&](double x, double y) {
                CartesianPose p = a;
                p.point.x = x;
                p.point.y = y;
                return p;
            };
            constexpr double speed = 200, strength = 400;  // [mm/s], [mm/s^2]
            const CartesianPose start = at(250, 150), corner = at(400, 150), end = at(400, -150);
            auto profile = param.profile;
            profile.toolLinearVelocity = speed;
            profile.toolLinearAcceleration = strength;
            for (int i = 0; i < joint_count; ++i) profile.jointAcceleration[i] = 80;

            std::vector<CartesianPose> through{start};
            if (way == "3") {
                through = {start, corner, end};
            } else {
                const double radius = way == "round" ? amount : 0;
                const double step = way == "sharp" && amount > 0 ? amount : 10;
                for (double x = 250 + step; x < 400 - radius - 0.5; x += step) through.push_back(at(x, 150));
                if (radius > 0) {
                    for (int n = 0; n <= parts; ++n) {
                        const double turn = n * M_PI / 2 / parts;
                        through.push_back(at(400 - radius + radius * std::sin(turn), 150 - radius + radius * std::cos(turn)));
                    }
                } else {
                    through.push_back(corner);
                }
                for (double y = 150 - step; y > -150.5; y -= step) if (y < 150 - radius - 0.5) through.push_back(at(400, y));
            }
            // Angles are calculated here, at "ready".
            const Angles angles_start = angles_of(start), angles_corner = angles_of(corner), angles_end = angles_of(end);
            std::vector<AdvMotion::SplinePoint> points;
            std::vector<double> milliseconds;
            if (way == "overlap") {
                auto distance = [&](double length, double t) {  // Of a trapezoidal move, t seconds after its start
                    const double ramp = speed / strength, whole = length / speed + ramp;
                    t = std::clamp(t, 0.0, whole);
                    if (t < ramp) return strength * t * t / 2;
                    if (t > whole - ramp) return length - strength * (whole - t) * (whole - t) / 2;
                    return speed * (t - ramp / 2);
                };
                const double second = 150 / speed + speed / strength - amount / 1000, whole = second + 300 / speed + speed / strength;
                for (int n = 0; n * 0.01 < whole + 0.005; ++n) {
                    const Angles angles = angles_of(at(250 + distance(150, n * 0.01), 150 - distance(300, n * 0.01 - second)));
                    AdvMotion::SplinePoint point;
                    std::copy(std::begin(angles.value), std::end(angles.value), point.pos);
                    points.push_back(point);
                    milliseconds.push_back(n * 10.0);
                }
            }
            to_angles(angles_start);
            std::this_thread::sleep_for(200ms);

            auto line = [&](const CartesianPose& target) {
                check(arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(profile, target)), "SetMotion");
                check(arm.StartMotion(id), "StartMotion");
                check(arm.Wait(id), "Wait");
            };
            auto spline = [&](auto motion) {
                coordinate::PoseArray poses;
                poses.numPoints = static_cast<unsigned int>(through.size());
                poses.poseArray = through.data();
                check(arm.SetMotion(id, motion, poses), "SetMotion");
                check(arm.StartMotion(id), "StartMotion");
                check(arm.Wait(id), "Wait");
            };
            Recorder recorder(api);
            if (way == "wait") {
                line(corner);
                line(end);
            } else if (way == "3" || way == "sharp" || way == "round") {
                spline(TrajectoryMotionParam::TrajectoryCSplineMotionParam(profile));
            } else if (way == "bspline") {
                spline(TrajectoryMotionParam::TrajectoryBSplineMotionParam(profile));
            } else if (way == "ptp") {
                check(arm.SetMotionBlendingType(id, kinematics::BlendingType::FastBlending), "SetMotionBlendingType");
                check(arm.StartPTPPos(PtpMotionParam::PtpPosParam(param.robotParam, profile, angles_corner.value)), "StartPTPPos");
                kinematics::KinematicsEventInput slowing;
                slowing.robotId = id;
                slowing.triggerType = kinematics::KinematicsEventData::EventTriggerMotionRemainingTime;
                slowing.data.remainingTimeMillisecond = 300;
                check(arm.Wait(&slowing), "Wait for the remaining time");
                check(arm.StartPTPPos(PtpMotionParam::PtpPosParam(param.robotParam, profile, angles_end.value)), "StartPTPPos");
                check(arm.Wait(id), "Wait");
            } else if (way == "overlap") {
                AdvancedMotion advanced(&api);
                AdvMotion::PointTimeSplineCommand command;
                command.dimensionCount = joint_count;
                for (int i = 0; i < joint_count; ++i) command.axis[i] = i;
                check(advanced.advMotion->CreateSplineBuffer(0, 1000), "CreateSplineBuffer");
                check(advanced.advMotion->StartCSplinePos(0, &command, static_cast<unsigned int>(points.size()), points.data(), milliseconds.data(), nullptr), "StartCSplinePos");
                AxisSelection axes(joint_count, command.axis);
                check(robot.mCoreMotion.motion->Wait(&axes), "Wait");
                check(advanced.advMotion->FreeSplineBuffer(0), "FreeSplineBuffer");
            } else {
                throw std::runtime_error("Unknown mode: " + mode);
            }
            print("end", pose());
            std::cout << "  state " << status.motionState << ", error " << status.motionErrorInfo.errorCode << '\n';
            recorder.save(path);
            continue;
        }
        // "base@200.2" runs the line "base" at 200 mm/s and writes base-200-2.csv.
        if (const auto at = mode.find('@'); at != std::string::npos) {
            const std::string name = mode.substr(0, at);
            const auto line = lines.find(name);
            if (line == lines.end()) throw std::runtime_error("Unknown line: " + name);
            const double speed = std::stoi(mode.substr(at + 1));
            std::string file = mode + ".csv";
            for (char& c : file) if (c == '@' || c == '+') c = '-';
            if (const auto dot = mode.find('.'); dot != std::string::npos) file[dot] = '-';
            const auto path = folder / file;
            if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
            to_angles(ready);
            to_angles(line->second.start);
            std::this_thread::sleep_for(200ms);
            CartesianPose target = pose();
            const double from = target.point.y;
            // Asks for the joint angles of 101 poses on the line, while the arm stands at its start.
            int failed = 0, first = 0;
            for (int n = 100; n >= 0; --n) {
                target.point.y = from + line->second.y * n / 100;
                double angles[joint_count];
                if (arm.CalcInverseKinematics(id, target, angles, joint_count) != 0) ++failed, first = n;
            }
            std::cout << "  CalcInverseKinematics fails for " << failed << " of 101 poses";
            if (failed) std::cout << ", the first at " << first << " %";
            std::cout << '\n';
            auto limited = param.robotParam;
            auto& range = limited.toolSingularRange;  // Checked in lines and curves, not in PTP.
            if (mode.find("+range") != std::string::npos && !range.SetCylinderRange(0, 0, 480, 1000, -1000, false)) throw std::runtime_error("SetCylinderRange");
            if (mode.find("+keepout") != std::string::npos && !range.SetCylinderRange(0, 0, 100, 1000, -1000, true)) throw std::runtime_error("SetCylinderRange");
            check(arm.SetRobotParam(limited), "SetRobotParam");

            target.point.y = from + line->second.y;
            auto profile = param.profile;
            profile.toolLinearVelocity = profile.toolLinearAcceleration = speed;  // One second to reach the speed.
            Recorder recorder(api);
            const int set = arm.SetMotion(id, TrajectoryMotionParam::TrajectoryLineMotionParam(profile, target));
            const int start = arm.StartMotion(id);
            const int wait = arm.Wait(id);
            print("end", pose());
            std::cout << "  SetMotion " << set << ", StartMotion " << start << ", Wait " << wait << ", state " << status.motionState
                      << ", error " << status.motionErrorInfo.errorCode << " on joint " << status.motionErrorInfo.errorJoint << '\n';
            recorder.save(path);
            arm.ClearMotion(id);
            check(arm.ClearMotionError(id), "ClearMotionError");
            std::this_thread::sleep_for(500ms);
            check(arm.SetRobotParam(param.robotParam), "SetRobotParam");
            continue;
        }
        // "line.2" runs the mode "line" and writes line-2.csv.
        const auto dot = mode.find('.');
        const auto motion = motions.find(mode.substr(0, dot));
        if (motion == motions.end()) throw std::runtime_error("Unknown mode: " + mode);
        const auto path = folder / (motion->first + (dot == std::string::npos ? "" : "-" + mode.substr(dot + 1)) + ".csv");
        if (std::filesystem::exists(path)) throw std::runtime_error("Output exists: " + path.string());
        to_angles(ready);
        to_angles(angles_a);
        std::this_thread::sleep_for(200ms);
        Recorder recorder(api);
        motion->second();
        recorder.save(path);
    }
    to_angles(ready);
}

int main(int argc, char** argv) {
    if (argc < 6) {
        std::cerr << "Usage: robot <WMX3 directory> <axis parameter file> <robot parameter file> <output directory> <mode>..." << std::endl;
        return 2;
    }
    try {
        run(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
