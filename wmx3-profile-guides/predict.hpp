// Predictions of the Simulate functions compared with the same commands on the engine.
#pragma once
// Command positions of the first `count` axes on every cycle, from the cycle before they start to the cycle after they stop.
std::vector<std::array<double, 3>> capture_axes(Session& s, int count, const std::function<int()>& start, const std::function<void()>& during = {}) {
    CoreMotionLogInput in;
    in.axisSelection.axisCount = count;
    for (int i = 0; i < count; ++i) in.axisSelection.axis[i] = i;
    in.axisOptions.commandPos = true;
    check(settled([&] { return s.log.OpenMemoryLogBuffer(0); }), "OpenMemoryLogBuffer");
    MemoryLogOptions options;
    options.bufferExpandFactor = 5;
    check(settled([&] { return s.log.SetMemoryLogOption(0, &options); }), "SetMemoryLogOption");
    check(settled([&] { return s.log.SetMemoryLog(0, &in); }), "SetMemoryLog");
    check(settled([&] { return s.log.StartMemoryLog(0); }), "StartMemoryLog");
    std::this_thread::sleep_for(20ms);
    check(start(), "start");
    if (during) during();
    std::this_thread::sleep_for(10ms);
    s.until("idle", [&] {
        static CoreMotionStatus status;
        check(s.core.GetStatus(&status), "GetStatus");
        for (int i = 0; i < count; ++i) if (status.axesStatus[i].opState != OperationState::Idle) return false;
        return true;
    });
    std::this_thread::sleep_for(20ms);
    check(settled([&] { return s.log.StopMemoryLog(0); }), "StopMemoryLog");
    std::this_thread::sleep_for(10ms);
    std::vector<std::array<double, 3>> rows;
    auto data = std::make_unique<CoreMotionLogOutput>();
    LogOutput* list[] = {data.get()};
    do {
        check(settled([&] { return s.log.GetMemoryLogData(0, list, 1); }), "GetMemoryLogData");
        if (data->overflowFlag) throw std::runtime_error("The memory log overflowed");
        for (unsigned i = 0; i < data->count; ++i) {
            std::array<double, 3> row{};
            for (int n = 0; n < count; ++n) row[n] = data->axisData[i][n].commandPos;
            rows.push_back(row);
        }
    } while (data->count);
    check(settled([&] { return s.log.CloseMemoryLogBuffer(0); }), "CloseMemoryLogBuffer");
    size_t first = 0, last = rows.size() - 1;
    while (first + 1 < rows.size() && rows[first + 1] == rows[first]) ++first;
    while (last > first && rows[last - 1] == rows[last]) --last;
    return {rows.begin() + first, rows.begin() + last + 1};
}

void predict(Session& s) {
    std::cout << "predict\n";
    auto& core = s.core;
    AdvancedMotion advanced(&s.api);
    for (int axis : {1, 2}) check(core.axisControl->SetServoOn(axis, true, timeout_ms), "SetServoOn");
    std::this_thread::sleep_for(100ms);
    auto table = s.create("predict-summary.csv");
    table << "case,code,asked,predicted_1,predicted_2,predicted_3,predicted_4,predicted_5\n";
    auto trace = s.create("predict-trace.csv");
    trace << "case,ms,predicted_1,predicted_2,actual_1,actual_2\n";
    auto put = [&](const std::string& name, int code, double asked, std::vector<double> out) {
        table << name << ',' << code << ',' << asked;
        std::cout << "  " << std::left << std::setw(46) << name << " -> " << code << " (" << asked << ")";
        for (double v : out) { if (code == 0) std::cout << ' ' << std::setprecision(8) << v; }
        for (size_t i = 0; i < 5; ++i) { table << ','; if (code == 0 && i < out.size()) table << out[i]; }
        table << '\n'; std::cout << '\n';
    };
    using C = Motion::SimulatePosCommand;
    const auto profile = Profile::SetupTrapezoidal(500, 2500, 2500);
    auto total = [&](const std::string& name, C c) {
        double peak = 0, all = 0, up = 0, flat = 0, down = 0;
        const int code = core.motion->SimulatePos(&c, &peak, &all, &up, &flat, &down);
        put(name, code, c.posCommand.target, {peak, all, up, flat, down});
        return all;
    };
    auto when = [&](const std::string& name, C c, double at) {
        double move = 0, remain = 0;
        const int code = core.motion->SimulateTimeAtPos(&c, at, &move, &remain);
        put(name, code, at, {move, remain});
        return move;
    };
    auto where = [&](const std::string& name, C c, double ms, bool remaining = false) {
        double at = 0, v = 0;
        const int code = core.motion->SimulatePosAtTime(&c, remaining, ms, &at, &v);
        put(name, code, ms, {at, v});
        return at;
    };
    // First cycle at which the axis reached a position, interpolated between two cycles
    auto passed = [](const std::vector<std::array<double, 3>>& rows, double at) {
        for (size_t i = 1; i < rows.size(); ++i) if (rows[i][0] >= at - 1e-9) return i - 1 + (at - rows[i - 1][0]) / (rows[i][0] - rows[i - 1][0]);
        return -1.;
    };

    std::cout << " one axis, 0 to 600\n";
    s.home();
    const C scan(Motion::PosCommand(0, 600, profile), true, 0);
    total("Scan", scan);
    for (double at : {0., 25., 100., 300., 300.1, 300.25, 300.4, 580., 595., 600., 600.5, 601., -1.}) when("Scan time at", scan, at);
    for (double ms : {0., 1., 100., 100.5, 400., 1399., 1400., 1401., 1500., -1.}) where("Scan position at", scan, ms);
    for (double ms : {0., 50., 100., 1400., 1500.}) where("Scan position with time left", scan, ms, true);
    for (double at : {300., 580.}) {
        double t = 0, r = 0, p, v; C c = scan;
        check(core.motion->SimulateTimeAtPos(&c, at, &t, &r), "SimulateTimeAtPos");
        check(core.motion->SimulatePosAtTime(&c, false, t, &p, &v), "SimulatePosAtTime");
        const double before = where("50 ms before " + std::to_string(int(at)), scan, t - 50);
        put("Speed at the photo times 50 ms, " + std::to_string(int(at)), 0, at, {at - v * .05, v, before});
    }
    {
        Motion::PosCommand c = scan.posCommand;
        const auto rows = capture_axes(s, 1, [&] { return core.motion->StartPos(&c); });
        double worst[3]{};
        C q = scan;
        for (size_t i = 0; i < rows.size(); ++i) for (int shift : {-1, 0, 1}) {
            double p = 0, v = 0; const double ms = double(i) + shift;
            if (ms < 0 || core.motion->SimulatePosAtTime(&q, false, ms, &p, &v)) continue;
            worst[shift + 1] = std::max(worst[shift + 1], std::abs(p - rows[i][0]));
            if (shift == 0) trace << "Scan," << i << ',' << p << ",," << rows[i][0] << ",\n";
        }
        put("Scan executed: cycles, worst gap for shift -1 0 1", 0, 600, {double(rows.size() - 1), worst[0], worst[1], worst[2]});
        put("Scan executed: passed 25 300 580 595", 0, 0, {passed(rows, 25), passed(rows, 300), passed(rows, 580), passed(rows, 595)});
        const auto begin = Clock::now(); double p, v;
        for (int i = 0; i < 1000; ++i) core.motion->SimulatePosAtTime(&q, false, 700, &p, &v);
        put("Microseconds for one SimulatePosAtTime", 0, 0, {std::chrono::duration<double, std::micro>(Clock::now() - begin).count() / 1000});
        const auto next = Clock::now(); double r;
        for (int i = 0; i < 1000; ++i) core.motion->SimulateTimeAtPos(&q, 580, &p, &r);
        put("Microseconds for one SimulateTimeAtPos", 0, 0, {std::chrono::duration<double, std::micro>(Clock::now() - next).count() / 1000});
    }

    std::cout << " start position and state\n";
    { C c = scan; c.posCommand.profile.startingVelocity = -300; total("Starting velocity -300", c); }
    // The axis is at 600 now.
    C here(Motion::PosCommand(0, 600, profile), false, 0);
    total("From the axis position (600) to 600", here);
    here.posCommand.target = 0; total("From the axis position (600) to 0", here);
    when("From 600 to 0, time at 300", here, 300);
    { C c = scan; c.posCommand.axis = 40; total("Axis 40, servo off", c); c.posCommand.axis = 200; total("Axis 200", c); }
    { C c = scan; c.posCommand.profile.velocity = 0; total("Velocity 0", c); }
    { C c = scan; c.posCommand.profile.acc = 0; total("Acceleration 0", c); }
    {
        Config::LimitParam before, limit;
        check(core.config->GetLimitParam(0, &before), "GetLimitParam");
        limit = before; limit.softLimitType = Config::LimitSwitchType::DecServoOff;
        limit.softLimitPositivePos = 500; limit.softLimitNegativePos = -100;
        s.home();
        check(core.config->SetLimitParam(0, &limit), "SetLimitParam"); std::this_thread::sleep_for(20ms);
        total("Soft limit at 500, to 600", scan);
        check(core.config->SetLimitParam(0, &before), "SetLimitParam"); std::this_thread::sleep_for(20ms);
    }

    std::cout << " speed changed on the way\n";
    {
        s.home();
        Motion::PosCommand c = scan.posCommand;
        double left = 0, from = 0, speed = 0;
        const auto rows = capture_axes(s, 1, [&] { return core.motion->StartPos(&c); }, [&] {
            s.until("position 200", [&] { return s.axis().posCmd >= 200; });
            Motion::PosCommand slow = c;
            slow.profile.velocity = 200;
            check(core.motion->OverrideVel(&slow), "OverrideVel");
            std::this_thread::sleep_for(150ms);
            // The rest of the move, from the present position and speed
            const auto now = s.axis();
            from = now.posCmd; speed = now.velocityCmd;
            C rest(Motion::PosCommand(0, 600, Profile::SetupTrapezoidal(200, 2500, 2500, speed)), false, 0);
            left = total("Rest of the move, starting velocity given", rest);
            C cold(Motion::PosCommand(0, 600, Profile::SetupTrapezoidal(200, 2500, 2500)), false, 0);
            total("Rest of the move, starting velocity 0", cold);
        });
        for (size_t i = 0; i < rows.size(); ++i) {
            C q = scan; double p = 0, v = 0;
            const bool in = core.motion->SimulatePosAtTime(&q, false, double(i), &p, &v) == 0;
            trace << "Slowed," << i << ','; if (in) trace << p; trace << ",," << rows[i][0] << ",\n";
        }
        put("Slowed: cycles, passed 580, at, speed, cycles left", 0, 600, {double(rows.size() - 1), passed(rows, 580), from, speed, rows.size() - 1 - passed(rows, from)});
    }

    std::cout << " straight line, two axes\n";
    {
        auto home2 = [&] {
            s.home();
            for (int axis : {1, 2}) { Motion::PosCommand c(axis, 0, Profile::SetupTrapezoidal(5000, 50000, 50000)); check(core.motion->StartPos(&c), "StartPos"); core.motion->Wait(axis); }
            std::this_thread::sleep_for(10ms);
        };
        home2();
        auto line = std::make_unique<Motion::SimulateLinearIntplCommand>();
        line->linearIntplCommand.axisCount = 2;
        const double target[] = {300, 400};
        for (int i : {0, 1}) { line->linearIntplCommand.axis[i] = i; line->linearIntplCommand.target[i] = target[i]; line->setStartPos[i] = true; line->startPos[i] = 0; }
        for (int i : {0, 1}) { line->linearIntplCommand.maxVelocity[i] = 5000; line->linearIntplCommand.maxAcc[i] = line->linearIntplCommand.maxDec[i] = 50000; }
        line->linearIntplCommand.profile = profile;
        double a = 0, b = 0, c = 0, d = 0, e = 0;
        int code = core.motion->SimulateLinearIntplPos(line.get(), &a, &b, &c, &d, &e); put("Line", code, 500, {a, b, c, d, e});
        for (double at : {250., 480., 500., 501., -1.}) { code = core.motion->SimulateTimeAtDist(line.get(), at, &a, &b, &c); put("Line time at distance", code, at, {a, b, c}); }
        for (double ms : {600., 1200., 1201., 1500.}) { double p[2]{}; code = core.motion->SimulatePosAtTime(line.get(), ms, p, &a, &b, &c); put("Line position at", code, ms, {p[0], p[1], a, b, c}); }
        const auto rows = capture_axes(s, 2, [&] { return core.motion->StartLinearIntplPos(&line->linearIntplCommand); });
        double worst = 0;
        for (size_t i = 0; i < rows.size(); ++i) { double p[2]{}; if (core.motion->SimulatePosAtTime(line.get(), double(i), p, &a, &b, &c) == 0) worst = std::max(worst, std::hypot(p[0] - rows[i][0], p[1] - rows[i][1])); }
        put("Line executed: cycles, worst gap", 0, 0, {double(rows.size() - 1), worst});

        std::cout << " bow tie path\n";
        using A = AdvMotion;
        home2();
        auto tie = std::make_unique<A::SimulatePathIntplCommand>();
        auto run = std::make_unique<A::PathIntplCommand>();
        const double x[] = {200, 200, 0, 0}, y[] = {100, 0, 100, 0};
        auto fill = [&](auto& q, bool smooth) {
            q.axis[0] = 0; q.axis[1] = 1; q.numPoints = 4;
            q.enableAutoSmooth = smooth; q.enableConstProfile = smooth;
            for (int i = 0; i < 4; ++i) {
                q.type[i] = A::PathIntplSegmentType::Linear; q.profile[i] = profile;
                q.target[0][i] = x[i]; q.target[1][i] = y[i]; q.autoSmoothRadius[i] = smooth ? 20 : 0;
            }
        };
        check(advanced.advMotion->CreatePathIntplBuffer(0, 100), "CreatePathIntplBuffer");
        for (bool smooth : {false, true}) {
            const std::string name = smooth ? "Rounded" : "Corners";
            home2();
            fill(*tie, smooth); fill(*run, smooth);
            tie->setStartPos = true; tie->startPos[0] = tie->startPos[1] = 0;
            const auto go = capture_axes(s, 2, [&] { return advanced.advMotion->StartPathIntplPos(run.get()); });
            for (unsigned index : {0u, 1u, 2u, 3u, 4u}) {
                code = advanced.advMotion->SimulateTimeAtPos(tie.get(), 100, 50, index, &a, &b, &c); put(name + " crossing, search from " + std::to_string(index), code, index, {a, b, c});
                if (code == 0) {
                    const size_t near = size_t(std::lround(a)); if (near < go.size()) put(name + " executed one before, there", 0, near, {go[near - 1][0], go[near - 1][1], go[near][0], go[near][1]});
                    double p, q; code = advanced.advMotion->SimulatePosAtTime(tie.get(), a, &p, &q, &d, &e, &c); put(name + " position then", code, a, {p, q, d, e, c});
                    code = advanced.advMotion->SimulateTimeAtDist(tie.get(), d, &a, &b, &c); put(name + " time at that distance", code, d, {a, b, c});
                }
            }
            for (double off : {.5, .9, 1.1, 2.}) { code = advanced.advMotion->SimulateTimeAtPos(tie.get(), 50 - off * .4472136, 25 + off * .8944272, 0, &a, &b, &c); put(name + " beside the line by", code, off, {a, b, c}); }
            code = advanced.advMotion->SimulateTimeAtPos(tie.get(), 200, 100, 0, &a, &b, &c); put(name + " time at the first corner", code, 0, {a, b, c});
            code = advanced.advMotion->SimulateTimeAtDist(tie.get(), 1e6, &a, &b, &c); put(name + " time past the end", code, 1e6, {a, b, c});
            double worst = 0;
            for (size_t i = 0; i < go.size(); ++i) {
                double p, q; if (advanced.advMotion->SimulatePosAtTime(tie.get(), double(i), &p, &q, &a, &b, &c)) continue;
                worst = std::max(worst, std::hypot(p - go[i][0], q - go[i][1]));
                trace << name << ',' << i << ',' << p << ',' << q << ',' << go[i][0] << ',' << go[i][1] << '\n';
            }
            put(name + " executed: cycles, worst gap", 0, 0, {double(go.size() - 1), worst});
        }

        std::cout << " 3D path\n";
        home2();
        auto up = std::make_unique<A::SimulatePathIntpl3DCommand>();
        auto fly = std::make_unique<A::PathIntpl3DCommand>();
        auto fill3 = [&](auto& q) {
            const double z[] = {60, 60, 0}, u[] = {0, 200, 200};
            for (int i = 0; i < 3; ++i) q.axis[i] = i;
            q.numPoints = 3; q.enableConstProfile = false; q.enableAutoSmooth = false;
            for (int i = 0; i < 3; ++i) { q.type[i] = A::PathIntplSegmentType::Linear; q.profile[i] = profile; q.target[0][i] = u[i]; q.target[1][i] = u[i] / 2; q.target[2][i] = z[i]; }
        };
        fill3(*up); fill3(*fly);
        up->setStartPos = true; for (double& p : up->startPos) p = 0;
        const auto go = capture_axes(s, 3, [&] { return advanced.advMotion->StartPathIntpl3DPos(fly.get()); });
        code = advanced.advMotion->SimulateTimeAtPos(up.get(), 100, 50, 60, 0, &a, &b, &c); put("3D time at the middle", code, 0, {a, b, c});
        code = advanced.advMotion->SimulateTimeAtDist(up.get(), 60, &a, &b, &c); put("3D time at distance", code, 60, {a, b, c});
        worst = 0;
        for (size_t i = 0; i < go.size(); ++i) { double p, q, r; if (advanced.advMotion->SimulatePosAtTime(up.get(), double(i), &p, &q, &r, &a, &b, &c) == 0) worst = std::max(worst, std::hypot(std::hypot(p - go[i][0], q - go[i][1]), r - go[i][2])); }
        put("3D executed: cycles, worst gap", 0, 0, {double(go.size() - 1), worst});
        home2();
        check(advanced.advMotion->FreePathIntplBuffer(0), "FreePathIntplBuffer");
    }
}
