#include "harness.hpp"

void add_observations(Catalog& catalog) {
    for (const unsigned budget : {20u, 2000u}) {
        catalog["wait-budget-" + std::to_string(budget)] = {1, [=](Session& session) {
            session.must("StartPos", [&] { return session.start(0, 400); });
            session.call("Wait(axis0)", [&] { return session.core.motion->Wait(0, budget); });
            session.note("axis0 position=" + std::to_string(session.axis(0).posCmd));
            session.until_idle();
        }};
    }

    for (const auto& [name, condition] : {
        std::pair{"idle", Motion::WaitConditionType::AxisIdle},
        std::pair{"started", Motion::WaitConditionType::MotionStarted},
        std::pair{"override-ready", Motion::WaitConditionType::MotionStartedOverrideReady}
    }) {
        catalog[std::string("wait-condition-") + name] = {1, [=](Session& session) {
            session.must("StartPos", [&] { return session.start(0, 400); });
            Motion::WaitCondition wait;
            wait.waitConditionType = condition;
            wait.axisCount = 1;
            wait.axis[0] = 0;
            session.call("Wait(condition)", [&] { return session.core.motion->Wait(&wait, 2000); });
            session.note("axis0 position=" + std::to_string(session.axis(0).posCmd));
            session.until_idle();
        }};
    }
}
