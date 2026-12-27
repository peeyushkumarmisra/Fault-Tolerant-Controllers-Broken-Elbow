/**
 * test_backstepping.cpp
 * What:  Checks the backstepping controller.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/backstepping/backstepping.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(Backstepping, PassesTheBasicChecks) { expect_sane("backstepping"); }

// its proof says this "energy" of the errors may only go down; check it on the real equations
TEST(Backstepping, ErrorEnergyGoesDown) {
    const auto arm = test_arm();
    const Params params = test_params();
    Backstepping controller(arm, params);
    const Vec4 gain = params.list("tunable.backstepping.angle_gain", 4);
    const auto energy = [&](const ArmState& state, const Target& target) {
        const Vec4 error = angle_error(target.q, state.q);
        const Vec4 gap = target.dq + gain.cwiseProduct(error) - state.dq;
        return 0.5 * error.squaredNorm() + 0.5 * gap.dot(arm->inertia(state.q) * gap);
    };
    const Figure8 figure8(params);
    ArmState state = off_target_moment().state;
    double time = 6.0;
    double last = energy(state, figure8.at(time));
    for (int i = 0; i < 200; ++i) {
        const Vec4 torque = controller.reach(state, figure8.at(time), 0.001);
        const Vec4 accel = arm->accelerate(state.q, state.dq, torque);
        state.q += 0.001 * state.dq;
        state.dq += 0.001 * accel;
        time += 0.001;
        const double now = energy(state, figure8.at(time));
        EXPECT_LE(now, last + 1e-4) << "step " << i;
        last = now;
    }
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}

PlannedPush backstepping_push(const Params& params) {
    return PlannedPush(*test_arm(), params, "tunable.backstepping.push");
}
}  // namespace

// at all three spots a push brings link 2 back; the numbers are its planned strays in m
TEST(BacksteppingPush, PullsLinkTwoBackAlongItsLine) {
    PlannedPush push = backstepping_push(test_params());
    ASSERT_TRUE(push.plan(at_snap("edge")));
    EXPECT_LT(push.stray(), 0.92);
    ASSERT_TRUE(push.plan(at_snap("crossing")));
    EXPECT_LT(push.stray(), 0.38);
    ASSERT_TRUE(push.plan(at_snap("centre")));
    EXPECT_LT(push.stray(), 0.04);
}

// on the flat arm, both stages together must follow the plan, inside the motor's limit
TEST(Backstepping, FollowsItsPlan) {
    const auto arm = test_arm();
    const Params params = test_params();
    Backstepping controller(arm, params);
    PlannedPush push = backstepping_push(params);
    ArmState state = at_snap("centre");
    // the flat arm has a still base
    state.dq(kBase) = state.dq(kElbowSide) = 0.0;
    ASSERT_TRUE(push.plan(state));
    const double limit = params.number("fixed.arm.max_torque_nm");
    constexpr double kStep = 0.001;
    for (int i = 0; i * kStep < push.length(); ++i) {
        EXPECT_NEAR(state.q(kShoulder), push.at(i * kStep).angle, 0.02) << "at step " << i;
        Vec4 torque = Vec4::Zero();
        torque.head<2>() = controller.rescue(state, {}, kStep).cwiseMax(-limit).cwiseMin(limit);
        state.dq += kStep * arm->accelerate(state.q, state.dq, torque);
        state.q += kStep * state.dq;
    }
}

// without a plan, it must still follow the shared path instead of giving up
TEST(Backstepping, FollowsTheSharedPathWithoutAPlan) {
    const Params weak = test_params_with("max_torque_nm: 100.0", "max_torque_nm: 0.001");
    const auto arm = test_arm();
    const ArmState state = at_snap("centre");
    PlannedPush push = backstepping_push(weak);
    ASSERT_FALSE(push.plan(state));
    Backstepping low(arm, weak), high(arm, weak);
    RescueTarget shared;
    shared.q = state.q.head<2>();
    shared.dq = state.dq.head<2>();
    const double before = low.rescue(state, shared, 0.001)(kShoulder);
    shared.q(kShoulder) += 0.01;
    EXPECT_GT(high.rescue(state, shared, 0.001)(kShoulder), before);
}

}  // namespace elbow
