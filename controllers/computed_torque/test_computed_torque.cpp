/**
 * test_computed_torque.cpp
 * What:  Checks the computed torque controller.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/computed_torque/computed_torque.hpp"
#include "controllers/computed_torque/planned_push.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(ComputedTorque, PassesTheBasicChecks) { expect_sane("computed_torque"); }

// with a perfect model, the error must behave exactly like a spring and a brake
TEST(ComputedTorque, ErrorActsLikeASpring) {
    const auto arm = test_arm();
    const Params params = test_params();
    ComputedTorque controller(arm, params);
    const Moment now = off_target_moment();
    const Vec4 accel =
        arm->accelerate(now.state.q, now.state.dq, controller.reach(now.state, now.target, 0.001));
    const Vec4 kp = params.list("tunable.computed_torque.kp", 4);
    const Vec4 kd = params.list("tunable.computed_torque.kd", 4);
    const Vec4 want = now.target.ddq + kp.cwiseProduct(now.target.q - now.state.q) +
                      kd.cwiseProduct(now.target.dq - now.state.dq);
    EXPECT_LT((accel - want).norm(), 1e-9);
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}
}  // namespace

// at all three spots a push brings link 2 back; the numbers are its planned strays in m
TEST(PlannedPush, PullsLinkTwoBackAlongItsLine) {
    PlannedPush push(*test_arm(), test_params());
    ASSERT_TRUE(push.plan(at_snap("edge")));
    EXPECT_LT(push.stray(), 0.92);
    ASSERT_TRUE(push.plan(at_snap("crossing")));
    EXPECT_LT(push.stray(), 0.38);
    ASSERT_TRUE(push.plan(at_snap("centre")));
    EXPECT_LT(push.stray(), 0.04);
}

// the plan starts where the shoulder is, and its angle, speed and acceleration belong together
TEST(PlannedPush, MomentsBelongTogether) {
    PlannedPush push(*test_arm(), test_params());
    const ArmState state = at_snap("centre");
    ASSERT_TRUE(push.plan(state));
    EXPECT_DOUBLE_EQ(push.at(0.0).angle, state.q(kShoulder));
    EXPECT_DOUBLE_EQ(push.at(0.0).speed, state.dq(kShoulder));
    const double step = test_params().number("tunable.computed_torque.push.step_s");
    for (int i = 0; (i + 2) * step < push.length(); ++i) {
        // the middle of a step, so rounding can't pick the wrong one
        const auto now = push.at((i + 0.5) * step), next = push.at((i + 1.5) * step);
        const auto start = push.at(i * step), end = push.at((i + 1) * step);
        EXPECT_NEAR((end.speed - start.speed) / step, now.accel, 1e-6) << "step " << i;
        EXPECT_NEAR(next.angle - now.angle, step * (now.speed + next.speed) / 2.0, 1e-2);
    }
}

// on the flat arm, the controller's own torque must follow the plan, inside the motor's limit
TEST(ComputedTorque, FollowsItsPlan) {
    const auto arm = test_arm();
    const Params params = test_params();
    ComputedTorque controller(arm, params);
    PlannedPush push(*arm, params);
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

// the same snap must give the same plan, or no score can be repeated
TEST(PlannedPush, SamePlanEveryTime) {
    PlannedPush first(*test_arm(), test_params()), second(*test_arm(), test_params());
    ASSERT_TRUE(first.plan(at_snap("edge")) && second.plan(at_snap("edge")));
    EXPECT_EQ(first.stray(), second.stray());
}

// before a plan there is nothing to follow
TEST(PlannedPush, NoPlanMeansNoMoment) {
    PlannedPush push(*test_arm(), test_params());
    EXPECT_EQ(push.length(), 0.0);
    EXPECT_THROW(push.at(0.0), std::logic_error);
}

// without a plan, it must still follow the shared path instead of giving up
TEST(ComputedTorque, FollowsTheSharedPathWithoutAPlan) {
    const Params weak = test_params_with("max_torque_nm: 100.0", "max_torque_nm: 0.001");
    const auto arm = test_arm();
    const ArmState state = at_snap("centre");
    PlannedPush push(*arm, weak);
    ASSERT_FALSE(push.plan(state));
    ComputedTorque low(arm, weak), high(arm, weak);
    RescueTarget shared;
    shared.q = state.q.head<2>();
    shared.dq = state.dq.head<2>();
    const double before = low.rescue(state, shared, 0.001)(kShoulder);
    shared.q(kShoulder) += 0.01;
    EXPECT_GT(high.rescue(state, shared, 0.001)(kShoulder), before);
}

}  // namespace elbow
