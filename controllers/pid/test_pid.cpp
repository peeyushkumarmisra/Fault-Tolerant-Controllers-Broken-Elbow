/**
 * test_pid.cpp
 * What:  Checks the PID controller.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/pid/pid.hpp"
#include "controllers/pid/planned_moves.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(Pid, PassesTheBasicChecks) { expect_sane("pid"); }

// it has no model, so on target with no history it asks for nothing
TEST(Pid, OnTargetItAsksForNothing) {
    Pid pid(test_arm(), test_params());
    const Target target = Figure8(test_params()).at(6.0);
    EXPECT_LT(pid.reach({target.q, target.dq}, target, 0.001).norm(), 1e-12);
}

// a stuck arm must not build up push for ever
TEST(Pid, BuiltUpPushHasALimit) {
    Pid pid(test_arm(), test_params());
    Target target;
    target.q.setConstant(1.0);
    const ArmState stuck;
    Vec4 torque = Vec4::Zero();
    for (int i = 0; i < 20000; ++i) {
        torque = pid.reach(stuck, target, 0.001);
    }
    const Vec4 without_build_up = test_params().list("tunable.pid.kp", 4);
    EXPECT_LE((torque - without_build_up).cwiseAbs().maxCoeff(),
              test_params().number("tunable.pid.integral_limit_nm") + 1e-9);
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}

/** The shoulder push that PID has built up by then: about the arm's weight, N m. */
double built_up_at(const ArmState& state) {
    return test_arm()->bias(state.q, Vec4::Zero())(kShoulder);
}
}  // namespace

// at all three spots a move brings link 2 back; the numbers are its planned strays in m
TEST(PlannedMoves, PullLinkTwoBackAlongItsLine) {
    PlannedMoves moves(*test_arm(), test_params());
    ASSERT_TRUE(moves.plan(at_snap("edge"), built_up_at(at_snap("edge"))));
    EXPECT_LT(moves.stray(), 0.92);
    ASSERT_TRUE(moves.plan(at_snap("crossing"), built_up_at(at_snap("crossing"))));
    EXPECT_LT(moves.stray(), 0.38);
    ASSERT_TRUE(moves.plan(at_snap("centre"), built_up_at(at_snap("centre"))));
    EXPECT_LT(moves.stray(), 0.04);
}

// the wanted angle starts where the shoulder is, and its speed is really its slope
TEST(PlannedMoves, WishIsSmooth) {
    PlannedMoves moves(*test_arm(), test_params());
    const ArmState state = at_snap("centre");
    ASSERT_TRUE(moves.plan(state, 0.0));
    EXPECT_DOUBLE_EQ(moves.at(0.0).angle, state.q(kShoulder));
    constexpr double kStep = 1e-5;
    for (double time = 0.05; time < moves.length() + 0.5; time += 0.0317) {
        const double slope =
            (moves.at(time + kStep).angle - moves.at(time - kStep).angle) / (2.0 * kStep);
        EXPECT_NEAR(slope, moves.at(time).speed, 1e-2) << "at " << time;
    }
}

// the same snap must give the same plan, or no score can be repeated
TEST(PlannedMoves, SamePlanEveryTime) {
    PlannedMoves first(*test_arm(), test_params()), second(*test_arm(), test_params());
    ASSERT_TRUE(first.plan(at_snap("edge"), 0.0) && second.plan(at_snap("edge"), 0.0));
    EXPECT_EQ(first.stray(), second.stray());
}

// before a plan there is nothing to follow
TEST(PlannedMoves, NoPlanMeansNoWish) {
    PlannedMoves moves(*test_arm(), test_params());
    EXPECT_EQ(moves.length(), 0.0);
    EXPECT_THROW(moves.at(0.0), std::logic_error);
}

// without a plan, PID must still follow the shared path instead of giving up
TEST(Pid, FollowsTheSharedPathWithoutAPlan) {
    const Params weak = test_params_with("max_torque_nm: 100.0", "max_torque_nm: 0.001");
    Pid pid(test_arm(), weak);
    const ArmState state = at_snap("centre");
    RescueTarget shared;
    shared.q << state.q(kBase), state.q(kShoulder) + 0.01;
    shared.dq = state.dq.head<2>();
    EXPECT_GT(pid.rescue(state, shared, 0.001)(kShoulder), 0.0);
}

}  // namespace elbow
