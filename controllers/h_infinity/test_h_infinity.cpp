/**
 * test_h_infinity.cpp
 * What:  Checks the H-infinity controller.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/h_infinity/h_infinity.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(HInfinity, PassesTheBasicChecks) { expect_sane("h_infinity"); }

// asking for the impossible must fail loudly, not return a bad controller
TEST(HInfinity, TooSmallGammaThrows) {
    const Params greedy = test_params_with("        gamma: 0.05 ", "        gamma: 0.01 ");
    EXPECT_THROW(HInfinity(test_arm(), greedy), std::runtime_error);
}

// with the same costs, planning for pushes must make it stiffer than LQR. With a huge gamma it
// plans for no pushes at all, and that is LQR
TEST(HInfinity, IsStifferThanLqr) {
    const Params params = test_params();
    HInfinity lqr(test_arm(), test_params_with("        gamma: 0.05 ", "        gamma: 1.0e6 "));
    HInfinity robust(test_arm(), params);
    Target target;
    target.q = Figure8(params).pose(0.25);
    const ArmState at_pose{target.q, Vec4::Zero()};
    const ArmState pushed{target.q + Vec4(0.0, 0.02, 0.0, 0.0), Vec4::Zero()};
    const double soft =
        (lqr.reach(pushed, target, 0.001) - lqr.reach(at_pose, target, 0.001)).norm();
    const double stiff =
        (robust.reach(pushed, target, 0.001) - robust.reach(at_pose, target, 0.001)).norm();
    EXPECT_GT(stiff, soft);
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}

PlannedPull tough_pull(double push_strength) {
    return PlannedPull(*test_arm(), test_params(), "tunable.h_infinity.pull", push_strength);
}

double strength() {
    const Params params = test_params();
    return params.number("tunable.h_infinity.push_size") /
           params.number("tunable.h_infinity.pull.gamma");
}
}  // namespace

// one planner for all three snap points; the numbers are its planned strays in m, a little loosened
TEST(HInfinityPull, BringsLinkTwoBackFromEverySnap) {
    PlannedPull pull = tough_pull(strength());
    ASSERT_TRUE(pull.plan(at_snap("edge")));
    EXPECT_LT(pull.stray(), 0.92);
    ASSERT_TRUE(pull.plan(at_snap("crossing")));
    EXPECT_LT(pull.stray(), 0.38);
    ASSERT_TRUE(pull.plan(at_snap("centre")));
    EXPECT_LT(pull.stray(), 0.04);
}

// expecting pushes must not change the plan, but a push must cost less. The cost is the one the
// gains are made for: hand off its path, speeds and torque
TEST(HInfinityPull, ExpectingPushesMakesAPushHurtLess) {
    const Params params = test_params();
    const FlatArm flat(*test_arm(), params.number("fixed.arm.link1_length_m"),
                       params.number("fixed.arm.link2_length_m"));
    const ArmState snap = at_snap("centre");
    const auto miss = [&](double push_strength, double push) {
        constexpr double kStep = 0.001;
        PlannedPull pull = tough_pull(push_strength);
        EXPECT_TRUE(pull.plan(snap));
        FlatArm::State now{snap.q(kShoulder), snap.q(kElbowPitch), snap.dq(kShoulder),
                           snap.dq(kElbowPitch)};
        double worst = 0.0;
        for (double time = 0.0; time < pull.length(); time += kStep) {
            const PlannedPull::Moment plan = pull.at(time);
            const FlatArm::State want{plan.state(0), plan.state(1), plan.state(2), plan.state(3)};
            worst = std::max(worst, (flat.hand(now) - flat.hand(want)).norm());
            const Vec4 state(now.shoulder, now.elbow, now.shoulder_speed, now.elbow_speed);
            const Vec2 accel =
                flat.accelerate(now, plan.torque + plan.gain.dot(plan.state - state), push);
            now.shoulder_speed += kStep * accel(0);
            now.elbow_speed += kStep * accel(1);
            now.shoulder += kStep * now.shoulder_speed;
            now.elbow += kStep * now.elbow_speed;
        }
        return worst;
    };
    for (const double push : {-2.0, 2.0}) {
        EXPECT_LT(miss(strength(), push), miss(0.0, push)) << push;
    }
}

// no gains can beat any push: it must settle for less instead of failing during a rescue
TEST(HInfinityPull, SettlesForLessWhenThePushIsTooBig) {
    PlannedPull pull = tough_pull(1e3 * strength());
    ASSERT_TRUE(pull.plan(at_snap("centre")));
    for (double time = 0.0; time < pull.length(); time += 0.01) {
        EXPECT_TRUE(pull.at(time).gain.allFinite());
    }
    EXPECT_GT(pull.at(0.0).gain.norm(), 0.0);
}

// where no pull fits, it must still move the arm out
TEST(HInfinityPull, StillRescuesWithoutAPlan) {
    const Params blocked = test_params_with("shoulder_max_rad: 3.1416", "shoulder_max_rad: 0.1");
    HInfinity robust(test_arm(), blocked);
    const Vec2 torque = robust.rescue(at_snap("centre"), RescueTarget(), 0.001);
    EXPECT_TRUE(torque.allFinite());
    EXPECT_GT(torque.norm(), 0.0);
}

// an elbow push in the flat arm must do the same as in the full model
TEST(FlatArm, ElbowPushMatchesTheFullModel) {
    const auto arm = test_arm();
    const Params params = test_params();
    const FlatArm flat(*arm, params.number("fixed.arm.link1_length_m"),
                       params.number("fixed.arm.link2_length_m"));
    const Vec4 full = arm->accelerate(Vec4(0.0, 0.7, -1.2, 0.0), Vec4(0.0, 1.5, -2.0, 0.0),
                                      Vec4(0.0, 40.0, 7.0, 0.0));
    const Vec2 fast = flat.accelerate({0.7, -1.2, 1.5, -2.0}, 40.0, 7.0);
    EXPECT_LT((full.segment<2>(kShoulder) - fast).norm(), 1e-6);
}

}  // namespace elbow
