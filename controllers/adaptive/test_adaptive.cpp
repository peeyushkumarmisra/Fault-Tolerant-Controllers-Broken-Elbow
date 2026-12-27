/**
 * test_adaptive.cpp
 * What:  Checks the adaptive controller, above all that it really learns.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/adaptive/adaptive.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(Adaptive, PassesTheBasicChecks) { expect_sane("adaptive"); }

TEST(Adaptive, KnowsNothingAtTheStart) {
    EXPECT_EQ(Adaptive(test_arm(), test_params()).learned_mass(), Vec2::Zero());
}

// give it an arm with hidden weight at the hand: it must notice extra weight there
TEST(Adaptive, NoticesTheHiddenWeight) {
    const double hidden = test_params().number("fixed.scenarios.heavy_load_kg");
    Adaptive adaptive(test_arm(), test_params());
    const Flight flight = fly(adaptive, *test_arm(HEAVY_URDF), 20.0);
    EXPECT_TRUE(flight.finished);
    EXPECT_GT(adaptive.learned_mass()(1), hidden / 2.0);
    EXPECT_LT(adaptive.learned_mass()(1), hidden * 1.5);
}

// on a normal arm there is nothing to learn
TEST(Adaptive, LearnsNothingWhenNothingIsHidden) {
    Adaptive adaptive(test_arm(), test_params());
    fly(adaptive, *test_arm(), 12.0);
    EXPECT_LT(adaptive.learned_mass().norm(), 0.05);
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}

PlannedPush adaptive_push(const Params& params, const ArmModel& arm = *test_arm()) {
    return PlannedPush(arm, params, "tunable.adaptive.push",
                       {"short", "medium", "medium_loaded", "long"});
}
}  // namespace

// learning the hidden weight must give the same flat arm as being told about it
TEST(FlatArm, LearnedWeightMatchesTheLoadedArm) {
    const Params params = test_params();
    const double link1 = params.number("fixed.arm.link1_length_m");
    const double link2 = params.number("fixed.arm.link2_length_m");
    FlatArm learned(*test_arm(), link1, link2);
    learned.add_weight(Vec2(0.0, params.number("fixed.scenarios.heavy_load_kg")),
                       params.number("fixed.arm.gravity_m_s2"));
    const FlatArm loaded(*test_arm(HEAVY_URDF), link1, link2);
    const FlatArm::State now{0.7, -1.2, 1.5, -2.0};
    EXPECT_LT((learned.accelerate(now, 40.0) - loaded.accelerate(now, 40.0)).norm(), 1e-6);
}

// with nothing learned, a push fits at all three spots; the numbers are its planned strays in m
TEST(AdaptivePush, PullsLinkTwoBackAlongItsLine) {
    PlannedPush push = adaptive_push(test_params());
    ASSERT_TRUE(push.plan(at_snap("edge")));
    EXPECT_LT(push.stray(), 0.92);
    ASSERT_TRUE(push.plan(at_snap("crossing")));
    EXPECT_LT(push.stray(), 0.38);
    ASSERT_TRUE(push.plan(at_snap("centre")));
    EXPECT_LT(push.stray(), 0.04);
}

// planning with the learned weight must be as good as planning on the arm that really has it
TEST(AdaptivePush, PlansForTheLearnedWeight) {
    const Vec2 hidden(0.0, test_params().number("fixed.scenarios.heavy_load_kg"));
    PlannedPush learned = adaptive_push(test_params());
    PlannedPush told = adaptive_push(test_params(), *test_arm(HEAVY_URDF));
    ASSERT_TRUE(learned.plan(at_snap("centre"), hidden));
    ASSERT_TRUE(told.plan(at_snap("centre")));
    EXPECT_NEAR(learned.stray(), told.stray(), 1e-3);
    EXPECT_LT(learned.stray(), 0.05);
}

// extra weight is for one plan only
TEST(AdaptivePush, ForgetsTheWeightOfTheLastPlan) {
    PlannedPush used = adaptive_push(test_params()), fresh = adaptive_push(test_params());
    used.plan(at_snap("centre"), Vec2(0.0, 1.0));
    ASSERT_TRUE(used.plan(at_snap("centre")) && fresh.plan(at_snap("centre")));
    EXPECT_EQ(used.stray(), fresh.stray());
}

// without a plan, it must still follow the shared path instead of giving up
TEST(Adaptive, FollowsTheSharedPathWithoutAPlan) {
    const Params weak = test_params_with("max_torque_nm: 100.0", "max_torque_nm: 0.001");
    const auto arm = test_arm();
    const ArmState state = at_snap("centre");
    PlannedPush push = adaptive_push(weak);
    ASSERT_FALSE(push.plan(state));
    Adaptive low(arm, weak), high(arm, weak);
    RescueTarget shared;
    shared.q = state.q.head<2>();
    shared.dq = state.dq.head<2>();
    const double before = low.rescue(state, shared, 0.001)(kShoulder);
    shared.q(kShoulder) += 0.01;
    EXPECT_GT(high.rescue(state, shared, 0.001)(kShoulder), before);
}

}  // namespace elbow
