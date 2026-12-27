/**
 * test_nn_smc.cpp
 * What:  Checks the neural network SMC: the network that learns online, and the trained one.
 * Core:  none
 * Shell: the tests
 */
#include "controllers/nn_smc/nn_smc.hpp"
#include "controllers/nn_smc/pull_net.hpp"
#include "controllers/shared/test_arm.hpp"

namespace elbow {

TEST(NnSmc, PassesTheBasicChecks) { expect_sane("nn_smc"); }

TEST(NnSmc, NetworkStartsEmpty) {
    const NnSmc controller(test_arm(), test_params());
    EXPECT_EQ(controller.network_torque(off_target_moment().state), Vec4::Zero());
    EXPECT_EQ(controller.noticed_kg(), 0.0);
}

// the same seed must give the same run, or results can't be repeated
TEST(NnSmc, SameSeedSameRun) {
    NnSmc first(test_arm(), test_params());
    NnSmc second(test_arm(), test_params());
    const auto heavy = test_arm(HEAVY_URDF);
    EXPECT_EQ(fly(first, *heavy, 5.0).end.q, fly(second, *heavy, 5.0).end.q);
}

// with hidden weight, the network must take over part of the work and help the tracking
TEST(NnSmc, LearningHelpsWithHiddenWeight) {
    const auto heavy = test_arm(HEAVY_URDF);
    NnSmc learning(test_arm(), test_params());
    NnSmc frozen(test_arm(), test_params_with("learning_rate: 500.0", "learning_rate: 0.0"));
    const Flight with = fly(learning, *heavy, 16.0);
    const Flight without = fly(frozen, *heavy, 16.0);
    EXPECT_GT(learning.network_torque(with.end).norm(), 0.5);
    EXPECT_LT(with.usual_error, without.usual_error);
}

// what it has learned must add up to the weight that is really there
TEST(NnSmc, NoticesHowMuchWeightIsHidden) {
    NnSmc loaded(test_arm(), test_params()), bare(test_arm(), test_params());
    fly(loaded, *test_arm(HEAVY_URDF), 8.0);
    fly(bare, *test_arm(), 8.0);
    EXPECT_NEAR(loaded.noticed_kg(), test_params().number("fixed.scenarios.heavy_load_kg"), 0.05);
    EXPECT_NEAR(bare.noticed_kg(), 0.0, 0.05);
}

namespace {
/** Where the arm is when the elbow dies, if it follows the 8 exactly. */
ArmState at_snap(const std::string& spot) {
    const Figure8 figure8(test_params());
    const Target target = figure8.at(figure8.snap_time(spot));
    return {target.q, target.dq};
}

/** Planned stray in m of the best pull that the network offers. */
double planned_stray(const std::string& spot, double kg) {
    const ArmState state = at_snap(spot);
    PlannedPush pull(*test_arm(), test_params(), "tunable.nn_smc.pull", kPulls);
    pull.start_from(PullNet().choose(state, kg));
    EXPECT_TRUE(pull.plan(state, Vec2(0.0, kg))) << spot << " with " << kg << " kg";
    return pull.stray();
}
}  // namespace

// if this fails after new training, or after new numbers in params.yaml, train again
TEST(PullNet, PullsLinkTwoBackAlongItsLine) {
    EXPECT_EQ(PullNet().limit(), test_params().number("fixed.arm.max_torque_nm"));
    EXPECT_LT(planned_stray("edge", 0.0), 0.92);
    EXPECT_LT(planned_stray("crossing", 0.0), 0.38);
    EXPECT_LT(planned_stray("centre", 0.0), 0.04);
}

// 0.75 kg was left out of the training on purpose
TEST(PullNet, CopesWithWeightItNeverPractised) {
    const double hidden = test_params().number("fixed.scenarios.heavy_load_kg");
    EXPECT_LT(planned_stray("edge", hidden), 0.95);
    EXPECT_LT(planned_stray("crossing", hidden), 0.42);
    EXPECT_LT(planned_stray("centre", hidden), 0.06);
}

TEST(PullNet, MissingFileIsAnError) { EXPECT_ANY_THROW(PullNet("no_such_file.yaml")); }

}  // namespace elbow
