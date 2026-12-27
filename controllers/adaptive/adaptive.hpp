/**
 * adaptive.hpp
 * What:  Adaptive control: learns extra weight at the elbow and the hand while it runs, and
 *        plans its way out for the arm it has learned.
 * Core:  Adaptive::reach, Adaptive::rescue
 * Shell: none
 */
#pragma once

#include <memory>

#include "controllers/computed_torque/planned_push.hpp"
#include "controllers/shared/controller.hpp"

namespace elbow {

class Adaptive : public Controller {
  public:
    /**
     * Purpose:    Reads this controller's gains from tunable.adaptive in params.yaml.
     * Input:      model, the arm's equations. params.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a gain is missing.
     */
    Adaptive(std::shared_ptr<const ArmModel> model, const Params& params);

    // what they do, their units and their hazards: see Controller. The first rescue call plans
    // the push, so it takes many control steps. The shared path is only for when no push fits
    Vec4 reach(const ArmState& state, const Target& target, double dt) override;
    Vec2 rescue(const ArmState& state, const RescueTarget& target, double dt) override;

    /**
     * Purpose:    Shows what it has learned, for the logs and the tests.
     * Input:      None.
     * Output:     (2,) kg of extra weight at the elbow and at the hand.
     * Complexity: O(1).
     * Hazards:    Only right if the arm moves enough to feel the weight.
     */
    Vec2 learned_mass() const { return learned_; }

  private:
    /** Purpose: what the shoulder should do now. Input: elapsed, s since the snap. Output: target,
        rad, rad/s, rad/s^2. O(1), but plans at elapsed 0. Hazards: elapsed must start at 0. */
    RescueTarget way_out(const ArmState& state, const RescueTarget& shared, double elapsed);

    std::shared_ptr<const ArmModel> model_;
    using Lesson = Eigen::Matrix<double, 4, 2>;  // torque caused by 1 kg at elbow and hand

    /** Purpose: updates the learned weight. Input: signal, how the error lines up with each
        weight. rate, how fast. dt s. Output: none. O(1). Hazards: none, the limits hold. */
    void learn(const Vec2& signal, double rate, double dt);

    Vec4 slope_, speed_gain_;                // 1/s, N m s/rad
    Vec2 rescue_slope_, rescue_speed_gain_;  // same units
    double learning_rate_, rescue_learning_rate_, mass_min_, mass_max_, rescue_calm_, gravity_;
    Vec2 learned_ = Vec2::Zero();  // kg, elbow and hand
    PlannedPush push_;
    RescuePath settle_;                             // after the push
    double since_snap_ = 0.0, settle_start_ = 0.0;  // s
    double base_ = 0.0;                             // rad, at the snap
    bool settling_ = false;
};

}  // namespace elbow
