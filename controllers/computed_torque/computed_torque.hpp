/**
 * computed_torque.hpp
 * What:  Computed torque: cancels the arm's own forces, then steers like a spring and brake.
 * Core:  ComputedTorque::reach, ComputedTorque::rescue
 * Shell: none
 */
#pragma once

#include <memory>

#include "controllers/computed_torque/planned_push.hpp"
#include "controllers/shared/controller.hpp"

namespace elbow {

class ComputedTorque : public Controller {
  public:
    /**
     * Purpose:    Reads this controller's gains from tunable.computed_torque in params.yaml.
     * Input:      model, the arm's equations. params.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a gain is missing.
     */
    ComputedTorque(std::shared_ptr<const ArmModel> model, const Params& params);

    // what they do, their units and their hazards: see Controller. The first rescue call plans
    // the push, so it takes many control steps. The shared path is only for when no push fits
    Vec4 reach(const ArmState& state, const Target& target, double dt) override;
    Vec2 rescue(const ArmState& state, const RescueTarget& target, double dt) override;

  private:
    /** Purpose: what the shoulder should do now. Input: elapsed, s since the snap. Output: target,
        rad, rad/s, rad/s^2. O(1), but plans at elapsed 0. Hazards: elapsed must start at 0. */
    RescueTarget way_out(const ArmState& state, const RescueTarget& shared, double elapsed);

    std::shared_ptr<const ArmModel> model_;
    Vec4 kp_, kd_;                // 1/s^2, 1/s
    Vec2 rescue_kp_, rescue_kd_;  // 1/s^2, 1/s
    double rescue_calm_;          // 1/s
    PlannedPush push_;
    RescuePath settle_;                             // after the push
    double since_snap_ = 0.0, settle_start_ = 0.0;  // s
    double base_ = 0.0;                             // rad, at the snap
    bool settling_ = false;
};

}  // namespace elbow
