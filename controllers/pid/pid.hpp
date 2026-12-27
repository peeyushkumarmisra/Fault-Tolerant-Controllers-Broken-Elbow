/**
 * pid.hpp
 * What:  One PID per joint. It only looks at its own joint's error, so it is the baseline.
 * Core:  Pid::reach, Pid::rescue
 * Shell: none
 */
#pragma once

#include <memory>

#include "controllers/pid/planned_moves.hpp"
#include "controllers/shared/controller.hpp"

namespace elbow {

class Pid : public Controller {
  public:
    /**
     * Purpose:    Reads this controller's gains from tunable.pid in params.yaml.
     * Input:      model, the arm's equations. params.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a gain is missing.
     */
    Pid(std::shared_ptr<const ArmModel> model, const Params& params);

    // what they do, their units and their hazards: see Controller. The first rescue call plans
    // the move, so it takes many control steps. The shared path is only for when no move fits
    Vec4 reach(const ArmState& state, const Target& target, double dt) override;
    Vec2 rescue(const ArmState& state, const RescueTarget& target, double dt) override;

  private:
    /** Purpose: what the shoulder should do now. Input: elapsed, s since the snap. Output: target,
        rad and rad/s. O(1), but plans at elapsed 0. Hazards: elapsed must start at 0. */
    RescueTarget way_out(const ArmState& state, const RescueTarget& shared, double elapsed);

    std::shared_ptr<const ArmModel> model_;
    Vec4 kp_, ki_, kd_;                       // N m/rad, N m/(rad s), N m s/rad
    Vec2 rescue_kp_, rescue_ki_, rescue_kd_;  // same units
    double limit_, rescue_calm_;              // N m, N m s/rad
    Vec4 built_up_ = Vec4::Zero();            // N m, reach
    Vec2 rescue_built_up_ = Vec2::Zero();     // N m, rescue
    PlannedMoves moves_;
    RescuePath settle_;                             // after the move
    double since_snap_ = 0.0, settle_start_ = 0.0;  // s
    double base_ = 0.0;                             // rad, at the snap
    bool settling_ = false;
};

}  // namespace elbow
