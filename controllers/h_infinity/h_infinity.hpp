/**
 * h_infinity.hpp
 * What:  H-infinity: like LQR, but planned for the worst push instead of no push. After the snap
 *        it pulls link 2 back along a plan, and holds the arm on it against the worst push.
 * Core:  HInfinity::reach, HInfinity::rescue
 * Shell: none
 */
#pragma once

#include <memory>

#include "controllers/lqr/planned_pull.hpp"
#include "controllers/shared/controller.hpp"

namespace elbow {

class HInfinity : public Controller {
  public:
    /**
     * Purpose:    Reads this controller's gains from tunable.h_infinity in params.yaml.
     * Input:      model, the arm's equations. params.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a gain is missing, std::runtime_error if a gamma is too
     *             small.
     */
    HInfinity(std::shared_ptr<const ArmModel> model, const Params& params);

    // what they do, their units and their hazards: see Controller. The first rescue call plans
    // the pull, so it takes many control steps. It finds its own way out, not the shared path
    Vec4 reach(const ArmState& state, const Target& target, double dt) override;
    Vec2 rescue(const ArmState& state, const RescueTarget& target, double dt) override;

  private:
    /** Purpose: torque after the pull, or when no pull fits. Input: state. elapsed, s since the
        snap. Output: (2,) N m. O(1). Hazards: none. */
    Vec2 swing_up(const ArmState& state, double elapsed);

    std::shared_ptr<const ArmModel> model_;
    Vec4 hold_;                         // N m, carries the weight at the pose
    Eigen::Matrix<double, 4, 8> gain_;  // feedback on (angles, speeds)
    Vec4 rescue_pose_;                  // rad, shoulder up and dead link hanging
    Vec2 rescue_hold_;                  // N m
    Eigen::Matrix<double, 2, 8> rescue_gain_;
    PlannedPull pull_;
    RescuePath spare_;                             // when no pull fits
    RescuePath settle_;                            // after the pull
    double since_snap_ = 0.0, swing_start_ = 0.0;  // s
    double base_ = 0.0;                            // rad, at the snap
    bool swinging_ = false;
};

}  // namespace elbow
