/**
 * nn_smc.hpp
 * What:  SMC plus two small networks. One learns online, during the figure 8, what the equations
 *        miss, and so notices hidden weight. The other was trained beforehand to choose the pull
 *        at the snap, for the arm as it really is.
 * Core:  NnSmc::reach, NnSmc::rescue
 * Shell: none
 */
#pragma once

#include <memory>

#include "controllers/computed_torque/planned_push.hpp"
#include "controllers/nn_smc/pull_net.hpp"
#include "controllers/shared/controller.hpp"

namespace elbow {

class NnSmc : public Controller {
  public:
    /**
     * Purpose:    Reads this controller's gains from tunable.nn_smc in params.yaml.
     * Input:      model, the arm's equations. params.
     * Output:     None.
     * Complexity: O(size of the trained network).
     * Hazards:    std::out_of_range if a gain is missing, YAML::BadFile without pull_net.yaml.
     */
    NnSmc(std::shared_ptr<const ArmModel> model, const Params& params);

    // what they do, their units and their hazards: see Controller. The shared path is only for
    // when no pull fits
    Vec4 reach(const ArmState& state, const Target& target, double dt) override;
    Vec2 rescue(const ArmState& state, const RescueTarget& target, double dt) override;

    /**
     * Purpose:    The online network's share of the torque, for the logs and the tests.
     * Input:      state, rad and rad/s.
     * Output:     (4,) N m.
     * Complexity: O(neurons).
     * Hazards:    Zero until it has learned something.
     */
    Vec4 network_torque(const ArmState& state) const;

    /**
     * Purpose:    The hidden weight at the hand that would explain what the network has learned.
     * Input:      None.
     * Output:     kg.
     * Complexity: O(1).
     * Hazards:    Weight anywhere else also counts as weight at the hand.
     */
    double noticed_kg() const;

  private:
    Eigen::VectorXd feel(const ArmState& state) const;

    /** Purpose: what the shoulder should do now. Input: elapsed, s since the snap. Output: target,
        rad, rad/s, rad/s^2. O(1), but chooses the pull at 0. Hazards: must start at 0. */
    RescueTarget way_out(const ArmState& state, const RescueTarget& shared, double elapsed);

    std::shared_ptr<const ArmModel> model_;
    Vec4 slope_, switch_;                // 1/s, rad/s^2
    double boundary_;                    // rad/s
    Vec2 rescue_slope_, rescue_switch_;  // 1/s, rad/s^2
    double rescue_boundary_, rescue_calm_;
    double learning_rate_, forget_rate_;
    double weigh_time_, gravity_;      // s, m/s^2
    Eigen::MatrixXd senses_;           // (neurons, 8), fixed random wiring
    Eigen::VectorXd offsets_;          // (neurons,)
    Eigen::MatrixXd lessons_;          // (neurons, 4), what it learns, N m
    double match_ = 0.0, size_ = 0.0;  // learned torque against the torque of 1 kg, averaged

    PullNet pull_net_;
    PlannedPush pull_;
    RescuePath settle_;                             // after the pull
    double kg_ = 0.0;                               // noticed until the snap
    double since_snap_ = 0.0, settle_start_ = 0.0;  // s
    double base_ = 0.0;                             // rad, at the snap
    bool settling_ = false;
};

}  // namespace elbow
