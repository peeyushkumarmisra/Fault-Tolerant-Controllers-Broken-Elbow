/**
 * planned_moves.hpp
 * What:  PID's own way out. A PID only follows a wanted angle, so that is what gets planned: at the
 *        snap it tries many shoulder moves, flies each one with this same PID on a flat two-link
 *        arm, and keeps the one whose hand stays closest to link 2's old line.
 * Core:  PlannedMoves::plan
 * Shell: none
 */
#pragma once

#include <random>
#include <vector>

#include "controllers/shared/flat_arm.hpp"
#include "controllers/shared/params.hpp"
#include "controllers/shared/types.hpp"

namespace elbow {

class PlannedMoves {
  public:
    /** Where the PID should want the shoulder to be: rad and rad/s. */
    struct Wish {
        double angle, speed;
    };

    /**
     * Purpose:    Reads the search settings from tunable.pid.moves, and the shoulder's gains.
     * Input:      model, params.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a setting is missing.
     */
    PlannedMoves(const ArmModel& model, const Params& params);

    /**
     * Purpose:    Finds the shoulder move that makes this PID pull the hand back along the line.
     * Input:      state at the snap, rad and rad/s. built_up, the shoulder's built-up push, N m.
     * Output:     True if the hand gets back by the full length of link 2.
     *             If not, the plan is empty and the caller needs another way out.
     * Complexity: O(guesses x rounds x tries x steps) at worst; usually one guess is enough.
     * Hazards:    Slower than one control step, so a real-time loop misses some steps, once.
     *             Random tries, but from a fixed seed: the same snap gives the same plan.
     */
    bool plan(const ArmState& state, double built_up);

    /** Purpose: length of the plan. Output: s, 0 if there is none. O(1). Hazards: none. */
    double length() const { return length_; }

    /** Purpose: the plan's own guess of the worst stray. Output: m. O(1). Hazards: no plan, 0. */
    double stray() const { return stray_; }

    /**
     * Purpose:    The planned wish, some time after the snap.
     * Input:      elapsed, s since the snap.
     * Output:     Wish.
     * Complexity: O(knots).
     * Hazards:    std::logic_error if there is no plan.
     */
    Wish at(double elapsed) const;

  private:
    /** Wanted shoulder speeds at evenly spread moments, straight lines in between. */
    struct Moves {
        double gap;              // s between two speeds
        Eigen::VectorXd speeds;  // rad/s
    };
    /** How one try went. */
    struct Try {
        double cost;    // m, the worst stray plus penalties
        double length;  // s until the hand was back, 0 if it never was
    };
    struct Start {
        FlatArm::State state;
        double built_up;  // N m
    };

    Wish wish(const Moves& moves, double elapsed) const;
    Try fly(const Start& start, const Moves& moves, double give_up) const;
    Try improve(const Start& start, Moves& moves, std::mt19937& random) const;

    FlatArm arm_;
    double kp_, ki_, kd_, built_up_limit_;  // the PID's own shoulder gains
    double limit_;                          // N m
    double highest_, dip_;                  // rad, shoulder: upper end, and room below the snap
    double step_;                           // s
    int rounds_, tries_, kept_;
    double first_spread_, last_spread_;  // rad/s
    double unfinished_cost_, outside_cost_;
    std::vector<Moves> guesses_;

    Moves best_{};
    double start_angle_ = 0.0;           // rad
    double length_ = 0.0, stray_ = 0.0;  // s, m
};

}  // namespace elbow
