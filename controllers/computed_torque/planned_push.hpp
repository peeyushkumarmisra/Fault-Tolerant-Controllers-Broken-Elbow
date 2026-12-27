/**
 * planned_push.hpp
 * What:  Computed torque's own way out. This controller can give the shoulder any acceleration the
 *        motor allows, so that is what gets planned: at the snap it tries many accelerations on a
 *        flat two-link arm, works out the torque for each one like the controller does, and keeps
 *        the one whose hand stays closest to link 2's old line. Adaptive uses it too, on an arm
 *        that carries the weight it has learned, and so do backstepping and NN-SMC.
 * Core:  PlannedPush::plan
 * Shell: none
 */
#pragma once

#include <random>
#include <string>
#include <utility>
#include <vector>

#include "controllers/shared/flat_arm.hpp"
#include "controllers/shared/params.hpp"
#include "controllers/shared/types.hpp"

namespace elbow {

class PlannedPush {
  public:
    /** What the shoulder should do at one moment: rad, rad/s, rad/s^2. */
    struct Moment {
        double angle, speed, accel;
    };

    /** Wanted shoulder accelerations at evenly spread moments, straight lines in between. */
    struct Push {
        double gap;              // s between two accelerations
        Eigen::VectorXd accels;  // rad/s^2
        double first_spread;     // rad/s^2, how wide to try at first
    };

    /**
     * Purpose:    Reads the search settings from params.yaml.
     * Input:      model, params. place, where the settings are; each controller has its own.
     *             first_pushes, the names of the pushes to start from.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    std::out_of_range if a setting is missing, std::invalid_argument if it is
     *             too small.
     */
    PlannedPush(const ArmModel& model, const Params& params,
                const std::string& place = "tunable.computed_torque.push",
                const std::vector<std::string>& first_pushes = {"short", "medium", "long"});

    /**
     * Purpose:    Finds the shoulder accelerations that pull the hand back along the line.
     * Input:      state at the snap, rad and rad/s. extra_kg (2,), weight at the elbow and at the
     *             hand that the model doesn't know about.
     * Output:     True if the hand gets back by the full length of link 2.
     *             If not, the plan is empty and the caller needs another way out.
     * Complexity: O(guesses x rounds x tries x steps) at worst; usually one guess is enough.
     * Hazards:    Slower than one control step, so a real-time loop misses some steps, once.
     *             Random tries, but from a fixed seed: the same snap gives the same plan.
     */
    bool plan(const ArmState& state, const Vec2& extra_kg = Vec2::Zero());

    /** Purpose: other first pushes than the ones in params.yaml, e.g. from a network. Input:
        pushes, as many accelerations each as before. O(1). Hazards: stay until changed again. */
    void start_from(std::vector<Push> pushes) { guesses_ = std::move(pushes); }

    /** Purpose: length of the plan. Output: s, 0 if there is none. O(1). Hazards: none. */
    double length() const { return moments_.size() * step_; }

    /** Purpose: the plan's own guess of the worst stray. Output: m. O(1). Hazards: no plan, 0. */
    double stray() const { return stray_; }

    /**
     * Purpose:    The planned moment, some time after the snap.
     * Input:      elapsed, s since the snap.
     * Output:     Moment. Its acceleration is one the motor can really give.
     * Complexity: O(1).
     * Hazards:    std::logic_error if there is no plan.
     */
    Moment at(double elapsed) const;

  private:
    /** How one try went. */
    struct Try {
        double cost;  // m, the worst stray plus penalties
        bool fine;    // the hand got back, and the shoulder stayed in its room
    };

    Try fly(FlatArm::State now, const Push& push, double give_up,
            std::vector<Moment>* moments = nullptr) const;
    Try improve(const FlatArm::State& start, Push& push, std::mt19937& random) const;

    const FlatArm bare_;    // without extra weight
    const double gravity_;  // m/s^2
    FlatArm arm_;           // the one the plan is for
    double limit_;          // N m
    double highest_, dip_;  // rad, shoulder: upper end, and room below the snap
    double step_;           // s
    int rounds_, tries_, kept_;
    double last_spread_;  // share of the first spread
    double unfinished_cost_, outside_cost_;
    std::vector<Push> guesses_;

    std::vector<Moment> moments_;
    double stray_ = 0.0;  // m
};

}  // namespace elbow
