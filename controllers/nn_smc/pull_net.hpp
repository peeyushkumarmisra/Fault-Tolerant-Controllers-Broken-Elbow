/**
 * pull_net.hpp
 * What:  The trained network that chooses NN-SMC's pull at the snap. train_pull.py trains it.
 * Core:  PullNet::choose
 * Shell: PullNet::PullNet (reads the file)
 */
#pragma once

#include <string>
#include <vector>

#include "controllers/computed_torque/planned_push.hpp"
#include "controllers/shared/types.hpp"

namespace elbow {

/** The kinds of pull. train_pull.py has the same list, in the same order. */
inline const std::vector<std::string> kPulls{"short", "medium", "medium_loaded", "long",
                                             "long_loaded"};

class PullNet {
  public:
    /**
     * Purpose:    Loads the trained network.
     * Input:      path to pull_net.yaml; without one, the file that train_pull.py writes.
     * Output:     None.
     * Complexity: O(size of the network).
     * Hazards:    YAML::BadFile if it isn't there, std::length_error if it doesn't fit together.
     */
    explicit PullNet(const std::string& path = "");

    /**
     * Purpose:    One pull of each kind for this snap. The caller flies them and keeps the best.
     * Input:      state at the snap, rad and rad/s. extra_kg, hidden weight noticed at the hand.
     * Output:     The pulls, in the order of kPulls.
     * Complexity: O(neurons^2); a few microseconds.
     * Hazards:    Only good for snaps like the ones it practised on. More weight than it ever
     *             practised with counts as the most it knows.
     */
    std::vector<PlannedPush::Push> choose(const ArmState& state, double extra_kg) const;

    /** Purpose: the motor limit it was trained for. Output: N m. O(1). Hazards: none. */
    double limit() const { return limit_; }

  private:
    using Matrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    struct Layer {
        Matrix weights;
        Eigen::VectorXd offsets;
    };

    double limit_;                     // N m
    double gap_reach_, heaviest_;      // share, kg
    Eigen::VectorXd middle_, spread_;  // (5,), bring every input to about -1 to 1
    Matrix first_pulls_;               // (ways, knots + 1), rad/s^2, and s in the last column
    Eigen::VectorXd reach_;            // (ways,) rad/s^2 per answer of 1
    std::vector<Layer> layers_;
};

}  // namespace elbow
