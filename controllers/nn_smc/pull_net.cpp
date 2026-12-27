/**
 * pull_net.cpp
 * What:  The trained network that chooses NN-SMC's pull at the snap.
 * Core:  PullNet::choose
 * Shell: PullNet::PullNet (reads the file)
 */
#include "controllers/nn_smc/pull_net.hpp"

#include <algorithm>
#include <cmath>

#include "controllers/shared/params.hpp"

namespace elbow {

namespace {
constexpr int kSenses = 5;  // shoulder, elbow, their speeds, hidden weight
constexpr int kWays = 5;    // kinds of pull, in the order of kPulls
constexpr int kParts = 9;   // 8 accelerations and the gap between them
}  // namespace

PullNet::PullNet(const std::string& path) {
    const Params file(path.empty() ? PULL_NET_FILE : path);
    const auto matrix = [&file](const std::string& name, int rows, int columns) -> Matrix {
        const Eigen::VectorXd numbers = file.list(name, rows * columns);
        return Eigen::Map<const Matrix>(numbers.data(), rows, columns);
    };
    limit_ = file.number("limit_nm");
    gap_reach_ = file.number("gap_reach");
    heaviest_ = file.number("heaviest_kg");
    middle_ = file.list("middle", kSenses);
    spread_ = file.list("spread", kSenses);
    first_pulls_ = matrix("first_pulls", kWays, kParts);
    reach_ = file.list("reach", kWays);
    const int neurons = static_cast<int>(file.number("neurons"));
    layers_ = {
        {matrix("weights_1", neurons, kSenses), file.list("offsets_1", neurons)},
        {matrix("weights_2", neurons, neurons), file.list("offsets_2", neurons)},
        {matrix("weights_3", kWays * kParts, neurons), file.list("offsets_3", kWays * kParts)}};
}

std::vector<PlannedPush::Push> PullNet::choose(const ArmState& state, double extra_kg) const {
    Eigen::VectorXd felt(kSenses);
    felt << state.q(kShoulder), state.q(kElbowPitch), state.dq(kShoulder), state.dq(kElbowPitch),
        std::min(extra_kg, heaviest_);
    felt = (felt - middle_).cwiseQuotient(spread_);
    for (std::size_t i = 0; i + 1 < layers_.size(); ++i) {
        felt = (layers_[i].weights * felt + layers_[i].offsets).array().tanh().matrix().eval();
    }
    const Eigen::VectorXd answer = layers_.back().weights * felt + layers_.back().offsets;

    std::vector<PlannedPush::Push> out;
    for (int way = 0; way < kWays; ++way) {
        const auto part = answer.segment(way * kParts, kParts);
        const auto first = first_pulls_.row(way);
        out.push_back({first(kParts - 1) * std::exp(gap_reach_ * std::tanh(part(kParts - 1))),
                       first.head(kParts - 1).transpose() + reach_(way) * part.head(kParts - 1),
                       reach_(way)});
    }
    return out;
}

}  // namespace elbow
