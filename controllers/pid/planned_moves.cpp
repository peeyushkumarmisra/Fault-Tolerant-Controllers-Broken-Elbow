/**
 * planned_moves.cpp
 * What:  Plans the shoulder angle that PID should ask for after the snap.
 * Core:  PlannedMoves::plan
 * Shell: none
 */
#include "controllers/pid/planned_moves.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

namespace elbow {

namespace {
constexpr int kKnots = 9;  // speeds per move
const std::string kMine = "tunable.pid.moves.";
}  // namespace

PlannedMoves::PlannedMoves(const ArmModel& model, const Params& params)
    : arm_(model, params.number("fixed.arm.link1_length_m"),
           params.number("fixed.arm.link2_length_m")),
      kp_(params.list("tunable.pid.rescue_kp", 2)(kShoulder)),
      ki_(params.list("tunable.pid.rescue_ki", 2)(kShoulder)),
      kd_(params.list("tunable.pid.rescue_kd", 2)(kShoulder)),
      built_up_limit_(params.number("tunable.pid.integral_limit_nm")),
      limit_(params.number("fixed.arm.max_torque_nm")),
      highest_(params.number("fixed.arm.shoulder_max_rad") - params.number(kMine + "room_rad")),
      dip_(params.number(kMine + "dip_rad")),
      step_(params.number(kMine + "step_s")),
      rounds_(static_cast<int>(params.number(kMine + "rounds"))),
      tries_(static_cast<int>(params.number(kMine + "tries"))),
      kept_(static_cast<int>(params.number(kMine + "kept"))),
      first_spread_(params.number(kMine + "first_spread_rad_s")),
      last_spread_(params.number(kMine + "last_spread_rad_s")),
      unfinished_cost_(params.number(kMine + "unfinished_cost")),
      outside_cost_(params.number(kMine + "outside_cost")) {
    for (const std::string name : {"short", "medium", "long"}) {
        guesses_.push_back({params.number(kMine + name + ".gap_s"),
                            params.list(kMine + name + ".speeds_rad_s", kKnots)});
        // CONTRACT
        if (guesses_.back().gap <= 0.0) {
            throw std::invalid_argument(kMine + name + ".gap_s must be above 0");
        }
    }
    // CONTRACT
    if (rounds_ < 1 || kept_ < 1 || tries_ < kept_ || step_ <= 0.0) {
        throw std::invalid_argument("tunable.pid.moves has a setting that is too small");
    }
}

PlannedMoves::Wish PlannedMoves::wish(const Moves& moves, double elapsed) const {
    const int before = std::clamp(static_cast<int>(elapsed / moves.gap), 0, kKnots - 2);
    double angle = start_angle_;
    for (int i = 0; i < before; ++i) {
        angle += moves.gap * (moves.speeds(i) + moves.speeds(i + 1)) / 2.0;
    }
    // past the last speed it keeps that speed
    const double inside = std::min(elapsed - before * moves.gap, moves.gap);
    const double past = elapsed - before * moves.gap - inside;
    const double from = moves.speeds(before);
    const double speed = from + inside / moves.gap * (moves.speeds(before + 1) - from);
    return {angle + inside * (from + speed) / 2.0 + past * speed, speed};
}

PlannedMoves::Try PlannedMoves::fly(const Start& start, const Moves& moves, double give_up) const {
    FlatArm::State now = start.state;
    double built_up = start.built_up;
    const Vec2 old_hand = arm_.hand(now);
    const double link2_angle = now.shoulder + now.elbow;
    const Vec2 along = -Vec2(std::cos(link2_angle), std::sin(link2_angle));
    const double lowest = now.shoulder - dip_;
    double stray = 0.0, slid = 0.0, outside = 0.0;
    const int steps = static_cast<int>(std::lround((kKnots - 1) * moves.gap / step_));
    int done = 0;
    while (done < steps && slid < arm_.link2) {
        // the same PID as in Pid::rescue
        const Wish want = wish(moves, done * step_);
        const double error = want.angle - now.shoulder;
        built_up = std::clamp(built_up + ki_ * error * step_, -built_up_limit_, built_up_limit_);
        const double torque = kp_ * error + built_up + kd_ * (want.speed - now.shoulder_speed);
        arm_.step(now, std::clamp(torque, -limit_, limit_), step_);
        ++done;

        const Vec2 away = arm_.hand(now) - old_hand;
        slid = away.dot(along);
        stray = std::max(stray, (away - std::max(slid, 0.0) * along).norm());
        outside = std::max({outside, now.shoulder - highest_, lowest - now.shoulder});
        if (stray > give_up) break;
    }
    const double left = std::max(arm_.link2 - slid, 0.0);
    const bool fine = left <= 0.0 && outside <= 0.0;
    return {stray + unfinished_cost_ * left + outside_cost_ * outside, fine ? done * step_ : 0.0};
}

PlannedMoves::Try PlannedMoves::improve(const Start& start, Moves& moves,
                                        std::mt19937& random) const {
    // strays far above the best one so far are not worth flying to the end
    constexpr double kHopeless = 1.5;
    std::normal_distribution<double> bell;
    // cross-entropy search: try moves around the average, then average the best ones
    Try best = fly(start, moves, std::numeric_limits<double>::infinity());
    Eigen::VectorXd middle = moves.speeds;
    Eigen::VectorXd spread = Eigen::VectorXd::Constant(kKnots, first_spread_);
    std::vector<std::pair<double, Eigen::VectorXd>> tries(tries_);
    Moves next = moves;
    for (int round = 0; round < rounds_; ++round) {
        for (auto& [cost, speeds] : tries) {
            speeds = middle + spread.cwiseProduct(Eigen::VectorXd::NullaryExpr(
                                  kKnots, [&] { return bell(random); }));
            next.speeds = speeds;
            const Try result = fly(start, next, kHopeless * best.cost);
            cost = result.cost;
            if (cost < best.cost) {
                best = result;
                moves.speeds = speeds;
            }
        }
        std::partial_sort(tries.begin(), tries.begin() + kept_, tries.end(),
                          [](const auto& a, const auto& b) { return a.first < b.first; });
        middle.setZero();
        for (int i = 0; i < kept_; ++i) middle += tries[i].second / kept_;
        spread.setZero();
        for (int i = 0; i < kept_; ++i) spread += (tries[i].second - middle).cwiseAbs2() / kept_;
        spread = spread.cwiseSqrt().cwiseMax(last_spread_);
    }
    return best;
}

bool PlannedMoves::plan(const ArmState& state, double built_up) {
    const Start start{
        {state.q(kShoulder), state.q(kElbowPitch), state.dq(kShoulder), state.dq(kElbowPitch)},
        built_up};
    start_angle_ = start.state.shoulder;
    length_ = stray_ = 0.0;
    std::vector<std::pair<double, Moves>> guesses;
    for (const Moves& guess : guesses_) {
        guesses.emplace_back(fly(start, guess, std::numeric_limits<double>::infinity()).cost,
                             guess);
    }
    std::sort(guesses.begin(), guesses.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    // the best guess usually works out; the others are only for when it doesn't
    std::mt19937 random;
    for (auto& [cost, moves] : guesses) {
        const Try result = improve(start, moves, random);
        if (result.length > 0.0) {
            best_ = moves;
            length_ = result.length;
            stray_ = result.cost;
            return true;
        }
    }
    return false;
}

PlannedMoves::Wish PlannedMoves::at(double elapsed) const {
    // CONTRACT
    if (length_ <= 0.0) {
        throw std::logic_error("there is no move planned");
    }
    return wish(best_, elapsed);
}

}  // namespace elbow
