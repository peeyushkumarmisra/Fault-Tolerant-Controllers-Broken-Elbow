/**
 * planned_push.cpp
 * What:  Plans which shoulder acceleration to ask for after the snap.
 * Core:  PlannedPush::plan
 * Shell: none
 */
#include "controllers/computed_torque/planned_push.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace elbow {

namespace {
constexpr int kKnots = 8;  // accelerations per push
}  // namespace

PlannedPush::PlannedPush(const ArmModel& model, const Params& params, const std::string& place,
                         const std::vector<std::string>& first_pushes)
    : bare_(model, params.number("fixed.arm.link1_length_m"),
            params.number("fixed.arm.link2_length_m")),
      gravity_(params.number("fixed.arm.gravity_m_s2")),
      arm_(bare_),
      limit_(params.number("fixed.arm.max_torque_nm")),
      highest_(params.number("fixed.arm.shoulder_max_rad") - params.number(place + ".room_rad")),
      dip_(params.number(place + ".dip_rad")),
      step_(params.number(place + ".step_s")),
      rounds_(static_cast<int>(params.number(place + ".rounds"))),
      tries_(static_cast<int>(params.number(place + ".tries"))),
      kept_(static_cast<int>(params.number(place + ".kept"))),
      last_spread_(params.number(place + ".last_spread")),
      unfinished_cost_(params.number(place + ".unfinished_cost")),
      outside_cost_(params.number(place + ".outside_cost")) {
    for (const std::string& name : first_pushes) {
        guesses_.push_back({params.number(place + "." + name + ".gap_s"),
                            params.list(place + "." + name + ".accels_rad_s2", kKnots),
                            params.number(place + "." + name + ".first_spread_rad_s2")});
        // CONTRACT
        if (guesses_.back().gap <= 0.0) {
            throw std::invalid_argument(place + "." + name + ".gap_s must be above 0");
        }
    }
    // CONTRACT
    if (rounds_ < 0 || kept_ < 1 || tries_ < kept_ || step_ <= 0.0) {
        throw std::invalid_argument(place + " has a setting that is too small");
    }
}

PlannedPush::Try PlannedPush::fly(FlatArm::State now, const Push& push, double give_up,
                                  std::vector<Moment>* moments) const {
    const Vec2 old_hand = arm_.hand(now);
    const double link2_angle = now.shoulder + now.elbow;
    const Vec2 along = -Vec2(std::cos(link2_angle), std::sin(link2_angle));
    const double lowest = now.shoulder - dip_;
    double stray = 0.0, slid = 0.0, outside = 0.0;
    const int steps = static_cast<int>(std::lround((kKnots - 1) * push.gap / step_));
    for (int i = 0; i < steps && slid < arm_.link2 && stray <= give_up; ++i) {
        const double place = i * step_ / push.gap;
        const int before = std::min(static_cast<int>(place), kKnots - 2);
        const double from = push.accels(before);
        const double wanted = from + (place - before) * (push.accels(before + 1) - from);
        // computed torque on the flat arm: the torque that gives exactly this acceleration
        const Vec2 idle = arm_.accelerate(now, 0.0);
        const Vec2 per_nm = arm_.accelerate(now, 1.0) - idle;
        const double torque = std::clamp((wanted - idle(0)) / per_nm(0), -limit_, limit_);
        const Vec2 accel = idle + torque * per_nm;
        if (moments) {
            moments->push_back({now.shoulder, now.shoulder_speed, accel(0)});
        }
        now.shoulder_speed += step_ * accel(0);
        now.elbow_speed += step_ * accel(1);
        now.shoulder += step_ * now.shoulder_speed;
        now.elbow += step_ * now.elbow_speed;
        const Vec2 away = arm_.hand(now) - old_hand;
        slid = away.dot(along);
        stray = std::max(stray, (away - std::max(slid, 0.0) * along).norm());
        outside = std::max({outside, now.shoulder - highest_, lowest - now.shoulder});
    }
    const double left = std::max(arm_.link2 - slid, 0.0);
    return {stray + unfinished_cost_ * left + outside_cost_ * outside,
            left <= 0.0 && outside <= 0.0};
}

PlannedPush::Try PlannedPush::improve(const FlatArm::State& start, Push& push,
                                      std::mt19937& random) const {
    // strays far above the best one so far are not worth flying to the end
    constexpr double kHopeless = 1.5;
    std::normal_distribution<double> bell;
    // cross-entropy search: try pushes around the average, then average the best ones
    Try best = fly(start, push, std::numeric_limits<double>::infinity());
    Eigen::VectorXd middle = push.accels;
    Eigen::VectorXd spread = Eigen::VectorXd::Constant(kKnots, push.first_spread);
    std::vector<std::pair<double, Eigen::VectorXd>> tries(tries_);
    Push next = push;
    for (int round = 0; round < rounds_; ++round) {
        for (auto& [cost, accels] : tries) {
            accels = middle + spread.cwiseProduct(Eigen::VectorXd::NullaryExpr(
                                  kKnots, [&] { return bell(random); }));
            next.accels = accels;
            const Try result = fly(start, next, kHopeless * best.cost);
            cost = result.cost;
            if (cost < best.cost) {
                best = result;
                push.accels = accels;
            }
        }
        std::partial_sort(tries.begin(), tries.begin() + kept_, tries.end(),
                          [](const auto& a, const auto& b) { return a.first < b.first; });
        middle.setZero();
        for (int i = 0; i < kept_; ++i) middle += tries[i].second / kept_;
        spread.setZero();
        for (int i = 0; i < kept_; ++i) spread += (tries[i].second - middle).cwiseAbs2() / kept_;
        spread = spread.cwiseSqrt().cwiseMax(last_spread_ * push.first_spread);
    }
    return best;
}

bool PlannedPush::plan(const ArmState& state, const Vec2& extra_kg) {
    arm_ = bare_;
    arm_.add_weight(extra_kg, gravity_);
    const FlatArm::State start{state.q(kShoulder), state.q(kElbowPitch), state.dq(kShoulder),
                               state.dq(kElbowPitch)};
    constexpr double kNever = std::numeric_limits<double>::infinity();
    moments_.clear();
    stray_ = 0.0;
    std::vector<std::pair<double, Push>> guesses;
    for (const Push& guess : guesses_) {
        guesses.emplace_back(fly(start, guess, kNever).cost, guess);
    }
    std::sort(guesses.begin(), guesses.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    // the best guess usually works out; the others are only for when it doesn't
    std::mt19937 random;
    for (auto& [cost, push] : guesses) {
        const Try result = improve(start, push, random);
        if (result.fine) {
            stray_ = result.cost;
            fly(start, push, kNever, &moments_);
            return true;
        }
    }
    return false;
}

PlannedPush::Moment PlannedPush::at(double elapsed) const {
    // CONTRACT
    if (moments_.empty()) {
        throw std::logic_error("there is no push planned");
    }
    const double place = std::clamp(elapsed / step_, 0.0, moments_.size() - 1.0);
    const auto before = static_cast<std::size_t>(place);
    const auto after = std::min(before + 1, moments_.size() - 1);
    const double share = place - before;
    const Moment &a = moments_[before], &b = moments_[after];
    // the torque is held for a whole step, so the acceleration is too
    return {a.angle + share * (b.angle - a.angle), a.speed + share * (b.speed - a.speed), a.accel};
}

}  // namespace elbow
