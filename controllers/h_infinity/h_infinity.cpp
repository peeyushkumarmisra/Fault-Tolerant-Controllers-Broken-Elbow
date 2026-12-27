/**
 * h_infinity.cpp
 * What:  H-infinity: like LQR, but planned for the worst push instead of no push. After the snap
 *        it pulls link 2 back along a plan, and holds the arm on it against the worst push.
 * Core:  HInfinity::reach, HInfinity::rescue
 * Shell: none
 */
#include "controllers/h_infinity/h_infinity.hpp"

#include <Eigen/Eigenvalues>
#include <stdexcept>
#include <utility>

#include "arena/figure8.hpp"
#include "controllers/shared/riccati.hpp"

namespace elbow {

namespace {

constexpr int kStates = 8;

Eigen::MatrixXd costs(const Params& params, const std::string& angle, const std::string& speed) {
    Eigen::VectorXd all(kStates);
    all << params.list(angle, 4), params.list(speed, 4);
    return all.asDiagonal();
}

Eigen::Matrix<double, kStates, 1> offset(const Vec4& angles, const Vec4& speeds) {
    Eigen::Matrix<double, kStates, 1> out;
    out << angles, speeds;
    return out;
}

void check_gamma(const Eigen::MatrixXd& p) {
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(p);
    // CONTRACT
    if (eigen.eigenvalues().minCoeff() < 0.0) {
        throw std::runtime_error("H-infinity: gamma is too small, no controller can promise that");
    }
}

}  // namespace

HInfinity::HInfinity(std::shared_ptr<const ArmModel> model, const Params& params)
    : model_(std::move(model)),
      pull_(*model_, params, "tunable.h_infinity.pull",
            params.number("tunable.h_infinity.push_size") /
                params.number("tunable.h_infinity.pull.gamma")),
      spare_(params, "tunable.h_infinity.spare_path"),
      settle_(params, "tunable.h_infinity.settle") {
    const double friction = params.number("fixed.control.model_friction_nms");
    const std::string mine = "tunable.h_infinity.";

    // figure 8: a straight-line model around the spot where the 8 crosses itself
    const Vec4 pose = Figure8(params).pose(params.number("fixed.snap.crossing_turn"));
    const LinearArm arm = model_->linearise(pose, friction);
    const Eigen::MatrixXd cheap = params.list(mine + "torque_cost", 4).cwiseInverse().asDiagonal();
    const Eigen::MatrixXd motors = arm.b * cheap * arm.b.transpose();
    // pushes can hit every joint; gamma sets how much worse than us they may be
    const double size = params.number(mine + "push_size");
    const double strength = size / params.number(mine + "gamma");
    const Eigen::MatrixXd pushes = strength * strength * arm.b * arm.b.transpose();
    const Eigen::MatrixXd p = solve_riccati(
        arm.a, motors - pushes, costs(params, mine + "angle_cost", mine + "speed_cost"));
    check_gamma(p);
    gain_ = cheap * arm.b.transpose() * p;
    hold_ = model_->bias(pose, Vec4::Zero());

    // rescue: shoulder up, dead link hanging straight down, only two motors left
    rescue_pose_ = Vec4::Zero();
    rescue_pose_(kShoulder) = settle_.target_shoulder();
    rescue_pose_(kElbowPitch) = -M_PI / 2.0 - settle_.target_shoulder();
    const LinearArm hanging = model_->linearise(rescue_pose_, friction);
    const Eigen::MatrixXd alive = hanging.b.leftCols<2>();
    const Eigen::MatrixXd rescue_cheap =
        params.list(mine + "rescue_torque_cost", 2).cwiseInverse().asDiagonal();
    const Eigen::MatrixXd rescue_motors = alive * rescue_cheap * alive.transpose();
    const double rescue_strength = size / params.number(mine + "rescue_gamma");
    const Eigen::MatrixXd rescue_pushes =
        rescue_strength * rescue_strength * hanging.b * hanging.b.transpose();
    const Eigen::MatrixXd rescue_p =
        solve_riccati(hanging.a, rescue_motors - rescue_pushes,
                      costs(params, mine + "rescue_angle_cost", mine + "rescue_speed_cost"));
    check_gamma(rescue_p);
    rescue_gain_ = rescue_cheap * alive.transpose() * rescue_p;
    rescue_hold_ = model_->bias(rescue_pose_, Vec4::Zero()).head<2>();
}

Vec4 HInfinity::reach(const ArmState& state, const Target& target, double /*dt*/) {
    const Vec4 error = angle_error(target.q, state.q);
    return hold_ + gain_ * offset(error, target.dq - state.dq);
}

Vec2 HInfinity::swing_up(const ArmState& state, double elapsed) {
    RescuePath& path = pull_.length() > 0.0 ? settle_ : spare_;
    if (!swinging_) {
        swinging_ = true;
        swing_start_ = elapsed;
        path.start(state);
    }
    const RescueTarget target = path.at(elapsed - swing_start_);
    Vec4 wanted = rescue_pose_;
    wanted.head<2>() << base_, target.q(kShoulder);
    Vec4 wanted_speed = Vec4::Zero();
    wanted_speed.head<2>() = target.dq;
    // the dead link's swing is already in the gains, so no separate calming term
    return rescue_hold_ +
           rescue_gain_ * offset(angle_error(wanted, state.q), wanted_speed - state.dq);
}

Vec2 HInfinity::rescue(const ArmState& state, const RescueTarget& /*target*/, double dt) {
    if (since_snap_ <= 0.0) {
        pull_.plan(state);
        base_ = state.q(kBase);
    }
    const double elapsed = since_snap_;
    since_snap_ += dt;
    if (elapsed >= pull_.length()) {
        return swing_up(state, elapsed);
    }
    const PlannedPull::Moment now = pull_.at(elapsed);
    Vec4 behind;
    behind << angle_error(now.state.head<2>(), state.q.segment<2>(kShoulder)),
        now.state.tail<2>() - state.dq.segment<2>(kShoulder);
    // the base only holds still, with the same gains as after the pull
    Eigen::Matrix<double, kStates, 1> base = Eigen::Matrix<double, kStates, 1>::Zero();
    base(kBase) = base_ - state.q(kBase);
    base(4 + kBase) = -state.dq(kBase);
    return {rescue_gain_.row(kBase).dot(base), now.torque + now.gain.dot(behind)};
}

}  // namespace elbow
