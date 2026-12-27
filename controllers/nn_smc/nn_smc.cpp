/**
 * nn_smc.cpp
 * What:  SMC plus a network that learns online what the equations miss, and one that was trained
 *        to choose the pull at the snap.
 * Core:  NnSmc::reach, NnSmc::rescue
 * Shell: none
 */
#include "controllers/nn_smc/nn_smc.hpp"

#include <random>
#include <utility>

namespace elbow {

namespace {
constexpr int kInputs = 8;

// torque that 1 kg at this point causes, for a wanted joint acceleration
Vec4 torque_per_kg(const Point& point, const Vec4& accel, double gravity) {
    const Vec3 felt = point.jacobian * accel + point.drift + Vec3(0.0, 0.0, gravity);
    return point.jacobian.transpose() * felt;
}

}  // namespace

NnSmc::NnSmc(std::shared_ptr<const ArmModel> model, const Params& params)
    : model_(std::move(model)),
      slope_(params.list("tunable.nn_smc.surface_slope", 4)),
      switch_(params.list("tunable.nn_smc.switch_gain", 4)),
      boundary_(params.number("tunable.nn_smc.boundary")),
      rescue_slope_(params.list("tunable.nn_smc.rescue_surface_slope", 2)),
      rescue_switch_(params.list("tunable.nn_smc.rescue_switch_gain", 2)),
      rescue_boundary_(params.number("tunable.nn_smc.rescue_boundary")),
      rescue_calm_(params.number("tunable.nn_smc.rescue_calm")),
      learning_rate_(params.number("tunable.nn_smc.learning_rate")),
      forget_rate_(params.number("tunable.nn_smc.forget_rate")),
      weigh_time_(params.number("tunable.nn_smc.weigh_time_s")),
      gravity_(params.number("fixed.arm.gravity_m_s2")),
      pull_(*model_, params, "tunable.nn_smc.pull", kPulls),
      settle_(params, "tunable.nn_smc.settle") {
    const int neurons = static_cast<int>(params.number("tunable.nn_smc.neurons"));
    // the same seed gives the same wiring, so every run can be repeated
    std::mt19937 random(static_cast<unsigned>(params.number("fixed.seeds.nn_smc")));
    std::normal_distribution<double> bell(0.0, 1.0);
    senses_ = Eigen::MatrixXd::NullaryExpr(neurons, kInputs, [&] { return bell(random); });
    offsets_ = Eigen::VectorXd::NullaryExpr(neurons, [&] { return bell(random); });
    lessons_ = Eigen::MatrixXd::Zero(neurons, 4);
}

Eigen::VectorXd NnSmc::feel(const ArmState& state) const {
    Eigen::Matrix<double, kInputs, 1> input;
    input << state.q, state.dq;
    return (senses_ * input + offsets_).array().tanh();
}

Vec4 NnSmc::network_torque(const ArmState& state) const {
    return lessons_.transpose() * feel(state);
}

Vec4 NnSmc::reach(const ArmState& state, const Target& target, double dt) {
    const Vec4 speed_error = target.dq - state.dq;
    const Vec4 surface = speed_error + slope_.cwiseProduct(angle_error(target.q, state.q));
    const Eigen::VectorXd feeling = feel(state);
    const Vec4 learned = lessons_.transpose() * feeling;
    // learn from what is left over, and slowly forget, so the lessons can't run away
    lessons_ += dt * (learning_rate_ * feeling * surface.transpose() - forget_rate_ * lessons_);

    const Vec4 smooth_sign = (surface / boundary_).array().tanh();
    const Vec4 accel =
        target.ddq + slope_.cwiseProduct(speed_error) + switch_.cwiseProduct(smooth_sign);
    // how much weight at the hand would explain what the network has learned?
    const Vec4 per_kg = torque_per_kg(model_->hand(state.q, state.dq), accel, gravity_);
    match_ += dt * (learned.dot(per_kg) - match_ / weigh_time_);
    size_ += dt * (per_kg.squaredNorm() - size_ / weigh_time_);
    return model_->inertia(state.q) * accel + model_->bias(state.q, state.dq) + learned;
}

double NnSmc::noticed_kg() const { return size_ > 0.0 ? match_ / size_ : 0.0; }

RescueTarget NnSmc::way_out(const ArmState& state, const RescueTarget& shared, double elapsed) {
    if (elapsed <= 0.0) {
        kg_ = noticed_kg();
        pull_.start_from(pull_net_.choose(state, kg_));
        pull_.plan(state, Vec2(0.0, kg_));
        base_ = state.q(kBase);
        settling_ = false;
    }
    if (pull_.length() <= 0.0) {
        return shared;
    }
    if (elapsed < pull_.length()) {
        const PlannedPush::Moment now = pull_.at(elapsed);
        RescueTarget out;
        out.q << base_, now.angle;
        out.dq << 0.0, now.speed;
        out.ddq << 0.0, now.accel;
        return out;
    }
    if (!settling_) {
        settling_ = true;
        settle_start_ = elapsed;
        settle_.start(state);
    }
    return settle_.at(elapsed - settle_start_);
}

Vec2 NnSmc::rescue(const ArmState& state, const RescueTarget& shared, double dt) {
    const RescueTarget target = way_out(state, shared, since_snap_);
    since_snap_ += dt;
    // the lessons were for the figure 8, but the weight is still there
    const Point hand = model_->hand(state.q, state.dq);
    const Mat4 inertia = model_->inertia(state.q) + kg_ * hand.jacobian.transpose() * hand.jacobian;
    const Vec4 bias =
        model_->bias(state.q, state.dq) + kg_ * torque_per_kg(hand, Vec4::Zero(), gravity_);

    const Vec2 speed_error = target.dq - state.dq.head<2>();
    const Vec2 surface = speed_error +
                         rescue_slope_.cwiseProduct(angle_error(target.q, state.q.head<2>())) +
                         target.calm * rescue_calm_ * calming_push(inertia, state.dq.tail<2>());
    const Vec2 smooth_sign = (surface / rescue_boundary_).array().tanh();
    const Vec2 accel = target.ddq + rescue_slope_.cwiseProduct(speed_error) +
                       rescue_switch_.cwiseProduct(smooth_sign);
    return loose_elbow_torque(inertia, bias, accel);
}

}  // namespace elbow
