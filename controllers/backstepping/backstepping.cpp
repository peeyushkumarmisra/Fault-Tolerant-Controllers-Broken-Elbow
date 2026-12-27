/**
 * backstepping.cpp
 * What:  Backstepping: angle error picks a speed, speed error picks a torque. At the snap it
 *        plans which speeds to pick.
 * Core:  Backstepping::reach, Backstepping::rescue
 * Shell: none
 */
#include "controllers/backstepping/backstepping.hpp"

#include <utility>

namespace elbow {

Backstepping::Backstepping(std::shared_ptr<const ArmModel> model, const Params& params)
    : model_(std::move(model)),
      angle_gain_(params.list("tunable.backstepping.angle_gain", 4)),
      speed_gain_(params.list("tunable.backstepping.speed_gain", 4)),
      rescue_angle_gain_(params.list("tunable.backstepping.rescue_angle_gain", 2)),
      rescue_speed_gain_(params.list("tunable.backstepping.rescue_speed_gain", 2)),
      rescue_calm_(params.number("tunable.backstepping.rescue_calm")),
      push_(*model_, params, "tunable.backstepping.push"),
      settle_(params, "tunable.backstepping.settle") {}

Vec4 Backstepping::reach(const ArmState& state, const Target& target, double /*dt*/) {
    // stage 1: pretend we can pick the speed; choose one that shrinks the angle error
    const Vec4 error = angle_error(target.q, state.q);
    const Vec4 chosen_speed = target.dq + angle_gain_.cwiseProduct(error);
    const Vec4 chosen_accel = target.ddq + angle_gain_.cwiseProduct(target.dq - state.dq);
    // stage 2: choose the torque that makes the real speed follow the chosen one
    const Vec4 speed_gap = chosen_speed - state.dq;
    return model_->inertia(state.q) * chosen_accel +
           model_->coriolis(state.q, state.dq) * chosen_speed +
           model_->bias(state.q, Vec4::Zero()) + error + speed_gain_.cwiseProduct(speed_gap);
}

RescueTarget Backstepping::way_out(const ArmState& state, const RescueTarget& shared,
                                   double elapsed) {
    if (elapsed <= 0.0) {
        push_.plan(state);
        base_ = state.q(kBase);
        settling_ = false;
    }
    if (push_.length() <= 0.0) {
        return shared;
    }
    if (elapsed < push_.length()) {
        const PlannedPush::Moment now = push_.at(elapsed);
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

Vec2 Backstepping::rescue(const ArmState& state, const RescueTarget& shared, double dt) {
    const RescueTarget target = way_out(state, shared, since_snap_);
    since_snap_ += dt;
    const Mat4 inertia = model_->inertia(state.q);
    const Vec2 error = angle_error(target.q, state.q.head<2>());
    // stage 1, now with a second wish: move so that the dead link loses its swing
    const Vec2 chosen_speed =
        target.dq + rescue_angle_gain_.cwiseProduct(error) +
        target.calm * rescue_calm_ * calming_push(inertia, state.dq.tail<2>());
    const Vec2 chosen_accel =
        target.ddq + rescue_angle_gain_.cwiseProduct(target.dq - state.dq.head<2>());
    // stage 2
    const Vec2 speed_gap = chosen_speed - state.dq.head<2>();
    return loose_elbow_torque(inertia, model_->bias(state.q, state.dq), chosen_accel) + error +
           rescue_speed_gain_.cwiseProduct(speed_gap);
}

}  // namespace elbow
