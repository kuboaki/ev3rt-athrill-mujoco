#include "cargo.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace ev3 {

ClickInput::ClickInput(rr::ControllerInputMetadata metadata, Click click)
    : metadata_(std::move(metadata)), click_(std::move(click))
{
}

ClickSource::ClickSource(std::shared_ptr<IClickReader> reader)
    : reader_(std::move(reader))
{
    if (!reader_) {
        throw std::invalid_argument("EV3 clicks require a reader");
    }
}

rr::CommandSourcePollResult ClickSource::poll(const rr::RuntimeStepContext& context)
{
    const auto time = context.simulation_time_usec;
    auto click = reader_->take(time);
    if (!click) {
        return {nullptr, {click_source, rr::ComponentState::WaitingForInput, {}}};
    }
    constexpr auto last = std::numeric_limits<uint64_t>::max();
    if (sequence_ == last) {
        return {nullptr, {click_source, rr::ComponentState::Error, "Click sequence exhausted"}};
    }
    const auto expiry = time + std::min(context.delta_time_usec, last - time);
    rr::ControllerInputMetadata metadata {click_source, ++sequence_, time, expiry};
    return {std::make_shared<ClickInput>(std::move(metadata), std::move(*click)),
        {click_source, rr::ComponentState::Ready, {}}};
}

void ClickSource::reset() noexcept
{
    sequence_ = 0;
    reader_->reset();
}

namespace {

const rr::BodyState& body(const rr::RobotState& state, std::string_view id)
{
    const auto it = std::ranges::find(state.bodies, id, &rr::BodyState::body_id);
    if (it == state.bodies.end()) {
        throw std::invalid_argument("Missing state " + std::string(id));
    }
    return *it;
}

rr::EulerState angles(const mjtNum q[4])
{
    mjtNum r[9];
    mju_quat2Mat(r, q);
    const double horizontal = std::hypot(r[0], r[3]);
    const double pitch = std::atan2(-r[6], horizontal);
    if (horizontal < 1e-12) {
        return {0, pitch, std::atan2(-r[1], r[4])};
    }
    return {std::atan2(r[7], r[8]), pitch, std::atan2(r[3], r[0])};
}

void place(rr::BodyMotionOperation& motion, const rr::BodyState& robot, const Click& click)
{
    const auto& o = robot.orientation;
    const mjtNum q[] {o.w, o.x, o.y, o.z};
    mjtNum inverse[4];
    mju_negQuat(inverse, q);
    const auto& p = robot.position;
    const auto& point = click.point;
    mjtNum local[] {point.x, point.y, point.z};
    if (click.frame == "world") {
        const mjtNum offset[] {point.x - p.x, point.y - p.y, point.z - p.z};
        mju_rotVecQuat(local, offset, inverse);
    }

    constexpr mjtNum tray[] {-0.0507, 0.068, 0.166};
    if (local[2] <= 0.10 || std::hypot(local[0] - tray[0], local[1] - tray[1]) > 0.060) {
        motion.position = point;
        if (click.frame == "ev3") {
            mjtNum offset[3];
            mju_rotVecQuat(offset, local, q);
            motion.position = {p.x + offset[0], p.y + offset[1], p.z + offset[2]};
        }
        motion.position.z += 0.05;
        return;
    }

    mjtNum r[3];
    mju_rotVecQuat(r, tray, q);
    motion.position = {p.x + r[0], p.y + r[1], p.z + r[2]};
    const mjtNum tilt[] {0, 10 * std::numbers::pi / 180, 0};
    mjtNum rotation[4];
    mjtNum cargo[4];
    mju_euler2Quat(rotation, tilt, "xyz");
    mju_mulQuat(cargo, q, rotation);
    motion.orientation = angles(cargo);

    // The tray moves with the robot, including the velocity from its rotation.
    const auto& w = robot.angular_velocity;
    const auto& v = robot.linear_velocity;
    const mjtNum omega[] {w.x, w.y, w.z};
    mjtNum tangent[3];
    mju_cross(tangent, omega, r);
    motion.linear_velocity = {v.x + tangent[0], v.y + tangent[1], v.z + tangent[2]};
    // Free joints take angular velocity in the cargo frame.
    mju_negQuat(inverse, cargo);
    mjtNum spin[3];
    mju_rotVecQuat(spin, omega, inverse);
    motion.angular_velocity = {spin[0], spin[1], spin[2]};
}

} // namespace

bool CargoController::accepts(const rr::IControllerInput& input) const noexcept
{
    return dynamic_cast<const ClickInput*>(&input) != nullptr;
}

rr::ControllerOutput CargoController::update(std::shared_ptr<const rr::IControllerInput> input,
    const rr::RobotState& state, const rr::RuntimeStepContext& context)
{
    const auto& robot = body(state, ev3_state);
    body(state, cargo_state);
    const auto* event = dynamic_cast<const ClickInput*>(input.get());
    if (event && event->click().frame == cargo_body) {
        present_ = false;
    }
    rr::ControllerOutput output;
    output.controller_id = cargo_controller;
    output.status.component_id = cargo_controller;
    if (present_) {
        return output;
    }

    auto& motion = output.operations.body_motions.emplace_back();
    motion.body = cargo_body;
    motion.created_at_usec = context.simulation_time_usec;
    if (event && event->click().frame != cargo_body) {
        place(motion, robot, event->click());
        present_ = true;
    } else {
        motion.position = {100, 100, 50};
    }
    return output;
}

} // namespace ev3
