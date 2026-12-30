#pragma once

#include "hakoniwa/robot_runtime/runtime/controller/controller.hpp"

#include <cstdint>
#include <optional>

namespace ev3 {

namespace rr = hakoniwa::robot_runtime::runtime;

inline constexpr char click_source[] = "ev3-clicks";
inline constexpr char cargo_controller[] = "ev3-cargo";
inline constexpr char ev3_state[] = "body/ev3";
inline constexpr char cargo_state[] = "body/cargo";
inline constexpr char cargo_body[] = "cargo";

struct Click {
    std::string frame;
    rr::Vector3State point;
};

class IClickReader {
public:
    virtual ~IClickReader() = default;
    virtual std::optional<Click> take(uint64_t time_usec) = 0;
    virtual void reset() noexcept = 0;
};

class ClickInput final : public rr::IControllerInput {
public:
    ClickInput(rr::ControllerInputMetadata metadata, Click click);
    const rr::ControllerInputMetadata& metadata() const noexcept override { return metadata_; }
    std::string_view type_name() const noexcept override { return "ev3/Click"; }
    const Click& click() const noexcept { return click_; }

private:
    rr::ControllerInputMetadata metadata_;
    Click click_;
};

class ClickSource final : public rr::ICommandSource {
public:
    explicit ClickSource(std::shared_ptr<IClickReader> reader);
    std::string_view id() const noexcept override { return click_source; }
    rr::CommandSourcePollResult poll(const rr::RuntimeStepContext& context) override;
    void reset() noexcept override;

private:
    std::shared_ptr<IClickReader> reader_;
    uint64_t sequence_ {};
};

class CargoController final : public rr::IController {
public:
    std::string_view id() const noexcept override { return cargo_controller; }
    std::string_view source_id() const noexcept override { return click_source; }
    bool accepts(const rr::IControllerInput& input) const noexcept override;
    rr::ControllerOutput update(std::shared_ptr<const rr::IControllerInput> input,
        const rr::RobotState& state, const rr::RuntimeStepContext& context) override;
    void reset(const rr::RobotState&) override { present_ = false; }

private:
    bool present_ {};
};

} // namespace ev3
