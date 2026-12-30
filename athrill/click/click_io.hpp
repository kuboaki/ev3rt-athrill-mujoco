#pragma once

#include "cargo.hpp"
#include "click_wire.hpp"

#include <filesystem>
#include <fstream>
#include <mutex>

namespace ev3 {

class ClickMailbox : public IClickReader {
public:
    void start_recording(const std::filesystem::path& record);
    void receive(std::span<const std::byte> bytes);
    std::optional<Click> take(uint64_t time) override;
    void reset() noexcept override;

private:
    std::ofstream record_;
    std::mutex mutex_;
    std::array<std::byte, click_size> latest_ {};
    size_t size_ {};
    bool pending_ {};
};

std::shared_ptr<IClickReader> open_clicks(const std::filesystem::path& json);

} // namespace ev3
