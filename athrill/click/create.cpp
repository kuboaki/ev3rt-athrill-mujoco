#include "hakoniwa/robot_runtime/adapters/endpoint/state_publishers.hpp"
#include "hakoniwa/robot_runtime/embedded/runtime_parts.hpp"
#include "hakoniwa/robot_runtime/embedded/sensor_implementation.hpp"
#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"
#include "physics/offscreen_image_renderer.hpp"

#include "click_io.hpp"

#include <nlohmann/json.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);

namespace embedded = hakoniwa::robot_runtime::embedded;
namespace sa = hakoniwa::sensor_adapter;

namespace {

void register_sensors(const char* manifest_path)
{
    namespace fs = std::filesystem;
    const auto path = fs::absolute(manifest_path).lexically_normal();
    std::ifstream file(path);
    if (!file) {
        throw std::invalid_argument("cannot open " + path.string());
    }
    std::set<fs::path> configs;
    try {
        const auto manifest = nlohmann::json::parse(file);
        for (const auto& component : manifest.at("components")) {
            if (component.value("kind", "") == "sensor" && component.value("type", "") == "sensor_instances") {
                const auto config = (path.parent_path() / component.at("config").get<std::string>()).lexically_normal();
                configs.insert(config.parent_path() / "sensor-libraries.json");
            }
        }
    } catch (const nlohmann::json::exception& error) {
        throw std::invalid_argument(path.string() + ": " + error.what());
    }
    if (configs.empty()) {
        return;
    }

    sa::host::ImplementationLoader loader;
    std::string error;
    if (!loader.add_linked({HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)()}, error)) {
        throw std::invalid_argument(error);
    }
    for (const auto& config : configs) {
        if (!loader.add_config(config.string(), error)) {
            throw std::invalid_argument(error);
        }
    }
    std::vector<sa::host::LoadedImplementation> implementations;
    if (!loader.load_all(implementations, error)) {
        throw std::invalid_argument(error);
    }

    static std::set<const sa::SensorAdapterImplementation*> registered;
    for (const auto& implementation : implementations) {
        const auto* table = implementation.adapters;
        if (registered.contains(table)) {
            continue;
        }
        if (embedded::register_sensor_implementation(table) != HAKO_ROBOT_RUNTIME_OK) {
            throw std::invalid_argument(hako_robot_runtime_last_error());
        }
        registered.insert(table);
    }
}

} // namespace

int32_t hako_robot_runtime_create(const char* manifest_path, HakoRobotRuntime** out)
{
    if (!out || !manifest_path || !*manifest_path) {
        return embedded::create(manifest_path, {}, out);
    }
    *out = nullptr;
    try {
        static std::mutex creation_mutex;
        const std::lock_guard lock(creation_mutex);
        register_sensors(manifest_path);
        embedded::RuntimeParts parts;
        parts.image_renderer = hako::robots::physics::create_offscreen_renderer;
        // The manifest binds the cargo freejoint even when clicks are disabled.
        if (const char* clicks = std::getenv("EV3_CLICKS"); clicks && *clicks) {
            parts.sources.push_back(std::make_shared<ev3::ClickSource>(ev3::open_clicks(clicks)));
            parts.controllers.push_back(std::make_shared<ev3::CargoController>());
        }
        if (const char* send = std::getenv("EV3_SEND"); send && *send) {
            parts.publishers = hakoniwa::robot_runtime::adapters::hakoniwa::load_state_publishers(send);
        }
        return embedded::create(manifest_path, std::move(parts), out);
    } catch (const std::invalid_argument& error) {
        return embedded::creation_error(HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, error.what());
    } catch (const std::exception& error) {
        return embedded::creation_error(HAKO_ROBOT_RUNTIME_ERROR, error.what());
    } catch (...) {
        return embedded::creation_error(HAKO_ROBOT_RUNTIME_ERROR, "unexpected Robot Runtime error");
    }
}
