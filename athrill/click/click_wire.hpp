#pragma once

#include "hakoniwa/pdu/endpoint.hpp"
#include "geometry_msgs/pdu_cpptype_conv_PointStamped.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace ev3 {

namespace pdu = hakoniwa::pdu;

constexpr size_t click_size = HAKO_PDU_META_DATA_SIZE()
    + HAKO_ALIGN_SIZE(sizeof(Hako_PointStamped), HAKO_ALIGNMENT_SIZE);

class ClickChannel {
public:
    ClickChannel(const std::filesystem::path& path, HakoPduEndpointDirectionType direction)
        : endpoint("ev3-clicks", direction), path_(path.string())
    {
        // Endpoint takes its transport direction from the comm file.
        using Json = nlohmann::json;
        const auto config = Json::parse(std::ifstream(path));
        if (config.contains("comm")) {
            const auto comm_path = path.parent_path() / config.at("comm").get<std::string>();
            const auto comm = Json::parse(std::ifstream(comm_path));
            const char* expected = direction == HAKO_PDU_ENDPOINT_DIRECTION_IN ? "in" : "out";
            if (comm.value("direction", "") != expected) {
                throw std::invalid_argument(comm_path.string() + ": expected direction " + expected);
            }
        }
        if (direction == HAKO_PDU_ENDPOINT_DIRECTION_IN) {
            const auto cache_path = path.parent_path() / config.at("cache").get<std::string>();
            pdu::CacheConfig cache;
            if (pdu::load_cache_config(cache_path.string(), cache) != HAKO_PDU_ERR_OK
                || cache.mode != pdu::CacheMode::Latest || !config.value("recv_cache_write", true)) {
                throw std::invalid_argument(path_ + ": receiver requires a latest cache");
            }
        }
        if (endpoint.open(path_) != HAKO_PDU_ERR_OK) {
            throw std::invalid_argument(path_ + ": cannot open click endpoint");
        }
        const auto definition = endpoint.get_pdu_definition();
        pdu::PduDef def;
        if (!definition || !definition->resolve("ev3", "click", def)
            || def.type != "geometry_msgs/PointStamped" || def.pdu_size < click_size) {
            endpoint.close();
            throw std::invalid_argument(path_ + ": invalid ev3/click channel");
        }
        key = {"ev3", def.channel_id};
    }

    ~ClickChannel()
    {
        endpoint.stop();
        endpoint.close();
    }

    void start()
    {
        if (endpoint.start() != HAKO_PDU_ERR_OK) {
            throw std::invalid_argument(path_ + ": cannot start click endpoint");
        }
    }

    bool send(HakoCpp_PointStamped& message)
    {
        std::array<std::byte, click_size> bytes;
        hako::pdu::msgs::geometry_msgs::PointStamped converter;
        const int size = converter.cpp2pdu(message, reinterpret_cast<char*>(bytes.data()), bytes.size());
        return size == static_cast<int>(click_size) && endpoint.send(key, bytes) == HAKO_PDU_ERR_OK;
    }

    pdu::Endpoint endpoint;
    pdu::PduResolvedKey key;

private:
    std::string path_;
};

} // namespace ev3
