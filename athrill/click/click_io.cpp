#include "click_io.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <set>
#include <vector>

namespace ev3 {
namespace {

namespace fs = std::filesystem;
using Json = nlohmann::json;
constexpr char header[] = "time_usec,frame,x,y,z";

bool valid(const Click& click)
{
    const auto& p = click.point;
    return (click.frame == "ev3" || click.frame == cargo_body || click.frame == "world")
        && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

Json read_json(const fs::path& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::invalid_argument("cannot open " + path.string());
    }
    try {
        std::set<std::string> fields;
        return Json::parse(file, [&](int, Json::parse_event_t event, Json& value) {
            if (event == Json::parse_event_t::key
                && value != "endpoint" && value != "record" && value != "replay") {
                throw std::invalid_argument("unknown field " + value.dump());
            }
            if (event == Json::parse_event_t::key && !fields.insert(value.get<std::string>()).second) {
                throw std::invalid_argument("duplicate field " + value.dump());
            }
            return true;
        });
    } catch (const Json::exception& error) {
        throw std::invalid_argument(path.string() + ": " + error.what());
    }
}

fs::path resolve(const fs::path& path, const Json& config, const char* key)
{
    const auto& value = config.at(key);
    if (!value.is_string() || value.get_ref<const std::string&>().empty()
        || value.get_ref<const std::string&>().find('\0') != std::string::npos) {
        throw std::invalid_argument(std::string("invalid path for ") + key);
    }
    return (path.parent_path() / value.get<std::string>()).lexically_normal();
}

template<class T>
bool number(std::string_view field, T& value)
{
    const auto end = field.data() + field.size();
    const auto result = std::from_chars(field.data(), end, value);
    return result.ec == std::errc{} && result.ptr == end;
}

struct Row {
    uint64_t time;
    Click click;
};

bool parse_row(std::string_view line, Row& row)
{
    std::array<std::string_view, 5> fields;
    for (size_t i = 0; i < fields.size() - 1; ++i) {
        const auto comma = line.find(',');
        if (comma == line.npos) {
            return false;
        }
        fields[i] = line.substr(0, comma);
        line.remove_prefix(comma + 1);
    }
    fields.back() = line;
    row.click.frame = fields[1];
    auto& p = row.click.point;
    return number(fields[0], row.time) && number(fields[2], p.x)
        && number(fields[3], p.y) && number(fields[4], p.z) && valid(row.click);
}

class Replay final : public IClickReader {
public:
    explicit Replay(const fs::path& path)
    {
        std::ifstream file(path);
        std::string line;
        size_t index = 0;
        while (std::getline(file, line)) {
            ++index;
            if (line.ends_with('\r')) {
                line.pop_back();
            }
            if (index == 1 && line == header) {
                continue;
            }
            Row row;
            if (index == 1 || !parse_row(line, row) || (!rows_.empty() && row.time <= rows_.back().time)) {
                throw std::invalid_argument(path.string() + ":" + std::to_string(index) + ": invalid click CSV");
            }
            rows_.push_back(std::move(row));
        }
        if (!index || !file.eof()) {
            throw std::invalid_argument(path.string() + ":" + std::to_string(index + 1) + ": cannot read click CSV");
        }
    }

    std::optional<Click> take(uint64_t time) override
    {
        if (next_ == rows_.size() || rows_[next_].time > time) {
            return std::nullopt;
        }
        return rows_[next_++].click;
    }

    void reset() noexcept override { next_ = 0; }

private:
    std::vector<Row> rows_;
    size_t next_ {};
};

std::optional<Click> decode(const std::array<std::byte, click_size>& bytes)
{
    constexpr auto base = HAKO_PDU_META_DATA_SIZE();
    HakoPduMetaDataType meta;
    std::memcpy(&meta, bytes.data(), sizeof(meta));
    if (hako_pdu_classify_metadata(bytes.data(), bytes.size()) != HAKO_PDU_METADATA_VALID
        || meta.base_off != base || meta.heap_off != click_size || meta.total_size != click_size) {
        return std::nullopt;
    }
    Hako_PointStamped wire;
    std::memcpy(&wire, bytes.data() + base, sizeof(wire));
    const auto& frame = wire.header.frame_id;
    if (!std::memchr(frame, '\0', sizeof(frame))) {
        return std::nullopt;
    }
    HakoCpp_PointStamped message;
    if (cpp_pdu2cpp_PointStamped(nullptr, wire, message) != 0) {
        return std::nullopt;
    }
    const auto& p = message.point;
    Click click {std::move(message.header.frame_id), {p.x, p.y, p.z}};
    if (!valid(click)) {
        return std::nullopt;
    }
    return click;
}

class Receiver final : public ClickMailbox {
public:
    Receiver(const fs::path& path, const fs::path& record)
        : channel_(path, HAKO_PDU_ENDPOINT_DIRECTION_IN)
    {
        channel_.endpoint.subscribe_on_recv_callback(channel_.key, [this](auto&, auto bytes) {
            receive(bytes);
        });
        channel_.start();
        if (!record.empty()) {
            start_recording(record);
        }
    }

    std::optional<Click> take(uint64_t time) override
    {
        channel_.endpoint.process_recv_events();
        return ClickMailbox::take(time);
    }

private:
    ClickChannel channel_;
};

} // namespace

void ClickMailbox::start_recording(const fs::path& record)
{
    record_.open(record);
    record_.imbue(std::locale::classic());
    record_ << std::setprecision(17) << header << std::endl;
    if (!record_) {
        throw std::invalid_argument("cannot record to " + record.string());
    }
}

void ClickMailbox::receive(std::span<const std::byte> bytes)
{
    // Keep the flag and packet together so a concurrent arrival cannot be read twice.
    const std::lock_guard lock(mutex_);
    size_ = bytes.size();
    if (size_ == latest_.size()) {
        std::memcpy(latest_.data(), bytes.data(), size_);
    }
    pending_ = true;
}

std::optional<Click> ClickMailbox::take(uint64_t time)
{
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock || !pending_) {
        return std::nullopt;
    }
    pending_ = false;
    const auto bytes = latest_;
    const auto size = size_;
    lock.unlock();
    auto click = size == click_size ? decode(bytes) : std::nullopt;
    if (!click) {
        std::fputs("ev3-clicks: dropped invalid PointStamped\n", stderr);
    } else if (record_.is_open()) {
        const auto& p = click->point;
        record_ << time << ',' << click->frame << ',' << p.x << ',' << p.y << ',' << p.z << std::endl;
        if (!record_) {
            throw std::runtime_error("cannot write click recording");
        }
    }
    return click;
}

void ClickMailbox::reset() noexcept
{
    const std::lock_guard lock(mutex_);
    pending_ = false;
}

std::shared_ptr<IClickReader> open_clicks(const fs::path& path)
{
    try {
        const auto config = read_json(path);
        if (!config.is_object() || config.contains("endpoint") == config.contains("replay")
            || (config.contains("replay") && config.contains("record"))) {
            throw std::invalid_argument("expected endpoint with optional record, or replay");
        }
        if (config.contains("replay")) {
            return std::make_shared<Replay>(resolve(path, config, "replay"));
        }
        const auto endpoint = resolve(path, config, "endpoint");
        fs::path record;
        if (config.contains("record")) {
            record = resolve(path, config, "record");
            if (fs::exists(record) && (!fs::is_regular_file(record)
                || fs::equivalent(record, path) || fs::equivalent(record, endpoint))) {
                throw std::invalid_argument("invalid recording path " + record.string());
            }
        }
        return std::make_shared<Receiver>(endpoint, record);
    } catch (const std::exception& error) {
        throw std::invalid_argument(path.string() + ": " + error.what());
    }
}

} // namespace ev3
