#include "click_io.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <numbers>
#include <source_location>

namespace {

using namespace ev3;
namespace fs = std::filesystem;
using Json = nlohmann::json;
constexpr char header[] = "time_usec,frame,x,y,z\n";

void check(bool pass, std::source_location at = std::source_location::current())
{
    if (!pass) {
        throw std::runtime_error("test_cargo.cpp line " + std::to_string(at.line()));
    }
}

void near(rr::Vector3State actual, rr::Vector3State expected)
{
    check(std::hypot(actual.x - expected.x, actual.y - expected.y, actual.z - expected.z) < 1e-12);
}

void write(const fs::path& file, const std::string& text)
{
    std::ofstream out(file);
    out << text;
    check(out.good());
}

Json read(const fs::path& file)
{
    std::ifstream in(file);
    return Json::parse(in);
}

void controller()
{
    CargoController controller;
    check(controller.id() == "ev3-cargo" && controller.source_id() == "ev3-clicks");
    rr::RobotState state;
    state.bodies.resize(2);
    state.bodies[0].body_id = "body/cargo";
    auto& robot = state.bodies[1];
    robot.body_id = "body/ev3";
    robot.position = {1, 2, 3};
    robot.orientation = {0, 0, std::sqrt(0.5), std::sqrt(0.5)};
    robot.linear_velocity = {4, 5, 6};
    robot.angular_velocity = {1, 2, 3};
    rr::RuntimeStepContext context;
    context.simulation_time_usec = 123;
    auto step = [&](std::shared_ptr<const rr::IControllerInput> input) {
        auto result = controller.update(input, state, context);
        check(result.commands.empty() && result.status.state == rr::ComponentState::Ready);
        check(result.operations.surface_frictions.empty() && result.operations.humanoid_motions.empty());
        return result.operations.body_motions;
    };
    auto event = [&](Click click) {
        auto input = std::make_shared<ClickInput>(rr::ControllerInputMetadata{}, click);
        check(controller.accepts(*input));
        return input;
    };
    auto motion = [&](std::shared_ptr<const rr::IControllerInput> input) {
        const auto moves = step(input);
        check(moves.size() == 1 && moves[0].body == "cargo" && moves[0].created_at_usec == 123);
        return moves[0];
    };
    auto stopped = [&](rr::BodyMotionOperation move, rr::Vector3State position) {
        near(move.position, position);
        near(move.linear_velocity, {});
        near(move.angular_velocity, {});
        near({move.orientation.roll, move.orientation.pitch, move.orientation.yaw}, {});
    };
    const rr::Vector3State away {100, 100, 50};
    auto remove = event({"cargo", {}});
    stopped(motion(nullptr), away);
    stopped(motion(remove), away);
    stopped(motion(nullptr), away);

    constexpr double tilt = std::numbers::pi / 18;
    for (auto click : {Click{"ev3", {-0.0507, 0.068, 0.11}}, Click{"world", {0.932, 1.9493, 3.11}},
                       Click{"ev3", {-0.0507 + 0.060, 0.068, 0.11}}}) {
        auto move = motion(event(click));
        near(move.position, {0.932, 1.9493, 3.166});
        near({move.orientation.roll, move.orientation.pitch, move.orientation.yaw}, {0, tilt, std::numbers::pi / 2});
        near(move.linear_velocity, {4 + 2 * 0.166 + 3 * 0.0507, 5 - 3 * 0.068 - 0.166, 6 - 0.0507 + 2 * 0.068});
        near(move.angular_velocity, {2 * std::cos(tilt) - 3 * std::sin(tilt), -1,
            2 * std::sin(tilt) + 3 * std::cos(tilt)});
        check(step(nullptr).empty());
        check(step(event({"world", {1, 2, 3}})).empty());
        check(step(event(click)).empty());
        stopped(motion(remove), away);
    }
    stopped(motion(event({"ev3", {-0.0507, 0.068, 0.10}})), {0.932, 1.9493, 3.15});
    controller.reset(state);
    stopped(motion(nullptr), away);
    stopped(motion(event({"ev3", {0.01, 0.068, 0.20}})), {0.932, 2.01, 3.25});
    stopped(motion(remove), away);
    stopped(motion(event({"world", {0.3, 0.6, 0}})), {0.3, 0.6, 0.05});
    check(step(nullptr).empty());

    // A rolled robot makes the tray tilt a rotation about a different world axis.
    controller.reset(state);
    robot.orientation = {std::sqrt(0.5), 0, 0, std::sqrt(0.5)};
    auto move = motion(event({"world", {0.9493, 1.87, 3.068}}));
    near(move.position, {0.9493, 1.834, 3.068});
    near({move.orientation.roll, move.orientation.pitch, move.orientation.yaw}, {std::numbers::pi / 2, 0, tilt});
    near(move.angular_velocity, {std::cos(tilt) + 2 * std::sin(tilt), 3, std::sin(tilt) - 2 * std::cos(tilt)});
}

void source(const fs::path& config)
{
    ClickSource source(open_clicks(config));
    check(source.id() == "ev3-clicks");
    rr::RuntimeStepContext context;
    context.simulation_time_usec = 7;
    context.delta_time_usec = 1000;
    auto first = source.poll(context);
    check(first.status.state == rr::ComponentState::Ready);
    const auto& meta = first.input->metadata();
    check(meta.source_id == source.id() && meta.sequence == 1 && meta.created_at_usec == 7);
    check(meta.expires_at_usec == 1007);
    auto idle = source.poll(context);
    check(!idle.input && idle.status.state == rr::ComponentState::WaitingForInput);
    context.simulation_time_usec = std::numeric_limits<uint64_t>::max() - 1;
    auto second = source.poll(context);
    check(second.input->metadata().sequence == 2);
    check(second.input->metadata().expires_at_usec == std::numeric_limits<uint64_t>::max());
    check(!source.poll(context).input);
    source.reset();
    check(source.poll(context).input->metadata().sequence == 1);
}

void round_trip(const fs::path& link, const fs::path& work)
{
    auto receiver = read(link / "click_receiver.json");
    auto sender = read(link / "click_sender.json");
    auto in = read(link / receiver["comm"].get<std::string>());
    auto out = read(link / sender["comm"].get<std::string>());
    check(in["direction"] == "in" && out["direction"] == "out");
    check(in["local"] == out["remote"] && in["local"]["port"] == 49301);
    check(sender["pdu_def_path"] == receiver["pdu_def_path"]);
    check(sender["cache"] == receiver["cache"]);
    const auto types = read(link / "click_types.json");
    check(types.at(0)["pdu_size"] >= click_size);

    // A cache-only endpoint delivers the same receive callback without a socket.
    receiver.erase("comm");
    for (const auto* key : {"cache", "pdu_def_path"}) {
        receiver[key] = (link / receiver[key].get<std::string>()).string();
    }
    const auto endpoint = work / "receiver.json";
    write(endpoint, receiver.dump());
    const auto config = work / "clicks.json";
    const auto csv = work / "clicks.csv";
    write(config, R"({"endpoint":"receiver.json","record":"clicks.csv"})");
    {
        auto reader = open_clicks(config);
        check(!reader->take(0));
    }
    ClickMailbox mailbox;
    mailbox.start_recording(csv);
    ClickChannel channel(endpoint, HAKO_PDU_ENDPOINT_DIRECTION_IN);
    channel.endpoint.subscribe_on_recv_callback(channel.key, [&](auto&, auto bytes) {
        mailbox.receive(bytes);
    });
    channel.start();
    HakoCpp_PointStamped message {};
    message.header.frame_id = "cargo";
    check(channel.send(message));
    mailbox.reset();
    check(!mailbox.take(0));
    check(channel.send(message));
    message.header.frame_id = "ev3";
    message.point = {0.1, -1.2345678901234567, 1e-23};
    check(channel.send(message));
    auto first = mailbox.take(7);
    check(first && first->frame == "ev3" && !mailbox.take(8));
    near(first->point, {0.1, -1.2345678901234567, 1e-23});
    message.header.frame_id = "world";
    message.point = {0.3, 0.6, 0};
    check(channel.send(message));
    auto second = mailbox.take(20);
    check(second && second->frame == "world" && !mailbox.take(21));
    near(second->point, {0.3, 0.6, 0});

    message.header.frame_id = "unknown";
    check(channel.send(message));
    check(!mailbox.take(22));
    message.header.frame_id = "world";
    message.point.z = std::numeric_limits<double>::infinity();
    check(channel.send(message));
    check(!mailbox.take(23));
    std::array<std::byte, click_size> bytes {};
    mailbox.receive(std::span(bytes).first(1));
    check(!mailbox.take(24));
    mailbox.receive(bytes);
    check(!mailbox.take(25));
    message.point.z = 0;
    hako::pdu::msgs::geometry_msgs::PointStamped converter;
    check(converter.cpp2pdu(message, reinterpret_cast<char*>(bytes.data()), bytes.size()) == static_cast<int>(click_size));
    std::memset(bytes.data() + HAKO_PDU_META_DATA_SIZE() + offsetof(Hako_Header, frame_id), 'x', HAKO_STRING_SIZE);
    mailbox.receive(bytes);
    check(!mailbox.take(26));

    std::ifstream recording(csv);
    std::string line;
    check(std::getline(recording, line) && line + "\n" == header);
    check(std::getline(recording, line) && line.starts_with("7,ev3,0.10000000000000001,"));
    check(std::getline(recording, line) && line.starts_with("20,world,"));
    check(!std::getline(recording, line));

    write(config, R"({"replay":"clicks.csv"})");
    auto replay = open_clicks(config);
    check(!replay->take(6));
    auto row = replay->take(7);
    check(row && row->frame == first->frame && row->point.x == first->point.x
        && row->point.y == first->point.y && row->point.z == first->point.z);
    check(!replay->take(19));
    row = replay->take(20);
    check(row && row->frame == second->frame);
    near(row->point, second->point);
    check(!replay->take(21));
    replay->reset();
    check(replay->take(99)->frame == "ev3" && replay->take(99)->frame == "world");
    source(config);
}

void rejected(const fs::path& work)
{
    const auto config = work / "bad.json";
    const auto csv = work / "bad.csv";
    auto refuse = [&](const std::string& expected) {
        try {
            open_clicks(config);
        } catch (const std::invalid_argument& error) {
            const std::string message = error.what();
            check(message.find(config.string()) != message.npos && message.find(expected) != message.npos);
            return;
        }
        throw std::runtime_error("accepted an invalid file " + expected);
    };
    auto receiver = read(work / "receiver.json");
    receiver["recv_cache_write"] = false;
    write(work / "disabled.json", receiver.dump());
    write(work / "wrong.json", R"({"direction":"out"})");
    receiver["comm"] = "wrong.json";
    write(work / "out.json", receiver.dump());
    for (const auto* json : {"{", "[]", "{}", R"({"record":"x"})", R"({"replay":null})",
        R"({"endpoint":42})", R"({"endpoint":""})", R"({"endpoint":"receiver.json","record":false})",
        R"({"endpoint":"a","replay":"b"})", R"({"replay":"bad.csv","record":"x"})",
        R"({"replay":"bad.csv","extra":0})", R"({"replay":"bad.csv","replay":"bad.csv"})",
        R"({"endpoint":"missing.json"})", R"({"endpoint":"receiver.json","record":"missing/click.csv"})",
        R"({"endpoint":"receiver.json","record":"bad.json"})",
        R"({"endpoint":"disabled.json"})", R"({"endpoint":"out.json"})"}) {
        write(config, json);
        refuse(config.string());
    }
    write(config, R"({"replay":"missing.csv"})");
    refuse("missing.csv:1");
    write(config, R"({"replay":"bad.csv"})");
    for (const auto* text : {"", "time,frame,x,y,z\n"}) {
        write(csv, text);
        refuse("bad.csv:1");
    }
    for (const auto* row : {"", "1,world,1,2", "1,world,1,2,3,4", "1,ev3,1,2,3x",
        "1,world,1,,3", "1,unknown,1,2,3", "1,cargo,nan,0,0", "1,world,0,inf,0", "1,ev3,0,0,1e999",
        "-1,ev3,1,2,3", "1.5,ev3,1,2,3", "18446744073709551616,ev3,1,2,3",
        "5,ev3,1,2,3", "4,ev3,1,2,3"}) {
        write(csv, std::string(header) + "5,world,1,2,3\n" + row + "\n");
        refuse("bad.csv:3");
    }
}

} // namespace

int main(int argc, char** argv)
{
    try {
        check(argc == 3);
        const fs::path work = argv[2];
        fs::create_directories(work);
        controller();
        round_trip(argv[1], work);
        rejected(work);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
