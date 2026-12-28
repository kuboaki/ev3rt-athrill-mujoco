#include "viewer/pdu_positions.hpp"
#include "viewer/mujoco_viewer.hpp"
#include "click_wire.hpp"

#include <algorithm>
#include <iostream>
#include <mutex>
#include <string_view>

int main(int argc, char** argv)
{
    if (argc != 3 || !*argv[1] || !*argv[2]) {
        std::cerr << "Usage: ev3-robot-window <window.json> <click endpoint>\n";
        return 1;
    }
    try {
        hako::robots::viewer::PduPositions positions(argv[1]);
        ev3::ClickChannel clicks(argv[2], HAKO_PDU_ENDPOINT_DIRECTION_OUT);
        clicks.start();
        auto* model = positions.model();
        auto* data = positions.data();
        bool running = true;
        std::mutex mutex;
        MujocoRenderRuntime viewer(model, data, running, mutex);
        viewer.SetPreRenderCallback([&] { positions.update(); });
        viewer.SetPickCallback([&](int body, const mjtNum point[3]) {
            const int root = model->body_rootid[body];
            const char* name = mj_id2name(model, mjOBJ_BODY, root);
            HakoCpp_PointStamped message {};
            mjtNum local[3];
            if (name && (std::string_view(name) == "ev3" || std::string_view(name) == "cargo")) {
                message.header.frame_id = name;
                mjtNum offset[3];
                mju_sub3(offset, point, data->xpos + 3 * root);
                mju_mulMatTVec3(local, data->xmat + 9 * root, offset);
            } else {
                message.header.frame_id = "world";
                mju_copy3(local, point);
            }
            message.point = {local[0], local[1], local[2]};
            if (!clicks.send(message)) {
                std::cerr << "ev3-robot-window: failed to send click\n";
            }
        });
        viewer.Run();
        return 0;
    } catch (const std::exception& e) {
        std::string error = e.what();
        std::replace(error.begin(), error.end(), '\n', ' ');
        std::cerr << "ev3-robot-window: " << error << '\n';
        return 1;
    }
}
