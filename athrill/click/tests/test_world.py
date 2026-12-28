"""Exercise the embedded C API at the transporter's 1 ms physics step."""

import ctypes as ct
import json
import math
import os
from pathlib import Path
import socket
import struct
import sys
from concurrent.futures import ThreadPoolExecutor


BODY = struct.Struct("=Q13d")
ACTUATOR = struct.Struct("=Q3d")


def load(library):
    api = ct.CDLL(str(library.resolve()))
    pointer = ct.c_void_p
    uint = ct.c_uint32
    time = ct.POINTER(ct.c_uint64)
    for name, args in {
        "create": [ct.c_char_p, ct.POINTER(pointer)],
        "destroy": [pointer],
        "get_time": [pointer, time, time],
        "find_io": [pointer, uint, ct.c_char_p, ct.POINTER(pointer)],
        "read": [pointer, pointer, uint, pointer, ct.c_size_t],
        "step": [pointer, uint],
        "reset": [pointer, ct.c_uint64],
        "last_error": [],
    }.items():
        function = getattr(api, "hako_robot_runtime_" + name)
        function.argtypes = args
        function.restype = {"destroy": None, "last_error": ct.c_char_p}.get(name, ct.c_int32)
        setattr(api, name, function)
    return api


def check(api, result):
    if result:
        raise RuntimeError(f"{result} {api.last_error().decode()}")


def trajectory(api, manifest, config, batch, steps, reset=False):
    if config is None:
        os.environ.pop("EV3_CLICKS", None)
    else:
        os.environ["EV3_CLICKS"] = str(config)
    runtime = ct.c_void_p()
    check(api, api.create(os.fsencode(manifest), ct.byref(runtime)))
    try:
        now, delta = ct.c_uint64(), ct.c_uint64()
        check(api, api.get_time(runtime, ct.byref(now), ct.byref(delta)))
        assert (now.value, delta.value) == (0, 1000)
        ports = []
        for kind, name, data_type, layout in (
            (4, b"body/ev3", 3, BODY), (4, b"body/cargo", 3, BODY),
            (2, b"motor_a", 2, ACTUATOR), (2, b"motor_c", 2, ACTUATOR), (2, b"cargo_finger", 2, ACTUATOR),
        ):
            port = ct.c_void_p()
            check(api, api.find_io(runtime, kind, name, ct.byref(port)))
            ports.append((port, data_type, ct.create_string_buffer(layout.size)))

        def states():
            for port, data_type, buffer in ports:
                check(api, api.read(runtime, port, data_type, buffer, len(buffer)))
            return tuple(buffer.raw for _, _, buffer in ports)

        samples = []
        for step in range(0, steps, batch):
            check(api, api.step(runtime, batch))
            sample = states()
            assert all(struct.unpack_from("=Q", record)[0] == (step + batch) * 1000 for record in sample)
            samples.append(sample)
        if reset:
            check(api, api.reset(runtime, 0))
            for sample in samples[:501]:
                check(api, api.step(runtime, 1))
                assert states() == sample
        return samples
    finally:
        api.destroy(runtime)


def relative(sample):
    robot, cargo = map(BODY.unpack, sample[:2])
    x, y, z, w = robot[4:8]
    a, b, c = (cargo[i] - robot[i] for i in range(1, 4))
    # Apply the transpose of the robot's rotation to the world offset.
    return (
        (1 - 2 * (y*y + z*z)) * a + 2 * (x*y + w*z) * b + 2 * (x*z - w*y) * c,
        2 * (x*y - w*z) * a + (1 - 2 * (x*x + z*z)) * b + 2 * (y*z + w*x) * c,
        2 * (x*z + w*y) * a + 2 * (y*z - w*x) * b + (1 - 2 * (x*x + y*y)) * c,
    )


def position(sample):
    return BODY.unpack(sample[1])[1:4]


def sender(manifest, work, port):
    link = manifest.parent / json.loads(manifest.read_text())["endpoint"]
    config = json.loads(link.read_text())
    for key in ("pdu_def_path", "cache"):
        config[key] = os.path.relpath(link.parent / config[key], work)
    udp = json.loads((link.parent / config["comm"]).read_text())
    udp["remote"] = {"address": "127.0.0.1", "port": port}
    udp["comm_raw_version"] = "v2"
    config["comm"] = "udp.json"
    (work / "udp.json").write_text(json.dumps(udp))
    path = work / "sender.json"
    path.write_text(json.dumps(config))
    states = json.loads((link.parent / "states.json").read_text())
    states["endpoint"] = path.name
    path = work / "states.json"
    path.write_text(json.dumps(states))
    return path


def udp_test(api, manifest, work):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(2)
        baseline = trajectory(api, manifest, None, 1, 20)
        os.environ["EV3_SEND"] = str(sender(manifest, work, receiver.getsockname()[1]))
        assert trajectory(api, manifest, None, 1, 20) == baseline
        # Endpoint v2 puts the channel ID at byte 176 and the PDU at byte 304.
        channels = set()
        for _ in range(2):
            packet = receiver.recv(8192)
            assert packet[:128].rstrip(b"\0") == b"ev3"
            assert len(packet) > 304
            channels.add(struct.unpack_from("<I", packet, 176)[0])
        assert channels == {1, 2}
        print("Both body states match with EV3_SEND. Received ev3/joints and ev3/pose over UDP")


def reject_states(api, manifest, work):
    path = work / "states.json"
    os.environ["EV3_SEND"] = str(path)
    for config in (None, {"unexpected": True}, {"endpoint": "absent.json", "update_rate_hz": 50}):
        if config is None:
            path.unlink(missing_ok=True)
        else:
            path.write_text(json.dumps(config))
        handle = ct.c_void_p(1)
        assert api.create(os.fsencode(manifest), ct.byref(handle)) == -1
        assert handle.value is None and os.fsencode(path) in api.last_error()
        if config and "endpoint" in config:
            assert b"absent.json" in api.last_error()
    os.environ.pop("EV3_SEND")


def manifests(manifest, work, physics_only):
    data = json.loads(manifest.read_text())
    for key in ("model", "runtime_config", "pdu_def", "endpoint"):
        if key in data:
            data[key] = str((manifest.parent / data[key]).resolve())
    for component in data["components"]:
        component["config"] = str((manifest.parent / component["config"]).resolve())
    if physics_only:
        data["components"] = [c for c in data["components"] if c["kind"] != "sensor"]
        manifest = work / "physics.json"
        manifest.write_text(json.dumps(data))
    mirrors = [c for c in data["components"] if c["type"] == "mirror_body"]
    assert len(mirrors) == 1 and mirrors[0]["id"] == "ev3-cargo"
    data["components"].remove(mirrors[0])
    baseline = work / "without-cargo.json"
    baseline.write_text(json.dumps(data))
    return manifest, baseline


def main(library, manifest, work, mode=None):
    api = load(library)
    work.mkdir(parents=True, exist_ok=True)
    os.environ.pop("EV3_SEND", None)
    if mode == "--udp":
        udp_test(api, manifest, work)
        return
    os.environ.pop("EV3_CLICKS", None)
    manifest, baseline = manifests(manifest, work, mode == "--physics")
    reject_states(api, manifest, work)
    config = work / "clicks.json"
    csv = work / "clicks.csv"
    header = "time_usec,frame,x,y,z\n"
    config.write_text('{"replay": "clicks.csv"}')
    os.environ["EV3_CLICKS"] = str(config)
    csv.write_text("bad header\n")
    handle = ct.c_void_p(1)
    assert api.create(os.fsencode(manifest), ct.byref(handle)) == -1
    assert handle.value is None and os.fsencode(csv) in api.last_error()

    csv.write_text(header)
    standard = trajectory(api, manifest, None, 1, 2000)
    assert trajectory(api, baseline, None, 1, 2000) == standard
    print("Both bodies and all three actuator states match byte for byte without clicks at 2000 steps")
    with ThreadPoolExecutor(max_workers=1) as worker:
        assert worker.submit(trajectory, api, manifest, "", 1, 2000).result() == standard
    empty = trajectory(api, manifest, config, 1, 2000)
    for ms, (before, after) in enumerate(zip(standard, empty), 1):
        assert before[0] == after[0], f"EV3 changed at {ms} ms"
    print("EV3 state matches at all 2000 steps")

    csv.write_text(header +
                   "500000,ev3,-0.0507,0.068,0.14\n"
                   "2000000,cargo,0,0,0\n"
                   "2100000,world,0.3,0.6,0\n")
    samples = trajectory(api, manifest, config, 1, 3000, reset=True)
    assert math.dist(relative(samples[500]), (-0.0507, 0.068, 0.166)) < 0.001
    tray = relative(samples[1999])
    assert math.dist(tray, (-0.0536, 0.068, 0.1536)) < 0.010, tray
    assert math.dist(position(samples[2000]), (100, 100, 50)) < 0.001
    assert math.dist(position(samples[2100]), (0.3, 0.6, 0.05)) < 0.001
    assert position(samples[2103])[2] < position(samples[2100])[2]
    floor = position(samples[-1])
    assert math.dist(floor, (0.3, 0.6, 0.01996)) < 0.010, floor
    print("Tray", tray, "floor", floor)
    for _ in range(2):
        assert trajectory(api, manifest, config, 1, 3000) == samples
    assert trajectory(api, manifest, config, 4, 3000) == samples[3::4]
    print("Three runs, reset and batched steps match byte for byte")


if __name__ == "__main__":
    main(*map(Path, sys.argv[1:4]), *sys.argv[4:])
