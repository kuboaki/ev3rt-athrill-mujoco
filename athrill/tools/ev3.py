#!/usr/bin/env python3
"""Prepare, run or check an EV3RT image on the emulated EV3 board."""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

CLOCKS_PER_SECOND = 300_000_000
LAUNCH_CLOCKS = 150 * CLOCKS_PER_SECOND
SHARE = "share/ev3rt-athrill-mujoco/athrill"
PLUGIN = "lib/athrill_ev3.so"
BINARY = "bin/athrill3-arm926"
WINDOW = "bin/ev3-robot-window"
CENTRE = "6000:centre:down,6150:centre:up"
IDLE = "0:cargo_finger:effort:0"


def blank_card(path):
    """Write a sparse whole card with one empty FAT32 LBA partition.

    The start-up time of EV3RT depends on the content of the card, and with it the recorded trace."""
    sector = 512
    total = 64 * 1024**2 // sector
    start, reserved, fat_size = 2048, 32, 1000
    size = total - start
    clusters = size - reserved - 2 * fat_size

    mbr = bytearray(sector)
    struct.pack_into("<B3sB3sII", mbr, 446, 0, b"\xfe\xff\xff", 0x0C, b"\xfe\xff\xff", start, size)
    mbr[510:] = b"\x55\xaa"

    boot = bytearray(sector)
    boot[:11] = b"\xeb\x58\x90MSWIN4.1"
    struct.pack_into("<HBHBHHBHHHII", boot, 11, sector, 1, reserved, 2, 0, 0, 0xF8, 0, 63, 255, start, size)
    struct.pack_into("<IHHIHH", boot, 36, fat_size, 0, 0, 2, 1, 6)
    struct.pack_into("<BBBI11s8s", boot, 64, 0x80, 0, 0x29, 0x12345678, b"EV3        ", b"FAT32   ")
    boot[510:] = b"\x55\xaa"

    info = bytearray(sector)
    struct.pack_into("<I", info, 0, 0x41615252)
    struct.pack_into("<III", info, 484, 0x61417272, clusters - 1, 3)
    info[510:] = b"\x55\xaa"
    fat = struct.pack("<III", 0x0FFFFFF8, 0x0FFFFFFF, 0x0FFFFFFF)
    with path.open("wb") as card:
        card.truncate(total * sector)
        card.write(mbr)
        for offset in (0, 6):
            card.seek((start + offset) * sector)
            card.write(boot)
            card.write(info)
        for offset in (0, fat_size):
            card.seek((start + reserved + offset) * sector)
            card.write(fat)


def path(name):
    value = os.getenv(name)
    return Path(value).expanduser().resolve() if value else None


def require_files(files):
    missing = [f"Missing {file or 'file'}. {hint}" for file, hint in files if not file or not file.is_file()]
    if missing:
        raise ValueError("\n".join(missing))


def inputs(install, replay, check):
    root = install / SHARE
    device = path("ATHRILL_DEVICE_ROOT")
    dtb = device / "boards/lego-ev3/ev3.dtb" if device else None
    manifest = path("EV3_COURSE") or root / "course/a1/manifest.json"
    card = path("EV3RT_SDCARD")
    files = [(path("EV3RT_IMAGE"), "Set EV3RT_IMAGE to your kernel image."),
             (dtb, "Set ATHRILL_DEVICE_ROOT to the athrill-device checkout."),
             (manifest, "Set EV3_COURSE or run recipe.py install.")]
    if card:
        files.append((card, "Set EV3RT_SDCARD to a card image or unset it."))
    if replay:
        files.append((replay, "Set --replay or EV3_REPLAY to a click CSV."))
    installed = [install / name for name in (BINARY, BINARY + "-boot", PLUGIN)]
    installed.extend(root / "config" / name for name in ("device.txt", "memory.txt"))
    installed.extend(root / "body/transporter/libraries" / name for name in ("airsim.so", "hakoniwa.so"))
    if not check:
        if os.getenv("EV3_WINDOW") != "0":
            installed.append(install / WINDOW)
        installed.extend(root / "window" / name for name in ("window.json", "model.xml"))
        for link, names in (("body/transporter/link", ("sender", "receiver", "states", "pdu", "types")),
                            ("click/link", ("click_sender", "click_receiver", "click_pdu", "click_types"))):
            installed.extend(root / link / f"{name}.json" for name in (*names, "udp_in", "udp_out", "cache"))
    require_files(files + [(file, "Run recipe.py install first.") for file in installed])
    return dtb, manifest, card


def ports():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as states, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as clicks:
        for sock in (states, clicks):
            sock.bind(("127.0.0.1", 0))
        return states.getsockname()[1], clicks.getsockname()[1]


def write_json(file, data):
    file.parent.mkdir(parents=True, exist_ok=True)
    file.write_text(json.dumps(data, indent=2) + "\n")


def copy_link(source, target, port):
    for file in source.glob("*.json"):
        data = json.loads(file.read_text())
        if isinstance(data, dict):
            for side in ("local", "remote"):
                if side in data:
                    data[side]["port"] = port
        write_json(target / file.name, data)


def links(root, session):
    states, clicks = ports()
    copy_link(root / "body/transporter/link", session / "link", states)
    copy_link(root / "click/link", session / "click", clicks)
    source = root / "window/window.json"
    window = json.loads(source.read_text())
    window["model"] = str((source.parent / window["model"]).resolve())
    window["endpoint"] = str(session / "link/receiver.json")
    write_json(session / "window/window.json", window)


def display_settings():
    port = os.getenv("EV3_VNC_PORT", "5930")
    sound = os.getenv("EV3_SOUND", "0")
    if not port.isascii() or not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError("Set EV3_VNC_PORT to a port from 1 to 65535.")
    if sound not in ("0", "1"):
        raise ValueError("Set EV3_SOUND to 0 or 1.")
    return port, sound


def device_config(install, session, manifest, replay, check):
    env = os.environ.copy()
    for key in ("EV3_SEND", "EV3_CLICKS"):
        env.pop(key, None)
    plugin = str(install / PLUGIN)
    if "," in plugin:
        # ARM926 decodes %2C only in the compatible name. Use an encoded path inside the session.
        alias = session / plugin.lstrip("/").replace(",", "%2C")
        alias.parent.mkdir(parents=True, exist_ok=True)
        alias.unlink(missing_ok=True)
        alias.symlink_to(plugin)
        plugin = str(alias.relative_to(session))
    mapping = f"lego%2Cev3-body={plugin}"
    if any(char in plugin for char in ": \t\r\n{}"):
        env["EV3_PLUGIN"] = mapping
        mapping = "{EV3_PLUGIN}"
    value = str(manifest)
    if any(char in value for char in ",: \t\r\n{}"):
        env["EV3_MANIFEST_PATH"] = value
        value = "{EV3_MANIFEST_PATH}"
    lines = [f"DEVICE_CONFIG_DEVICE_PLUGIN_0 {mapping}", f"DEVICE_CONFIG_EV3_MANIFEST {value}"]
    buttons = CENTRE if replay else ""
    if check:
        buttons = "3500:centre:down,3650:centre:up"
    commands = "7500:cargo_finger:effort:0.2,50000:cargo_finger:effort:0" if check and not replay else IDLE
    for key, variable, default in (("BUTTON_EVENTS", "EV3_BUTTONS", buttons),
                                   ("ROBOT_RUNTIME_COMMANDS", "EV3_COMMANDS", commands)):
        value = env.get(variable, default)
        if value:
            env[variable] = value
            lines.append(f"DEVICE_CONFIG_{key} {{{variable}}}")
    if check:
        lines.append("DEVICE_CONFIG_LCD_FILE lcd")
    else:
        port, sound = display_settings()
        env["EV3_SEND"] = str(session / "link/states.json")
        lines.extend(["DEBUG_FUNC_REAL_TIME 1",
                      f"DEVICE_CONFIG_SCREEN_VNC_PORT {port}", f"DEVICE_CONFIG_SCREEN_VNC_WAIT {int(not replay)}",
                      "DEVICE_CONFIG_BUZZER_FILE tones.csv", "DEVICE_CONFIG_BUZZER_WAV tones.wav",
                      f"DEVICE_CONFIG_BUZZER_SPEAKER {sound}"])
    if replay or not check:
        env["EV3_CLICKS"] = str(session / "click/clicks.json")
    fixed = (install / SHARE / "config/device.txt").read_text()
    (session / "device.txt").write_text(fixed + "\n".join(lines) + "\n")
    return env


def prepare(install, session, replay=None, check=False):
    dtb, manifest, card = inputs(install, replay, check)
    root = install / SHARE
    if not check:
        display_settings()
        links(root, session)
    session.mkdir(parents=True, exist_ok=True)
    if replay:
        write_json(session / "click/clicks.json", {"replay": str(replay)})
    elif not check:
        write_json(session / "click/clicks.json", {"endpoint": "click_receiver.json",
                                                   "record": str(session / "clicks.csv")})
    else:
        (session / "click/clicks.json").unlink(missing_ok=True)
    shutil.copyfile(root / "config/memory.txt", session / "memory.txt")
    shutil.copyfile(dtb, session / "ev3.dtb")
    if card:
        shutil.copyfile(card, session / "card.img")
    else:
        blank_card(session / "card.img")
    (session / "trace.csv").unlink(missing_ok=True)
    for file in session.glob("lcd-*.pgm"):
        file.unlink()
    return device_config(install, session, manifest, replay, check)


def events(trace):
    previous = None
    with trace.open(newline="") as stream:
        rows = csv.DictReader(stream)
        fields = rows.fieldnames or []
        buttons = [key for key in fields if key.endswith("_pressed")]
        sonar = next((key for key in fields if key.endswith("_distance_m")), None)
        for row in rows:
            state = tuple(row[key] for key in buttons) + tuple(
                "coast" if float(row[key]) == 1 else "drive" for key in ("A_coast", "C_coast"))
            if state != previous:
                pose = f"x {float(row['x_m']):.4f} y {float(row['y_m']):.4f} yaw {float(row['yaw_rad']):.3f}"
                print(int(row["time_usec"]) / 1e6, state, pose, "sonar", row[sonar][:6] if sonar else "-")
                previous = state


def stop_group(process):
    try:
        os.killpg(process.pid, signal.SIGTERM)
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            process.poll()
            os.killpg(process.pid, 0)
            time.sleep(0.05)
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


def listen():
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    return stopped


def emulate(install, session, env, clocks, stopped):
    command = [sys.executable, install / (BINARY + "-boot"), install / BINARY,
               "-m", "memory.txt", "-d", "device.txt", "-t", str(clocks), path("EV3RT_IMAGE")]
    log = session / "out.log"
    with log.open("w+b") as output:
        process = subprocess.Popen(command, cwd=session, env=env, stdin=subprocess.DEVNULL,
                                   stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while process.poll() is None and not stopped.wait(0.1):
                pass
        finally:
            stop_group(process)
        if stopped.is_set():
            return
        output.seek(max(0, output.tell() - 4096))
        tail = output.read()
    if process.returncode != 1 or f"EXIT for timeout({clocks}).".encode() not in tail:
        print(tail.decode(errors="replace"), file=sys.stderr)
        raise ValueError(f"Athrill exited with status {process.returncode} before the clock limit. See {log}.")


def run(install, session):
    stopped = listen()
    clicks = json.loads((session / "click/clicks.json").read_text())
    replay = Path(clicks["replay"]) if "replay" in clicks else None
    _, manifest, _ = inputs(install, replay, False)
    env = device_config(install, session, manifest, replay, False)
    if not replay:
        port = env.get("EV3_VNC_PORT", "5930")
        print(f"VNC Viewer を 127.0.0.1:{port} につないでください。つながると EV3 が起動します。"
              "4 秒から 15 秒の間に Enter を押すとプログラムが始まります。")
        print("液晶が荷物待ちになってから、荷台をダブルクリックします。壁で止まったら、荷物をダブルクリックします。")
        print("荷台はスクロールで大きくできます。床に落ちた時は、荷物をダブルクリックして消し、やり直します。")
        print("終わりは、Ctrl+C か、ロボットの窓を閉じます。", flush=True)
    try:
        emulate(install, session, env, LAUNCH_CLOCKS, stopped)
    finally:
        trace = session / "trace.csv"
        if trace.is_file():
            try:
                events(trace)
            except (KeyError, TypeError, ValueError, csv.Error) as error:
                if not stopped.is_set():
                    raise
                print(f"Incomplete trace in {trace}. {error}", file=sys.stderr)
        if not replay:
            print(f"クリックの記録: {clicks['record']}")


def window(install, session):
    if os.getenv("EV3_WINDOW") == "0":
        listen().wait()
        return
    binary = install / WINDOW
    args = [binary, session / "window/window.json", session / "click/click_sender.json"]
    require_files([(file, "Run recipe.py install and prepare first.") for file in args])
    os.execv(binary, args)


def results(session):
    trace = session / "trace.csv"
    data = trace.read_bytes()
    with trace.open(newline="") as stream:
        count = sum(1 for _ in csv.DictReader(stream))
    if not count:
        raise ValueError(f"Empty trace in {session}.")
    pictures = {file.name: file.read_bytes() for file in session.glob("lcd-*.pgm")}
    print(f"{session} SHA-1 {hashlib.sha1(data).hexdigest()} rows {count} LCD pictures {len(pictures)}")
    return data, pictures


def check(install, args):
    clocks = args.seconds * CLOCKS_PER_SECOND
    if not 0 < clocks < 2**63 or args.runs < 1:
        raise ValueError("Set positive --seconds and --runs within the clock limit.")
    out = args.out or install.parent / "runs/check"
    replay = args.replay.resolve() if args.replay else None
    stopped = listen()
    first = None
    for n in range(1, args.runs + 1):
        session = out.resolve() / str(n)
        env = prepare(install, session, replay, check=True)
        emulate(install, session, env, clocks, stopped)
        if stopped.is_set():
            raise ValueError("Check interrupted.")
        current = results(session)
        if first is None:
            first = current
            events(session / "trace.csv")
        elif current != first:
            raise ValueError(f"Trace or LCD pictures differ in {session}.")
    print("PASS")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("prepare").add_argument("session", type=Path)
    commands.add_parser("run")
    commands.add_parser("window")
    verify = commands.add_parser("check")
    verify.add_argument("--seconds", type=int, default=70)
    verify.add_argument("--runs", type=int, default=1)
    verify.add_argument("--replay", type=Path)
    verify.add_argument("--out", type=Path)
    args = parser.parse_args()
    try:
        install = path("EV3_INSTALL")
        if not install:
            raise ValueError("Set EV3_INSTALL to the Recipe install prefix.")
        if args.command == "check":
            check(install, args)
        elif args.command == "prepare":
            prepare(install, args.session.resolve(), path("EV3_REPLAY"))
        else:
            session = path("EV3_SESSION")
            if not session:
                raise ValueError("Set EV3_SESSION to the prepared session directory.")
            if args.command == "window":
                window(install, session)
            else:
                run(install, session)
    except (OSError, ValueError, KeyError, TypeError, csv.Error) as error:
        print(error, file=sys.stderr)
        if args.command == "check":
            print("FAIL")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
