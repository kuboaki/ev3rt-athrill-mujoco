"""Exercise the EV3 tools with temporary files and a fake boot process."""

import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ev3
import hako

TRACE = ("time_usec,1_pressed,2_pressed,A_coast,C_coast,x_m,y_m,yaw_rad,4_distance_m\n"
         "1000,0,0,1,1,0,0,0,0.123456\n"
         "2000,0,0,1,1,1,0,0,0.123456\n"
         "3000,1,0,0,1,2,0,1,0.1\n")


class Ev3Test(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.install = self.root / "install dir"
        self.session = self.root / "run dir"
        self.assets = self.install / ev3.SHARE
        self.boot = self.install / (ev3.BINARY + "-boot")
        self.image = self.root / "kernel image"
        self.card = self.root / "SD card"
        self.dtb = self.root / "boards/lego-ev3/ev3.dtb"
        libraries = self.assets / "body/transporter/libraries"
        for file in (self.boot, self.install / ev3.BINARY, self.install / ev3.PLUGIN,
                     libraries / "airsim.so", libraries / "hakoniwa.so",
                     self.install / ev3.WINDOW, self.image, self.dtb, self.card):
            file.parent.mkdir(parents=True, exist_ok=True)
            file.touch()
        self.card.write_bytes(b"original")
        for name in ("body/transporter/link", "click/link", "config", "window", "course/a1"):
            shutil.copytree(hako.ROOT / name, self.assets / name)
        self.env = dict(EV3_INSTALL=str(self.install), EV3_SESSION=str(self.session),
                        ATHRILL_DEVICE_ROOT=str(self.root), EV3RT_IMAGE=str(self.image),
                        EV3RT_SDCARD=str(self.card))
        env = patch.dict(os.environ, self.env, clear=True)
        env.start()
        self.addCleanup(env.stop)

    def test_blank_card(self):
        card = self.root / "blank.img"
        ev3.blank_card(card)
        self.assertEqual(hashlib.sha256(card.read_bytes()).hexdigest(),
                         "d8655ce1909e997511d39e3fc9e3db48117edb94fb53bc062197a47e86cac95f")

    def test_prepare(self):
        with patch("ev3.socket.socket") as socket:
            a, b = socket.side_effect = [MagicMock(), MagicMock()]
            for sock, port in ((a, 41001), (b, 41002)):
                sock.__enter__.return_value = sock
                sock.getsockname.return_value = ("127.0.0.1", port)
            env = ev3.prepare(self.install, self.session)
            for sock in (a, b):
                sock.bind.assert_called_once_with(("127.0.0.1", 0))
        for link, port in (("link", 41001), ("click", 41002)):
            for name, side in (("udp_in", "local"), ("udp_out", "remote")):
                data = json.loads((self.session / link / f"{name}.json").read_text())
                self.assertEqual(data[side]["port"], port)
        window = json.loads((self.session / "window/window.json").read_text())
        self.assertEqual(window["model"], str(self.assets / "window/model.xml"))
        self.assertEqual(window["endpoint"], str(self.session / "link/receiver.json"))
        self.assertEqual(env["EV3_SEND"], str(self.session / "link/states.json"))
        self.assertEqual(env["EV3_CLICKS"], str(self.session / "click/clicks.json"))
        clicks = json.loads(Path(env["EV3_CLICKS"]).read_text())
        self.assertEqual(clicks, {"endpoint": "click_receiver.json", "record": str(self.session / "clicks.csv")})
        self.assertEqual((self.session / "card.img").read_bytes(), b"original")
        self.assertEqual(env["EV3_COMMANDS"], "0:cargo_finger:effort:0")
        self.assertNotIn("EV3_BUTTONS", env)
        self.assertEqual(env["EV3_PLUGIN"], f"lego%2Cev3-body={self.install / ev3.PLUGIN}")
        self.assertEqual(env["EV3_MANIFEST_PATH"], str(self.assets / "course/a1/manifest.json"))
        self.assertEqual((self.session / "device.txt").read_text(),
                         (self.assets / "config/device.txt").read_text() +
                         "DEVICE_CONFIG_DEVICE_PLUGIN_0 {EV3_PLUGIN}\n"
                         "DEVICE_CONFIG_EV3_MANIFEST {EV3_MANIFEST_PATH}\n"
                         "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS {EV3_COMMANDS}\n"
                         "DEBUG_FUNC_REAL_TIME 1\n"
                         "DEVICE_CONFIG_SCREEN_VNC_PORT 5930\n"
                         "DEVICE_CONFIG_SCREEN_VNC_WAIT 1\n"
                         "DEVICE_CONFIG_BUZZER_FILE tones.csv\n"
                         "DEVICE_CONFIG_BUZZER_WAV tones.wav\n"
                         "DEVICE_CONFIG_BUZZER_SPEAKER 0\n")
        with patch("os.execv") as execute:
            ev3.window(self.install, self.session)
            binary = self.install / ev3.WINDOW
            execute.assert_called_once_with(binary, [binary, self.session / "window/window.json",
                                                      self.session / "click/click_sender.json"])

    def test_special_paths(self):
        install = self.install.rename(self.root / "install,ev3")
        manifest = self.root / "course,1:2.json"
        manifest.touch()
        os.environ.update(EV3_COURSE=str(manifest), EV3_COMMANDS="0:cargo_finger:effort:1")
        env = ev3.prepare(install, self.session, check=True)
        config = (self.session / "device.txt").read_text()
        mapping = config.split("DEVICE_CONFIG_DEVICE_PLUGIN_0 ")[1].splitlines()[0]
        name, plugin = mapping.split("=")
        self.assertEqual(name, "lego%2Cev3-body")
        self.assertIn("install%2Cev3", plugin)
        self.assertEqual((self.session / plugin).resolve(), install / ev3.PLUGIN)
        self.assertEqual(env["EV3_MANIFEST_PATH"], str(manifest))
        self.assertEqual(env["EV3_COMMANDS"], "0:cargo_finger:effort:1")

    def test_replay(self):
        replay = self.root / "saved clicks.csv"
        replay.touch()
        os.environ.update(EV3_SOUND="1", EV3_VNC_PORT="5940")
        with patch("ev3.ports", return_value=(41001, 41002)):
            env = ev3.prepare(self.install, self.session, replay)
        self.assertEqual(json.loads(Path(env["EV3_CLICKS"]).read_text()), {"replay": str(replay)})
        self.assertEqual(env["EV3_BUTTONS"], "6000:centre:down,6150:centre:up")
        config = (self.session / "device.txt").read_text()
        for line in ("DEVICE_CONFIG_BUTTON_EVENTS {EV3_BUTTONS}", "DEVICE_CONFIG_SCREEN_VNC_WAIT 0",
                     "DEVICE_CONFIG_SCREEN_VNC_PORT 5940", "DEVICE_CONFIG_BUZZER_SPEAKER 1"):
            self.assertIn(line, config.splitlines())
        env = ev3.prepare(self.install, self.session, replay, check=True)
        self.assertEqual(env["EV3_COMMANDS"], "0:cargo_finger:effort:0")
        self.assertEqual(env["EV3_BUTTONS"], "3500:centre:down,3650:centre:up")
        self.assertNotIn("EV3_SEND", env)

    def test_check_config(self):
        os.environ.update(EV3_CLICKS="stale", EV3_SEND="stale", EV3_SOUND="1")
        env = ev3.prepare(self.install, self.session, check=True)
        self.assertNotIn("EV3_SEND", env)
        self.assertNotIn("EV3_CLICKS", env)
        self.assertEqual(env["EV3_BUTTONS"], "3500:centre:down,3650:centre:up")
        self.assertEqual(env["EV3_COMMANDS"], "7500:cargo_finger:effort:0.2,50000:cargo_finger:effort:0")
        self.assertEqual((self.session / "device.txt").read_text(),
                         (self.assets / "config/device.txt").read_text() +
                         "DEVICE_CONFIG_DEVICE_PLUGIN_0 {EV3_PLUGIN}\n"
                         "DEVICE_CONFIG_EV3_MANIFEST {EV3_MANIFEST_PATH}\n"
                         "DEVICE_CONFIG_BUTTON_EVENTS {EV3_BUTTONS}\n"
                         "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS {EV3_COMMANDS}\n"
                         "DEVICE_CONFIG_LCD_FILE lcd\n")

    def test_events(self):
        trace = self.root / "trace.csv"
        trace.write_text(TRACE)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            ev3.events(trace)
        self.assertEqual(output.getvalue().splitlines(), [
            "0.001 ('0', '0', 'coast', 'coast') x 0.0000 y 0.0000 yaw 0.000 sonar 0.1234",
            "0.003 ('1', '0', 'drive', 'coast') x 2.0000 y 0.0000 yaw 1.000 sonar 0.1"])

    def test_missing_inputs(self):
        self.image.unlink()
        self.dtb.unlink()
        self.card.unlink()
        os.environ["EV3_COURSE"] = "missing"
        with self.assertRaises(ValueError) as error:
            ev3.prepare(self.install, self.session, self.root / "missing.csv")
        for key in ("EV3RT_IMAGE", "ATHRILL_DEVICE_ROOT", "EV3RT_SDCARD", "EV3_COURSE", "EV3_REPLAY"):
            self.assertIn(key, str(error.exception))
        self.assertFalse(self.session.exists())

    def test_doctor(self):
        config = self.root / "config.json"
        config.write_text('{"sensor_library": null}')
        with self.assertRaises(ValueError) as error:
            hako.doctor(config)
        for key in (*hako.INPUTS, "mujoco_root", "HAKONIWA_SENSOR_LIBRARY", "lib/hakoniwa_sensor_pro.so",
                    "https://github.com/hakoniwalab/hakoniwa-sensor-pro/releases/tag/v1.2.0"):
            self.assertIn(key, str(error.exception))

    def test_check_runs(self):
        fake = f"""import os, sys
from pathlib import Path
assert sys.argv[2:-1] == ["-m", "memory.txt", "-d", "device.txt", "-t", "21000000000"]
assert sys.argv[-1] == os.environ["EV3RT_IMAGE"]
assert "EV3_SEND" not in os.environ
Path("trace.csv").write_text({TRACE!r})
Path("lcd-000000.pgm").write_bytes(b"frame")
print("EXIT for timeout(21000000000).")
sys.exit(1)
"""
        for code, status in ((fake, 0), (fake.replace('b"frame"', 'Path.cwd().name.encode()'), 1),
                             (fake.replace("EXIT for timeout", "early exit"), 1)):
            self.boot.write_text(code)
            result = subprocess.run([sys.executable, ev3.__file__, "check", "--runs", "2"],
                                    capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, status, result.stderr)
            self.assertIn("FAIL" if status else "PASS", result.stdout)
            if not status:
                self.assertEqual(result.stdout.count(hashlib.sha1(TRACE.encode()).hexdigest()), 2)
                self.assertEqual(result.stdout.count("rows 3 LCD pictures 1"), 2)
                self.assertEqual(result.stdout.count("sonar"), 2)

    def test_signal_stops_group(self):
        with patch("ev3.ports", return_value=(41001, 41002)):
            ev3.prepare(self.install, self.session)
        self.boot.write_text("""import subprocess, sys
child = subprocess.Popen([sys.executable, "-c", '''
import signal, time
from pathlib import Path
def stop(*args):
    Path("stopped").touch()
    raise SystemExit
signal.signal(signal.SIGTERM, stop)
Path("ready").touch()
time.sleep(20)
'''])
child.wait()
""")
        with subprocess.Popen([sys.executable, ev3.__file__, "run"], stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, text=True) as process:
            try:
                deadline = time.monotonic() + 5
                while not (self.session / "ready").exists():
                    self.assertLess(time.monotonic(), deadline)
                    time.sleep(0.02)
                process.send_signal(signal.SIGTERM)
                output, error = process.communicate(timeout=6)
                self.assertEqual(process.returncode, 0, error)
                self.assertTrue((self.session / "stopped").exists())
                self.assertIn(str(self.session / "clicks.csv"), output)
            finally:
                if process.poll() is None:
                    process.kill()


if __name__ == "__main__":
    unittest.main()
