#!/usr/bin/env python3
"""Build and install the EV3 world and its sensor libraries."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SHARE = "share/ev3rt-athrill-mujoco"
MANIFEST = "athrill/course/a1/manifest.json"
LIBRARIES = "athrill/body/transporter/libraries"
ASSETS = ("body", "course", "window", "click/link", "config", "clicks")
MODELS = ("robot.xml", "meshes", "course/a1.png")
INPUTS = {
    "robot_runtime": ("HAKO_ROBOT_RUNTIME_SOURCE", "MUJOCO_VERSION.txt", "CMakeLists.txt",
                      "cmake/HakoniwaRobotRuntimeStatePublishers.cmake"),
    "mujoco_robots": ("HAKONIWA_MUJOCO_ROBOTS_ROOT", "src/physics/CMakeLists.txt",
                      "src/mujoco-common/CMakeLists.txt", "thirdparty/nolman/single_include/nlohmann/json.hpp"),
    "sensor_adapter": ("HAKONIWA_SENSOR_ADAPTER_ROOT", "cmake/HakoniwaSensorAdapterImplementationLibrary.cmake",
                       "include/hakoniwa/sensor_adapter/touch_sensor_adapter.hpp",
                       "src/host/implementation_loader.cpp", "src/reference/reference_implementation.cpp"),
    "sensor_adapter_airsim": ("HAKONIWA_SENSOR_ADAPTER_AIRSIM_ROOT", "CMakeLists.txt", "src/airsim_implementation.cpp"),
    "pdu_types": ("HAKONIWA_PDU_REGISTRY_ROOT", "sensor_msgs/pdu_cpptype_conv_JointState.hpp",
                  "sensor_msgs/pdu_cpptype_conv_MultiDOFJointState.hpp",
                  "geometry_msgs/pdu_cpptype_conv_PointStamped.hpp"),
    "endpoint_prefix": ("FOUNDATION_INSTALL", "lib/cmake/hakoniwa_pdu_endpoint/hakoniwa_pdu_endpointConfig.cmake"),
}


def doctor(config):
    data = json.loads(config.read_text())
    if not isinstance(data, dict):
        raise ValueError("Set --config to an expanded EV3 JSON object.")
    paths = {key: Path(value).expanduser().resolve() for key, value in data.items()
             if isinstance(value, str) and value.strip()}
    missing = []
    for key, (variable, *files) in INPUTS.items():
        if key not in paths:
            missing.append(f"Set {key} in --config ({variable}).")
            continue
        for name in files:
            path = paths[key] / name
            if not path.is_file():
                missing.append(f"Missing {path}. Set {key} ({variable}).")

    version_file = paths["robot_runtime"] / "MUJOCO_VERSION.txt" if "robot_runtime" in paths else None
    version = version_file.read_text().strip() if version_file and version_file.is_file() else ""
    if not version or "mujoco_root" not in paths:
        missing.append("Set mujoco_root to the Foundation mujoco directory and check MUJOCO_VERSION.txt.")
    else:
        sdk = paths["mujoco_root"] / f"mujoco-{version}"
        library = f"libmujoco.{version}.dylib" if sys.platform == "darwin" else f"libmujoco.so.{version}"
        for name in ("include/mujoco/mujoco.h", f"lib/{library}"):
            if not (sdk / name).is_file():
                missing.append(f"Missing {sdk / name}. Set mujoco_root or prepare the Foundation SDK.")
        paths["mujoco_root"] = sdk

    if "sensor_library" not in paths or not paths["sensor_library"].is_file():
        missing.append("Set HAKONIWA_SENSOR_LIBRARY to lib/hakoniwa_sensor_pro.so from "
                       "https://github.com/hakoniwalab/hakoniwa-sensor-pro/releases/tag/v1.2.0")
    for tool in ("cmake", "ctest"):
        if not shutil.which(tool):
            missing.append(f"Add {tool} to PATH.")
    files = ("course/a1/manifest.json", "course/a1/model.xml", "body/transporter/sensor-libraries.json",
             "body/transporter/link/states.json", "click/link/click_sender.json", "click/link/click_receiver.json",
             "window/window.json", "window/model.xml", "config/device.txt", "config/memory.txt",
             "click/CMakeLists.txt", "body/transporter/CMakeLists.txt")
    for path in [*(ROOT / name for name in (*ASSETS, *files)), *(ROOT.parent / "mujoco" / name for name in MODELS)]:
        if not path.exists():
            missing.append(f"Missing {path}. Check the EV3_DEMO_ROOT checkout.")
    if missing:
        raise ValueError("\n".join(missing))
    return paths


def replace_tree(destination, populate):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        tree = Path(temp) / "tree"
        populate(tree)
        if destination.exists():
            shutil.rmtree(destination)
        tree.rename(destination)


def stage(tree):
    for name in ASSETS:
        shutil.copytree(ROOT / name, tree / "athrill" / name,
                        ignore=shutil.ignore_patterns("CMakeLists.txt", "libraries", "__pycache__"))
    for name in MODELS:
        source = ROOT.parent / "mujoco" / name
        target = tree / "mujoco" / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if source.is_dir():
            shutil.copytree(source, target)
        else:
            shutil.copy2(source, target)


def configure(build, paths):
    replace_tree(build / "stage", stage)
    common = ["cmake", "--fresh", "-DCMAKE_BUILD_TYPE=Release",
              f"-DHAKONIWA_SENSOR_ADAPTER_ROOT={paths['sensor_adapter']}"]
    subprocess.run([*common, "-S", ROOT / "body/transporter", "-B", build / "transporter",
                    f"-DHAKONIWA_SENSOR_ADAPTER_AIRSIM_ROOT={paths['sensor_adapter_airsim']}",
                    f"-DHAKONIWA_SENSOR_LIBRARY={paths['sensor_library']}",
                    f"-DEV3_LIBRARIES_DIR={build / 'stage' / LIBRARIES}"], check=True)
    subprocess.run([*common, "-S", ROOT / "click", "-B", build / "click",
                    f"-DHAKONIWA_ROBOT_RUNTIME_ROOT={paths['robot_runtime']}",
                    f"-DHAKONIWA_MUJOCO_ROBOTS_ROOT={paths['mujoco_robots']}",
                    f"-DHAKONIWA_PDU_TYPES_DIR={paths['pdu_types']}",
                    f"-DMUJOCO_ROOT={paths['mujoco_root']}",
                    f"-DCMAKE_PREFIX_PATH={paths['endpoint_prefix']}",
                    f"-DEV3_MANIFEST={build / 'stage' / MANIFEST}",
                    f"-DPython3_EXECUTABLE={sys.executable}", "-DBUILD_TESTING=ON"], check=True)


def install(build, prefix):
    tree = build / "stage"
    for name in (MANIFEST, f"{LIBRARIES}/airsim.so", f"{LIBRARIES}/hakoniwa.so"):
        if not (tree / name).is_file():
            raise ValueError(f"Missing {tree / name}. Run configure and build first.")
    # The click composition intentionally replaces the standard libhakoniwa_robot_runtime in this prefix.
    subprocess.run(["cmake", "--install", build / "click", "--config", "Release", "--prefix", prefix], check=True)
    replace_tree(prefix / SHARE, lambda target: shutil.copytree(tree, target))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("doctor", "configure", "build", "test", "install"))
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--build-dir", type=Path, required=True)
    parser.add_argument("--install-dir", type=Path, required=True)
    args = parser.parse_args()
    build = args.build_dir.resolve()
    paths = doctor(args.config)
    if args.operation == "doctor":
        print("OK")
    elif args.operation == "configure":
        configure(build, paths)
    else:
        for name in ("transporter", "click"):
            if not (build / name / "CMakeCache.txt").is_file():
                raise ValueError(f"Missing {build / name}/CMakeCache.txt. Run configure first.")
        if args.operation == "build":
            for name, targets in (("transporter", ["airsim_library"]),
                                  ("click", ["ev3_world", "ev3-robot-window", "test_cargo"])):
                subprocess.run(["cmake", "--build", build / name, "--config", "Release",
                                "--parallel", "--target", *targets], check=True)
        elif args.operation == "test":
            subprocess.run(["ctest", "--test-dir", build / "click", "-C", "Release",
                            "--output-on-failure", "--no-tests=error"], check=True)
        else:
            install(build, args.install_dir.resolve())


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
