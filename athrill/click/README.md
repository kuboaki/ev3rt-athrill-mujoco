# EV3 transporter clicks

The EV3 transporter library combines the embedded Runtime with sensors, state
publication and click input. The transporter manifest registers the cargo mirror
and `EV3_CLICKS` enables its controller.

## Build and test

The sources of the Robot Runtime, hakoniwa-mujoco-robots (with `SetPickCallback` in its viewer) and hakoniwa-sensor-adapter
are needed, and the installed hakoniwa-pdu-endpoint.

```sh
build=build
cmake -S . -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DHAKONIWA_ROBOT_RUNTIME_ROOT=<source> \
  -DHAKONIWA_MUJOCO_ROBOTS_ROOT=<source> -DHAKONIWA_SENSOR_ADAPTER_ROOT=<source> \
  -DHAKONIWA_PDU_TYPES_DIR=<hakoniwa-pdu-registry>/pdu/types -DMUJOCO_ROOT=<MuJoCo SDK> \
  -DCMAKE_PREFIX_PATH=<prefix of hakoniwa-pdu-endpoint> -DEV3_MANIFEST=<manifest of the transporter>
cmake --build "$build" --target ev3_world test_cargo ev3-robot-window -j4
ctest --test-dir "$build" --output-on-failure
```

`EV3_MANIFEST` enables the physics and loopback UDP tests. The library needs
OpenGL on macOS or EGL on Linux for the offscreen camera. The window also needs GLFW.

Set `EV3_CLICK_WINDOW=OFF` for a build without the window. The install rules
put the library in `lib`, the window in `bin` and the link files in `share/ev3-click`.

## Run

Use the built `libhakoniwa_robot_runtime` in the embedded host. Each create uses
the [Sensor Adapter implementation loader](https://github.com/hakoniwalab/hakoniwa-sensor-adapter/blob/main/docs/spec/implementation-loader.md)
for the linked reference sensors and the libraries in `sensor-libraries.json`
beside each `sensor_instances` config. The Runtime registers each sensor table
once per process and rejects a different table with the same name. Serialize
calls on each handle. The camera draws on the stepping thread and releases its
graphics resources at destruction.

Leave `EV3_CLICKS` unset or empty for standard Runtime behavior. To enable clicks,
point it to a JSON file before starting the host. Paths in that file are
relative to its directory.

For live clicks, save this as `clicks.json` beside the source `link` directory.

```json
{"endpoint": "link/click_receiver.json", "record": "clicks.csv"}
```

Set `EV3_CLICKS=clicks.json` for the host. To send positions, set
`EV3_SEND=../body/transporter/link/states.json` before creating the Runtime.
See the [Runtime state publishers](https://github.com/hakoniwalab/hakoniwa-robot-runtime/blob/main/docs/state-publishers.md)
for the configuration and the CMake function used by this build.
Leave `EV3_SEND` unset or empty to disable publication. Run the window
from this directory.

```sh
"$build/ev3-robot-window" ../window/window.json link/click_sender.json
```

Omit `record` to run without logging. Recording replaces the CSV at startup
and flushes each consumed click. Use a new recording for each simulation run.
For replay, point `EV3_CLICKS` to a file containing `{"replay":"clicks.csv"}`.

```csv
time_usec,frame,x,y,z
500000,ev3,-0.0507,0.068,0.14
2000000,cargo,0,0,0
2100000,world,0.3,0.6,0
```

Times are strictly increasing simulation microseconds. Coordinates are metres
in the named frame. The Runtime polls once per step call, so align replay
times with the start of each batch when using multiple physics steps per call.

## Composition

`create.cpp` supplies `RuntimeParts` to `embedded::create`. Build the click
sources with the Runtime's feature definitions and public headers. The EV3
library supplies the C entry point in place of `HAKO_RUNTIME_EMBEDDED_CREATE_SOURCE`.
