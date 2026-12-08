# F1tenth Software

Main executable for the f1tenth car. Right now it starts:

* an **MCAP logger** that records every logged protobuf (plus the JSON config) to `recordings_dir/<n>.mcap`
* a **Foxglove websocket server** (port `foxglove_port`, default 5555) that streams live telemetry, exposes the config as editable parameters, and accepts Twist messages from the teleop panel into the `StateTracker`

## Layout

| Path | What |
| --- | --- |
| `f1tenth_app/` | `main.cpp` and `F1tenthApp`: creates the singletons and runs the main loop |
| `f1tenth_core/` | `MCAPLogger`, `FoxgloveServer`, `StateTracker`, `Telemetry.hpp` (`core::log(...)`), `ProtoRegistry.hpp` |
| `proto/` | our own protobuf messages (`f1tenth_msgs.proto`), compiled with protoc at build time |
| `config/f1tenth_config.json` | runtime params, all exposed in Foxglove |

To log something: `core::log(std::make_shared<SomeProto>(...))` sends it to both the MCAP and Foxglove.
If it's a new proto file, add it to `registered_proto_files()` in `ProtoRegistry.hpp` so it gets a schema.

## Building (Linux/macOS)

### 0. Build the docker image (once)
```bash
docker build -t kkittur/f1tenth_cross_compile .
```

### 1. Enter the container
```bash
docker compose run dev bash
```

### 2. Build
Cross compile for the car (aarch64, statically linked):
```bash
./scripts/build_script.sh
```
The binary lands in `build-arm/f1tenth`. The first run builds all conan dependencies and takes a while; later builds are fast because the conan cache lives in a docker volume.

Build for your own machine instead:
```bash
./scripts/build_script.sh --local
./run_local.sh
```
Then open Foxglove and connect to `ws://localhost:5555`.

### Flags
* `--local`: native build into `build-native/`
* `--clean`: wipe `.venv`, `cmake/` and the build folder first
* `--local-cache-only`: build offline from the conan cache

### 3. Deploy
```bash
CAR_USER=<user> CAR_HOST=<car ip> ./scripts/deploy_script.sh
```
Then on the car: `./f1tenth -c f1tenth_config.json`

## Notes
* If you hit persistent build errors, run `source .venv/bin/activate && conan remove "*"` inside the container.
* On Windows, follow the same WSL2 setup as drivebrain: keep the repo inside the WSL filesystem, not on `C:`.
