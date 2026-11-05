# Current sentry protocol compatibility

Checked against the deployed RM2027-sentry-ws CH343 protocol and
`auto_aim_interfaces/msg/SentryGimbalCommand.msg` on 2026-11-05.

The 0xB8 command now includes `float forced_main_yaw_target` immediately after
`main_yaw_target`. Payload length is 28 bytes; complete packed frame is 35 bytes.
The header CRC and full-frame CRC continue to use the existing CRC16 functions.
The 0xA7 sentry feedback remains 37 bytes and requires no wire-layout change.

TEST-RV has no navigation forced-heading input. It sends quiet NaN for the new
field, matching the navigation publisher's no-override convention. Zero would
mean an actual heading and is intentionally not used. Existing main-yaw logic,
shoot modes (0 idle, 1 follow, 2 fire), and shooting frequency remain unchanged.

## Build on this server

```bash
cd /home/enterprize/sim_dev/TEST-RV
source /opt/ros/jazzy/setup.bash
cmake -S . -B build \
  -DOpenVINO_DIR=/home/enterprize/sim_dev/RM2027-sentry-ws/build/vision-deps/packages/openvino/cmake
cmake --build build --target sentry_bp sentry_protocol_test -j2
ctest --test-dir build --output-on-failure -R sentry_protocol
./build/sentry_bp --help
```

`sentry_bp` / `sentry_bp_debug` use SentrySerialDriver. Other legacy sentry
executables use different I/O and are not silently redirected. This standalone
program expects hardware camera/serial devices: deployment does not replace the
running ROS vision stack or connect it to simulation images. Physical serial
communication still needs testing on the lower controller.

## ROS simulation frontend

The optional `sentry_sim` target connects real simulator images to this project's
traditional Detector/Tracker/Aimer/Shooter; it does not open hardware devices.
Source the navigation workspace, configure with `-DBUILD_SIM_ADAPTER=ON`, and build
`sentry_sim`. `scripts/start_sim.sh` reads live CameraInfo and launches this node
with the canonical tunnel URDF, isolated TF and `use_sim_time=true`.
For exclusive switching use `sim_dev/scripts/start_vision_test_rv.sh` instead of
starting this low-level launcher beside another vision stack.

Simulation calibration is generated in `build/sentry_sim.yaml`; hardware files
are not overwritten. Exposure timestamps and prediction use simulation time.
The optional Aimer processing-time/muzzle arguments preserve original defaults
for existing hardware callers. `sim_aimer_test` checks time-origin invariance and
noncoaxial muzzle translation; run it after generating the simulation config.

## Main-yaw IMU attitude integration

The canonical tunnel URDF contains `main_gimbal_imu_link`, fixed to
`main_gimbal_link`; `main_imu_xyz` and `main_imu_rpy` are independent installation
parameters (default zero, metres/radians). SensorManager publishes
`/sim/main_gimbal/imu` at 500 Hz simulation time, with SI acceleration and an
ideal simulated AHRS orientation. This is separate from the Livox g-unit streams.

TEST-RV interpolates this quaternion at the image exposure stamp, removes the
IMU mounting rotation, and composes the actual small yaw AND pitch encoder TF
from the canonical URDF. `/test_rv/barrel_attitude` exposes the resulting barrel
orientation in `sim_world` with the same exposure stamp. The solver uses
gravity-aligned axes; aim commands are transformed back into the motor mounting
frame, including the reachability and firing-alignment checks. Missing/stale IMU
or TF produces idle commands. IMU callbacks run separately from image processing.

This change does not implement AHRS estimation/noise or compensate translation
of the moving main-gimbal origin in the outpost tracker. It is not a moving-shot
accuracy acceptance. The original RV backend is not converted to this new input.

Validation: tilted-gravity sensor and lifecycle tests (9 passed); protocol,
ballistics and attitude CTests (3 passed). Live 12-second observer received 5149
IMU messages (~499.7 Hz simulation time) and matched 254 barrel poses against
IMU plus encoder TF, maximum angular difference 2.1e-14 degrees. This verifies
composition, not independent physical calibration or hit rate.
