# WAM teleop data collection

Link two 7-DOF WAMs over UDP and record both arms, the Robotiq gripper, and a camera.

## Install and build

Install CMake 3.15+, a C++14 compiler, Boost (Filesystem, System, and Thread), and WAM-compatible libbarrett. For recording and playback, install Python 3, OpenCV, and NumPy. For a FLIR camera, install the Linux [Spinnaker C++ SDK](https://www.teledynevisionsolutions.com/support/support-center/software-firmware-downloads/) before building. CMake fetches yaml-cpp 0.8 if needed.

From the project root, build and install the patched Robotiq library separately. Use these commands for a fresh libgripper checkout.

```bash
git clone --branch robotiq https://github.com/dmiller12/libgripper.git ../libgripper
git -C ../libgripper checkout 2ddb4c7413009d2cbaa36c1b7c9ed81076d02df0
git -C ../libgripper apply "$PWD/patches/libgripper-robotiq.patch"
cmake -S ../libgripper/libgripper -B ../libgripper/build \
  -DCMAKE_INSTALL_PREFIX="$(realpath ../libgripper)/install"
cmake --build ../libgripper/build --target gripper --parallel
cmake --install ../libgripper/build

cmake -S . -B build -DCMAKE_PREFIX_PATH="$(realpath ../libgripper/install)"
cmake --build build --parallel
```

Grant your Linux account `dialout` access for the Robotiq USB-to-RS-485 adapter and `flirimaging` access for the FLIR camera, then log in again.

## Run teleop

Confirm the arm profiles, calibration, and sync poses before linking. Zeus uses `can1` and SLAX uses `can0`. For PEAK PCI setup, run `scripts/can_init_pci.sh` with both controllers stopped. Pair the Bluetooth joystick and check its device path and the Robotiq serial path in [teleop_config.yaml](config/teleop_config.yaml).

Run these from the project root in separate terminals.

```bash
# Leader
source scripts/setup_leader.sh && ./build/leader

# Follower
source scripts/setup_follower.sh && ./build/follower
```

Follow the normal pendant procedure. Type `l` + Enter in both terminals to move to the sync poses, then press Enter at both link prompts. Once linked, release both joystick buttons. **L1 opens** and **L2 closes** the gripper. Type `l` to unlink or `x` to exit.

## Record and review

Close the camera preview before recording. In a third terminal, run the recorder.

```bash
python3 recorder/record.py --task pick_and_place --camera-backend flir --camera auto
```

Use `./build/flir_capture --list` to find the serial if several FLIR cameras are connected. For V4L2, use `--camera-backend v4l2 --camera /dev/video0`.

With both arms linked and both streams live, press **`r` + Enter** in the recorder to start. Use `s` to save, `d` to discard, and `q` to quit. Saved episodes in `episodes/` use timestamps in nanoseconds from episode start.

- `state.csv` stores robot and gripper samples. `frames.csv` stores camera timestamps and paths to the JPEGs in `images/`.
- `timeline.csv` has one row for each timestamp in either stream. `frame_row` and `state_row` give the latest observations at or before that timestamp as zero-based row indices. A stream's index stays blank until its first observation, then carries forward until the next update. For an arbitrary time, use the last timeline row at or before it.
- `frame_state.csv` gives the latest state at or before each camera frame. Its signed `state_minus_frame_ns` is zero or negative. The match is blank if state has yet to arrive or is older than `--max-skew-ms` (20 ms by default). The full timeline carries the last observation through gaps, so use the original timestamps to measure its age.

Regenerate the alignment files and match statistics for an older episode with `python3 recorder/alignment.py episodes/<episode>`.

- **Saved episode** — run `python3 visualizer/view.py` and open [localhost:8766](http://127.0.0.1:8766). Pass an episode directory to select a capture.
- **Live camera** — run `python3 recorder/preview.py` and open [localhost:8765](http://127.0.0.1:8765).

For remote VS Code, forward the corresponding port in the Ports panel.

Teleop is based on [wam_teleop](https://github.com/sergey-khl/wam_teleop/tree/2fc87b67a873cb5619df3b1ec89c8251f2ace116).
