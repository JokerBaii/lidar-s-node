# LiDAR-Depth Manual Extrinsic Tuner

Standalone C++ coarse extrinsic calibration tool for the two raw files under
`data/pcd/`: Livox PCD and depth NPY. It is intentionally not wired into the
ROS/colcon workspace.

## Build

From the workspace root:

```bash
cmake -S tools/manual_extrinsic_tuner -B /tmp/manual_extrinsic_tuner_build
cmake --build /tmp/manual_extrinsic_tuner_build
```

## Run

From the workspace root:

```bash
/tmp/manual_extrinsic_tuner_build/manual_extrinsic_tuner
```

Defaults:

- LiDAR: `data/pcd/livox_raw_single_frame_20260512_124617.pcd`
- Raw depth image: `data/pcd/depth_20260510_125751.npy`
- Save path: `data/fused/camera_to_livox_manual.yaml`
- Profile: fixed `camera_optical_to_livox_y_right`

The tool generates the camera cloud from the raw depth NPY each run. The
matching views compare:

- orange: raw LiDAR PCD
- blue: raw depth NPY projected to camera points, then transformed by sliders
- green: depth points that currently land near LiDAR within the 10 cm match grid

Useful overrides:

```bash
/tmp/manual_extrinsic_tuner_build/manual_extrinsic_tuner \
  --lidar-pcd data/pcd/livox_raw_single_frame_20260512_124617.pcd \
  --depth-npy data/pcd/depth_20260510_125751.npy \
  --output-yaml data/fused/camera_to_livox_manual.yaml
```

If you already know camera intrinsics, pass them explicitly:

```bash
/tmp/manual_extrinsic_tuner_build/manual_extrinsic_tuner \
  --depth-npy data/pcd/depth_20260510_125751.npy \
  --fx 579.614 --fy 579.614 --cx 316.897 --cy 230.995
```

Without explicit intrinsics, the tool uses the documented Astra Pro Plus FOV
fallback. `--intrinsics-ply` still exists only as an explicit diagnostic option;
it is not used by default.

## Controls

- Drag sliders: update XY/XZ views in real time; matched depth points turn green.
- `Reset`: set `tx ty tz roll pitch yaw` to zero.
- `Coarse/Fine`: switch slider ranges and steps.
- `Evaluate`: compute median NN, p90 NN, within 10 cm, and shared voxels.
- `Run ICP`: run local ROI ICP from the current pose and update sliders.
- `Save`: write YAML and print the final 4x4 `lidar_T_camera` matrix.

Keyboard shortcuts: `r` reset, `m` mode, `e` evaluate, `i` ICP, `s` save,
`q` or `Esc` quit.
