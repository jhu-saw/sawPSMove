# NVIDIA Newton patient cart with PSMove console

This directory contains integration files connecting the three-PSM
NVIDIA Newton patient cart to a PlayStation Move surgeon console with desktop stereo display.

- `ECM_PSM1_PSM2_PSM3.yaml` provides PSM1, PSM2, PSM3, and ECM through ROS;
- `system-PSMove-Newton.json` imports those four ROS arms into `dvrk_system` and obtains MTML, MTMR, and console inputs from PSMove;
- `dvrk-console-overlay.json` consumes the raw ECM image from
  `@dvrk:simulator:stereo_source` via Unix-FD / memfd zero-copy transport, adds the standard dVRK console overlay, and renders it directly to the desktop stereo display window (`side_by_side`).

## Run

Connect and pair the PSMove controllers, then launch the patient cart and console:

```bash
source ~/wss/dvrk/.venv-newton/bin/activate
source ~/wss/dvrk/install/setup.bash
ros2 launch ps_move psmove_newton.launch.py
```

Override headless mode or select an exercise scene (`tray_cubes.yaml` by default, `peg_board_ring.yaml`, or `peg_board_CUHK.yaml`) when needed:

```bash
ros2 launch ps_move psmove_newton.launch.py \
  scene:=peg_board_ring.yaml \
  headless:=false
```

Add `rqt:=true` to start the dVRK Console widget, CRTK Arm panels, and the diagnostics panel:

```bash
ros2 launch ps_move psmove_newton.launch.py rqt:=true
```
