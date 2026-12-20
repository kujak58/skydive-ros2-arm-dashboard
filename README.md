# skydive-ros2-arm-dashboard

English | [日本語](README.ja.md)

A browser dashboard (SKYDIVE) for the Seeed reBot Arm B601-DM with its stock gripper.
The robot side runs in Docker on a Jetson (or a Linux PC, or WSL); you only open the page in a browser, from a Mac or anything else.
It is built so that a computer-use AI agent, looking at the page, can pick things up by pressing its buttons.

![A computer-use agent picks up the banana from the dashboard](docs/demo.gif)

*A computer-use agent picks up the banana and puts it in the taped area, from the dashboard (sped up 20×). The full video, with the red ball and the blue box after it (10×):*

https://github.com/user-attachments/assets/cef651a9-63ae-4088-b327-710aee3830f1

> **Caution**: this software moves a real arm. Before moving it, make sure there are no people and nothing breakable within its reach. rosbridge has no authentication (see "The dashboard"). No warranty (LICENSE).

## Getting started

From a PC holding this repository, the sources are sent to the Jetson over ssh and run in Docker. The Jetson needs only Docker.
Replace `my-jetson` with your Jetson's ssh host name (a name from `~/.ssh/config` works too).

```sh
# 1. Send the sources to the Jetson and build the Docker image (about 10 minutes the first time)
scripts/b601.sh my-jetson build

# 2. Start (on a real B601-DM, sag_correction:=true is recommended: see "Sag correction")
scripts/b601.sh my-jetson up sag_correction:=true

# 3. Open it in a browser (over the LAN or Tailscale)
open http://my-jetson:9080
```

The first time, open **SETTINGS** → SERIAL PORT on the dashboard, choose the arm's USB-CAN adapter (`by-id/usb-HDSC_CDC_Device_...`) and press **CONNECT**. The port is remembered: from then on the arm connects when it starts.

The page and the camera streams are both served by the container on the Jetson. Nothing is installed on the Mac. The address is the Jetson's host name or IP (`http://<Jetson's IP>:9080` on a LAN; on Tailscale its Tailscale name or `100.x.y.z`).

To stop: `scripts/b601.sh my-jetson down` (the arm goes to REST, then torque off).

`build` fetches Seeed's URDF from GitHub on the PC running the script and sends it along, so the Jetson's network does not need to reach GitHub. When you run `scripts/b601.sh local build` on the Jetson itself, the Jetson needs GitHub; if it cannot reach it, run `build` from a PC, or copy the PC's `third_party/seeed` into the Jetson's copy of the repository.

To try it without the robot, simulate the arm and the cameras:

```sh
scripts/b601.sh local build
scripts/b601.sh local up mock:=true sim_cameras:=true
open http://localhost:9080
```

## The dashboard

![](docs/dashboard.png)

- Before moving: **SETTINGS** (bottom right) → ROBOT → **TORQUE ON** → **READY** (the ready pose). The torque and pose buttons are only inside SETTINGS, so that an AI does not press them by accident. While the arm cannot move, the SETTINGS button gets a thick border.
- **YOU SHOULD MOVE / WAIT (DO NOT MOVE)** (under INSTRUCTION): each press switches between a green MOVE and a red WAIT. It is a sign for the AI watching the page (Skydive) and sends nothing. Each browser remembers it; it starts at WAIT. While you write in INSTRUCTION (the cursor is in the box) it shows WAIT, and goes back (to MOVE, if it was MOVE) when you leave the box.
- **TASK DONE? …** (under the sign): tells the agent, when it is done, to wait about 10 s, read INSTRUCTION again and carry on if it changed. When INSTRUCTION is changed from another screen, `UPDATED <time>` appears at its top right.
- **Clock** (top right): the time on the computer showing the page. REFUSED boxes show the time of the refusal too.
- **MOVE / GRIPPER ANGLE (EASY mode, the default)**: each press moves the tool (the gripper's tip) one step. A step is 5 / 20 / 50 mm for MOVE and 1 / 5 / 15° for GRIPPER ANGLE (20 mm and 5° at first). Moving the arm and turning the wrist are separate (`skydive_b601/arm_frame.py`).
  - FORWARD / BACK: level, along the arm. UP / DOWN: straight up and down. Both keep the gripper's tilt.
  - LEFT / RIGHT: straight across the arm. The gripper turns with the arm (still pointing along it), so the wrist does not turn back.
  - TILT DOWN / UP: turns the wrist (J4) alone, pointing the gripper down or up. The fingertips go down or up with it and are not brought back (the next step goes down anyway); check the height on the SIDE camera. TWIST CCW / CW: turns the gripper about its own pointing direction (counter-clockwise / clockwise seen from behind the gripper; J6 alone on the B601).
  - The TILT / TWIST readout: how many degrees the gripper points below level, and how far it is twisted from the level pose (including the sag with `sag_correction:=true`).
- **TRANSLATE / ROTATE (TRADITIONAL mode, `control_mode:=traditional`)**: the earlier controls. Directions are **as seen from behind the robot (from the robot's camera)** (TRANSLATE: BACK / FORWARD, LEFT / RIGHT, DOWN / UP. ROTATE: ROLL − / +, PITCH DOWN / UP, YAW LEFT / RIGHT). Steps are in the robot base's frame (+X forward, +Y the robot's left, +Z up); rotations are about the base's axes, centred on the tool point. The gripper's orientation is held fixed in the room, so LEFT / RIGHT turn the wrist back too.
- In both modes the joints' speeds are matched so that they arrive together. J2 and J3, carrying the arm's weight, follow their goals late, so the wrist (J4) waits for them by as much and the gripper keeps its angle while moving (`wrist_stabilize`).
- **REFUSED**: a refused step (out of reach, near a singularity, a collision in the URDF, ...) is shown large in a red box under GRIP in the right panel, with what was refused and why (it goes at the next action).
- **GRIP**: ◀ −20 / −5 / −2 / +2 / +5 / +20 ▶ narrow or widen the jaw by that many mm from the current JAW (the object's width, when holding one). Left narrows, right widens (as the slider). Presses within 1.5 s add up from the previous target. The slider sets the opening too. There are no fully close / fully open buttons (closing all the way squashed soft things like a banana). Gripping stops at a low force.
- **STOP** (bottom right, beside SETTINGS): stops the motion and holds where it is. It glows red while the arm moves. The bottom right reads "HUMAN OPERATOR ONLY — AGENTS: DO NOT TOUCH" for AIs.
- **INSTRUCTION** (top right): where the instruction is written. Kept in the browser and also published on ROS `/skydive/instruction` (`std_msgs/String`). On a first visit it holds "Pick up the banana and put it in the area outlined with black tape." (once you change or clear it, that browser keeps yours).
- **SETTINGS**: on the left, ROBOT (takes effect at once: serial port CONNECT / DISCONNECT, TORQUE ON / OFF, READY / REST, USB cameras). On the right, DISPLAY (saved with APPLY: the cameras to show (ROS image topics, up to four) and their roles (WRIST, SIDE, ...; shown at the top left of each camera view), the robot's namespace). **TORQUE OFF** drops the arm: go to REST first. The port can be switched only with torque off. After a fault, CONNECT again to recover.
- **SIDE camera**: a camera with the role SIDE shows TOOL Z (the fingertips' height above the table, mm), "GOING LOW IS SAFE: THE ARM STOPS AT THE TABLE" and "IF YOU SEE THE OBJECT HERE, CHECK THE FINGERS OVERLAP IT WELL (PAST ITS MIDDLE) BEFORE GRIPPING" (agents, afraid of hitting the table, closed the gripper too high and the fingers slipped off the object; assumes the table is level with the bottom of the base; on a B601-DM with `sag_correction:=true`). A step refused for reaching the table also says that the arm never goes into the table, so it is safe, and to come closer in 5 mm steps or close the gripper there.
- **WRIST camera**: a camera with the role WRIST shows JAW (the opening between the fingers, mm), "BEFORE GRIPPING: CHECK ON THE OTHER CAMERAS THAT THE FINGERS OVERLAP THE OBJECT" and "GRIP FIRMLY: CLOSE IN −2 / −5 MM STEPS UNTIL THE SOFT FINGERTIPS CLEARLY BEND ON THE OBJECT". For how firmly to grip, the fingertips bending in the picture proved more reliable than any number.

USB cameras on the robot's computer are listed in SETTINGS → USB CAMERAS; tick one to start it and show it (`/camera0/image_raw`, ...). Cameras are told apart by **the USB port they are plugged into** (`/dev/v4l/by-path`; the list shows the port, e.g. "5MP USB Camera · USB 2.2.4"), because cameras of the same model can even share a serial number, so by-id cannot tell them apart. The chosen cameras are remembered: on the next start, the same ports come up under the same topic names. An unplugged camera is stopped and restarts when plugged into the same port again. After adding a camera, press REFRESH in USB CAMERAS and tick it. Other ROS cameras appear in DISPLAY → CAMERAS too, if their topics are visible (same ROS_DOMAIN_ID).

> rosbridge has no authentication: anyone who can connect can move the arm. To listen on Tailscale only: `up address:=<Tailscale IP>`.

## Running on WSL

Clone this repository into WSL's Ubuntu and run it the same way with `local`. Pass the USB-CAN adapter from Windows to WSL with [usbipd-win](https://github.com/dorssel/usbipd-win) (`usbipd bind --busid <ID>`, `usbipd attach --wsl --busid <ID>`). To reach it from a Mac, running Tailscale inside WSL is the easiest.

## Letting an AI agent operate it

The prompt for the agent (one fixed paragraph) and what the person prepares are in [docs/AGENT.md](docs/AGENT.md). The task goes in the INSTRUCTION box, and the advice is written where the agent looks (text on the camera views, notes under the buttons, reasons for refusals), so the prompt stays the same from task to task.

## Other robots

Only the driver is specific to the B601-DM. The dashboard and the jog (one step of the tool) are built to work with other ROS 2 robot arms too (not yet tried on any other arm).

- **Usable as is**: the dashboard page; the jog (kinematics, limits, speeds and poses from a URDF and a YAML in the same form as `config/b601_dm.yaml`); the self-collision check with the URDF's collision shapes; the cameras; the agent-facing text and the prompt in [docs/AGENT.md](docs/AGENT.md).
- **What you provide**: a driver speaking the names in "ROS 2 API" below (`joint_states`, `joint_command`, `arm_status`, `enable_torque` / `disable_torque`, `move_to_pose`, ...; `gripper_command` for a gripper). The driver here (`skydive_b601`) is made for Damiao motors and the B601-DM.
- **Current assumptions**: six joints named `joint1` to `joint6`. EASY mode takes `joint1` as the base's vertical axis and `joint4` as the wrist's up / down (TILT); the wrist stabilizer (`wrist_stabilize`) finds the joints parallel to `joint4` in the URDF. The sag correction's (`sag_correction`) rates were measured on a B601-DM (off by default).

## Details

<details><summary>scripts/b601.sh commands</summary>

`scripts/b601.sh <local|ssh host> <command>`. For an ssh host, the sources are copied to `~/skydive_b601_demo` there first.

| Command | What it does |
| --- | --- |
| `build` | build the image `skydive-b601:jazzy`; again after every source change (the dependency layers are cached) |
| `up [launch args]` | start the container `skydive-b601` in the background. `port:=...` gives the port (else the last one used) |
| `down` | stop (REST first, then torque off) |
| `urls` | the dashboard's addresses (also shown by `up`) |
| `logs` / `shell` / `exec CMD` | its log, a shell, a command (e.g. `exec ros2 topic list`) |
| `test` | the tests |
| `ports` | the serial adapters (also in SETTINGS) |

Launch arguments: `port`, `mock`, `sim_cameras`, `cameras`, `address`, `enable_torque_on_start`, `sag_correction`, `control_mode` (`easy` by default; the earlier controls are `traditional`), `wrist_stabilize` (default `true`: J4's goal is shifted by how far J2 and J3 are behind theirs, under the arm's weight, keeping the wrist's angle while moving; at most 20°; `false` turns it off). Ports: dashboard 9080, camera streams 9081, rosbridge 9090. The last serial port and USB cameras are kept in the Docker volume `skydive-b601-state`. `cameras:=/dev/video0,...` chooses the cameras at start.

</details>

<details><summary>ROS 2 API (namespace /b601)</summary>

| Name | Type | What |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/JointState` | joint1–6, gripper (rad), the URDF's fingers finger_left / right (m) |
| `joint_command` (in) | `sensor_msgs/JointState` | rad; with names, only some of the joints |
| `gripper_command` (in) | `std_msgs/Float64` | opening, 0 (closed) to 1 (fully open) |
| `arm_status` | `skydive_b601_interfaces/ArmStatus` | connection (port), torque, fault, warnings, ... |
| `tool_pose` | `geometry_msgs/PoseStamped` | the tool's (end_link) position and orientation (base_link) |
| `jog_active` | `std_msgs/Bool` | a step is under way |
| `list_ports` | `skydive_b601_interfaces/ListPorts` | serial adapters, the port in use and the last one |
| `connect` / `disconnect` | `skydive_b601_interfaces/Connect` / `std_srvs/Trigger` | open a port (also to switch, or to recover from a fault) / close it; refused with torque on |
| `enable_torque` / `disable_torque` | `std_srvs/Trigger` | torque on (holds where it is) / off (the arm drops) |
| `move_to_pose` | `skydive_b601_interfaces/MoveToPose` | to a pose in the YAML (`rest`, `ready`) |
| `jog` | `skydive_b601_interfaces/Jog` | one step of the tool (m, rotation vector rad) |
| `jog_stop` | `std_srvs/Trigger` | drop the rest of the step and hold |
| `gripper_open` / `gripper_close` | `std_srvs/Trigger` | open the gripper fully / close it |
| `gripper_set_zero` | `std_srvs/Trigger` | torque off only: make the gripper's current position 0 (kept in `offsets.json`, not written to the motor) |
| `/skydive/list_cameras` | `skydive_b601_interfaces/ListCameras` | the robot computer's video devices and the cameras running |
| `/skydive/set_cameras` | `skydive_b601_interfaces/SetCameras` | run the cameras on exactly these devices (stop the others); kept for the next start |

</details>

<details><summary>Sag correction (sag_correction)</summary>

On the B601-DM, the arm's weight makes what lies **beyond the motors' encoders** (gearbox backlash, the links bending) sag. The motors read the commanded angles, yet the fingertips are lower than the URDF says. Measured on one unit (with the stock soft gripper), torque on:

| Pose | URDF | Measured |
|---|---|---|
| READY | 41.4 cm | 37 cm |
| Touching the table | 7.1 cm | 0 (on the table) |
| REST | 19.2 cm | 18 cm |

At READY, lifting the gripper by hand raises it about 4 cm while the shoulder and elbow readings barely change.

With `sag_correction:=true`, each joint is taken to sag by "the torque holding the arm (from the URDF's masses) × a rate", and the following are done where the arm sags to:
- the TOOL XYZ readout (`tool_pose`)
- planning MOVE / GRIPPER ANGLE (TRANSLATE / ROTATE in TRADITIONAL); the motors are sent the matching encoder angles
- the self-collision and floor checks

The rates are `B601_DM_RAD_PER_NM` in `skydive_b601/sag.py` (J2 0.026, J3 0.005 rad/Nm); with them the three poses above come to 37.0 / 0 / 18.2 cm. Off by default. They may not fit arms other than the B601-DM, or another unit.

</details>

<details><summary>Safety</summary>

- Commands out of range are rejected, not clamped. Without commands for 0.2 s, the last goal is held.
- No reply, a motor fault, temperature (100 °C) or a joint outside its range: torque off on every joint, and it stays stopped (until CONNECT again in SETTINGS).
- A step that cannot be reached anywhere along the way is refused without moving at all. When a joint would exceed its speed limit (`max_velocity_rad_s`) the step is slowed down; it is refused only if 10 times slower still exceeds it (near a singularity).
- **Self-collision**: with the URDF's collision shapes (Seeed's meshes), motions where links would hit each other, or any link would go below the floor (the bottom of the base = z 0, `floor_z_m` in `config/b601_dm.yaml`), are refused (`link2 would hit link5`, `finger_left_link would go below the floor`). The path the motors actually take (each joint towards its goal at its own speed limit) is checked every 0.01 rad: for a jog before it starts, for `joint_command` when the driver receives it. Moves to READY / REST are not checked then (the YAML's stages were chosen by trying them in the URDF from poses such as the wrist pointing down). Linked links and pairs that touch at REST are not checked. There is no margin, only whether the URDF's shapes touch. Cables, objects on the table and people are not seen.
- **How it goes to REST** (`pose_stages` in `config/b601_dm.yaml`): ① the base back to the front and the shoulder and elbow to about READY (J2 −0.6, J3 −1.0) → ② the wrist straight → ③ fold → ④ close the gripper (gently). ① is skipped if the wrist is already straight. READY leaves the gripper alone (so a held object is not dropped). Folding from the shoulder and elbow with the wrist pointing down makes the wrist hit link2.
- ROS traffic stays on the host (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`); other computers come in only through rosbridge.

</details>

<details><summary>First checks on hardware (the gripper)</summary>

The author's B601-DM (with the stock soft gripper) was checked this way before use. Start here with another unit.

1. CONNECT (torque stays off) and look at GRIPPER ZERO (J7) in SETTINGS: is it near 0 with the gripper closed fully by hand?
2. If not (e.g. −0.55 rad): at REST with TORQUE OFF, close it fully by hand and press **SET ZERO HERE**. That becomes J7's 0. Nothing is written to the motor: the motor's angle then is kept as an offset (`offset_rad`) in `/var/lib/skydive/offsets.json` on the Jetson (Docker volume `skydive-b601-state`) and taken off every read and write, because the Damiao zero setting came back after a power cycle even after saving the parameters (0xAA). It survives power cycles and rebuilt containers (other software, such as Seeed's, does not see it). To redo it, close it again and press SET ZERO HERE.
3. Opening it by hand, does J7 increase? Up to 4.7 rad is used (`upper_rad` in `config/b601_dm.yaml`): JAW about 75 mm there (`finger_travel_m` 0.0375 × 2).
4. After TORQUE ON, move the JAW slider a little at a time; watch the speed and the gripping force (`force_ratio` 0.1).

</details>

<details><summary>Development</summary>

```sh
uv sync && uv run pytest -q                                   # the driver core and kinematics
scripts/b601.sh local build && scripts/b601.sh local test     # with the ROS nodes
uvx ruff format skydive_b601 tests scripts ros2 && uvx ruff check skydive_b601 tests scripts ros2
```

- `skydive_b601/`: the driver core (no ROS; the author's earlier B601 driver (unpublished) with the gripper and numpy kinematics added)
- `ros2/`: the driver, messages, dashboard (page, jog, simulated cameras), bringup
- `config/b601_dm.yaml`: IDs, limits, speeds, poses

Sources: the gripper's ID, mode (FORCE_POS), current ratio and range come from Seeed's [lerobot-robot-seeed-b601](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601) (MIT) and [reBotArmController_ROS2](https://github.com/Seeed-Projects/reBotArmController_ROS2). The arm's URDF is reBotArmController_ROS2's (see "License"); it is not in git: `scripts/b601.sh build` fetches it into `third_party/seeed` (git-ignored). Only the collision meshes (`meshes/collision`, about 21 MB) are fetched, not the visual ones.

</details>

## License

[Apache License 2.0](LICENSE).

This repository's code and documentation: Apache-2.0.

**Seeed's URDF and collision meshes** (`ReBot_Arm_DM.urdf` and `meshes/collision` of the `rebotarm_bringup` package in [Seeed-Projects/reBotArmController_ROS2](https://github.com/Seeed-Projects/reBotArmController_ROS2), commit `4a2b31b`) are used but not included here: `scripts/b601.sh build` fetches them into `third_party/seeed` (git-ignored) and copies them into the Docker image. That package's `package.xml` declares `Apache-2.0`; the repository itself has no LICENSE file (as of December 2026). They remain under Seeed's license and copyright. If you redistribute the Docker image, which contains them, follow that license.

Seeed, reBot and Damiao are names and trademarks of their owners. This project is not affiliated with Seeed Studio.
