<div align="center">

# GRASP: Gecko Rendezvous Autonomous System and Pincher

<img src="docs/media/hero_capture.gif" width="760" alt="Overhead camera at ESA's Orbital Robotics Lab: the arm on REACSA reaches the MLI-wrapped cube on MANTIS, wraps it with the tentacles and pulls it"/>

<sub>ESA Orbital Robotics Lab, ESTEC, overhead camera (4× speed). The chaser (left) unfolds its arm, wraps the gecko-adhesive tentacles around a cube covered in satellite insulation foil, then pulls it: both platforms keep floating, still linked by the grip.<br>
▶ <a href="docs/media/grasp_orl_highlights.mp4"><b>Watch the highlights</b></a>: three successful captures, 50 s</sub>

<br><br>

**A robotic arm with a gecko-inspired soft gripper that captures floating objects autonomously,<br>designed and built from scratch by a student team and tested at ESA's Orbital Robotics Lab.**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Ignition_Fortress-F58113)
![OpenCV](https://img.shields.io/badge/OpenCV-stereo_vision-5C3EE8?logo=opencv&logoColor=white)
![micro-ROS](https://img.shields.io/badge/micro--ROS-ESP32-E7352C)
![ESA Academy](https://img.shields.io/badge/ESA_Academy-Orbital_Robotics_Lab-003247)

</div>

---

## Why it matters

Thousands of dead satellites and rocket stages orbit the Earth, and servicing or removing them means **grabbing something that was never designed to be grabbed**. Such targets have no handles and no docking ports, they tumble, and they are often wrapped in fragile insulation foil.

GRASP explores a different answer to that problem.

- 🦎 **Gecko adhesion instead of suction or glue.** Suction cups need air pressure, so in vacuum they cannot hold. Chemical adhesives degrade, leave residue and usually work only once. The tentacles of GRASP are coated with a **dry adhesive that sticks through Van der Waals forces**, the same mechanism a gecko uses on glass. It works in vacuum, can be reused and leaves the surface intact. Combined with the curling motion of the tentacles, it gives a gentle grip that does not depend on the shape of the target.
- 🛠️ **Built from scratch on a student budget.** The team designed and built the whole arm in-house: mechanics, electronics and software, from the 3-DoF manipulator and the cable-driven tentacles to the sensors, embedded firmware and the ROS 2 stack. The hardware cost about **€2,100**.
- 🛰️ **Tested where space robotics is tested.** The campaign ran at **ESA's Orbital Robotics Lab (ORL) at ESTEC** in the Netherlands, a European reference facility for in-orbit servicing research. Its **flat floor, one of the flattest in Europe**, lets air-bearing platforms glide without friction, which reproduces microgravity in 2D.
- 🧮 **Drift-compensated capture.** On a floating base, every move of the arm pushes the platform the other way. The approach trajectory uses a **dynamic model of the free-floating system** (Generalized Jacobian) that accounts for the masses, inertias and centres of mass of the platform and of each link. The gripper therefore reaches the target even while the base recoils.

<div align="center">
<img src="docs/media/team_orl.jpg" width="760" alt="The GRASP team at ESA's Orbital Robotics Lab with the arm mounted on REACSA and the target on MANTIS"/><br>
<sub>The team at the ORL. The arm is mounted on the REACSA air-bearing platform (right) and the yellow target sits on MANTIS (left). Photo: ESA – SJM Photography</sub>
</div>

## The system

<table>
<tr>
<td width="50%"><img src="docs/media/system_schematic.png" alt="Schematic of the robotic system on REACSA with the target on MANTIS"/></td>
<td width="50%"><img src="docs/media/render_assembly.png" alt="Render of the general assembly"/></td>
</tr>
<tr>
<td><sub>The 3-DoF planar arm on REACSA, with the target mounted on MANTIS</sub></td>
<td><sub>CAD render of the full assembly</sub></td>
</tr>
<tr>
<td><img src="docs/media/tentacles.png" alt="Tentacle end effector, extended and curled"/></td>
<td><img src="docs/media/gripper_target.jpg" alt="Close-up of the tentacle gripper and the target"/></td>
</tr>
<tr>
<td><sub>Two cable-driven tentacles, lined with gecko-adhesive pads, curl inward around the target.</sub></td>
<td><sub>The end effector during integration at ESTEC. Photo: ESA – SJM Photography</sub></td>
</tr>
</table>

## From simulation to the real test bed

The controllers were developed in Gazebo before the campaign. As on the real robot, the arm never heads straight for the target. It unfolds beside it, stops at a **pre-grasp keypoint** 25 cm in front of the target (red ×), and only then advances in a straight line so that the target ends up between the tentacles. Up to the keypoint the arm keeps at least 10 cm from the target, checked on the recorded Gazebo run.

<div align="center">
<img src="docs/media/sim_vs_real.gif" width="600" alt="Top: Gazebo simulation of the arm unfolding toward the target. Bottom: the same manoeuvre at the ORL."/><br>
<sub>Top: the Gazebo model rendered from the recorded joint states, with the gripper path in blue. Bottom: the real arm at the ORL, up to the moment the tentacles close on the target. <a href="docs/media/sim_vs_real.mp4">MP4</a></sub>
</div>

## How it works

<div align="center">
<img src="docs/media/software_architecture.png" width="760" alt="Software architecture: nodes on the Raspberry Pi, the ORL ROS 2 network, the team workstation and micro-ROS tasks on the ESP32"/><br>
<sub>Software architecture. Nodes run on the onboard Raspberry Pi, the team workstation, the ORL ROS 2 network (Vicon, platform commands) and micro-ROS tasks on an ESP32 (encoders, force and pressure sensors).</sub>
</div>

| | |
|---|---|
| 👁️ **Perception** | Two onboard cameras, calibrated as a stereo pair, detect the target by colour and shape, match it along the epipolar line and triangulate its 3D position. A stability filter starts the approach only once the estimate is steady. Details in [Cameras and stereo vision](#cameras-and-stereo-vision). |
| 🦾 **Planning & control** | Inverse kinematics with joint limits, trapezoidal trajectories with via points, and the drift-compensated trajectory for the free-floating case. Each joint is controlled by a PID with feedforward, an anti-windup integral term and a slew-rate limiter. |
| 🐙 **Gripper** | A stepper motor and cycloidal reducer pull the cables that curl the tentacles. Pressure sensors on the gecko pads detect contact and stop the closing. |
| 🧪 **Experiments** | One state machine per test case, from a fixed-base grasp to a fully autonomous approach and capture. Every signal is logged to rosbags for analysis. |

<div align="center">
<img src="docs/media/control_loop.png" width="680" alt="Block diagram of the joint control loop"/><br>
<sub>Joint control loop: target detection, inverse kinematics, trajectory profiler, then a PID with feedforward driving the stepper motors.</sub>
</div>

A full capture (test case 4) runs like this:

1. REACSA is guided by Vicon close to MANTIS, then switches to its **onboard cameras**.
2. If the target is not in view, REACSA **rotates to scan** for it.
3. The stereo estimate is filtered until it is stable, then the arm plans a trajectory to the target.
4. The arm unfolds and the tentacles close until the **pressure sensors** report contact.
5. A pull manoeuvre checks that the target stays attached.

## Cameras and stereo vision

The arm finds the target with its own eyes: two wide-angle USB cameras (field of view above 100°, 640×480) mounted side by side on the end effector. They form a stereo pair with a **70 mm baseline**. The requirement was 70 ± 0.5 mm, and the checkerboard calibration measured 70.3 mm. Within 1.5 m, the proximity range, the onboard cameras take over from the external Vicon system, as an autonomous servicer would on its final approach.

```mermaid
flowchart LR
    L["Left camera"] --> RECT["Calibration and<br/>rectification"]
    R["Right camera"] --> RECT
    RECT --> SEG["Colour mask<br/>HSV and Lab b*"]
    SEG --> CNT["Contour filters<br/>area, solidity,<br/>circularity, aspect"]
    CNT --> MATCH["Left/right match<br/>on the same rows"]
    MATCH --> TRI["Triangulation<br/>Z = f·B / d"]
    TRI --> FIL["Stability filter<br/>10 samples within 2 cm"]
    FIL --> PLAN["Trajectory planner"]
```

1. **Calibration and rectification.** Each camera is calibrated on an 8×6 checkerboard with 24 mm squares, then the pair is calibrated together so that both images are rectified. After that, the same point of the target lies on the same pixel row in both images.
2. **Segmentation.** The yellow target stands out against the dark floor and platforms. Each image is thresholded in HSV and in the b\* channel of Lab, which keeps yellow and rejects white glare from the floor lights. Exposure and white balance are fixed by [`set_camera_exposure.sh`](hardware/set_camera_exposure.sh) because auto-exposure changed the colours under the lab lighting.
3. **Shape check.** Erosion and dilation clean the mask, then each contour must pass area, solidity, circularity and aspect-ratio tests. A Hough circle check confirms cylinder caps. Glare, cables and markers are rejected at this stage.
4. **Stereo matching and triangulation.** Left and right detections are paired when their centres lie on the same row (within 45 px). The horizontal offset between them is the disparity *d*, which gives the depth through **Z = f·B / d**. X and Y then follow from the pinhole model.
5. **Stability filter.** At 1 m, one pixel of disparity corresponds to about 3 cm of depth (chart below). The node therefore publishes the target only once 10 consecutive estimates agree within 2 cm, and only then does the arm start moving. The requirement was to locate the target within 5 cm.

<div align="center">
<img src="docs/media/stereo_pair_detection.png" width="760" alt="Left and right images of the simulated stereo cameras with the detector's yellow box around the target, shifted horizontally by the disparity"/><br>
<sub>Left and right frames of the stereo pair in the Gazebo validation scenario, as saved by the detection node. The yellow box is the detector output. The target sits on the same row in both images, and its horizontal shift is the disparity used for triangulation.</sub>
<br><br>
<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/stereo_depth_resolution_dark.png">
  <img src="docs/media/stereo_depth_resolution_light.png" width="620" alt="Depth change per pixel of disparity versus distance for the calibrated rig: 0.8 cm at 0.5 m, 3.1 cm at 1 m, 7 cm at 1.5 m">
</picture><br>
<sub>Depth resolution computed from the calibration files in <code>hardware/grasp_hw/config/calib</code>. The short baseline keeps the cameras compact on the gripper, at the price of coarser depth at longer range, which is why the estimate is filtered.</sub>
</div>

## Results

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/success_rate_dark.png">
  <img src="docs/media/success_rate_light.png" width="760" alt="Bar chart of capture success rate per test case and target">
</picture>

- **Small targets are captured reliably**: 80% for the small cube with the free-floating base, and 100% with the base held still.
- **The gecko adhesive works on satellite insulation foil (MLI).** With the foil on, the large cylinder went from 33% to **100%** and the large cube from 0% to 50%.
- **The autonomous chain works end to end.** With onboard stereo detection (TC3), 8 of 13 captures succeeded. The full approach-and-capture sequence (TC4) was also completed successfully, although the platform's gas tanks allowed only two runs.
- Cones and large flat faces remain the hard cases, which shows where the next gripper iteration can improve.

Test cases: **TC1** fixed base · **TC2** free-floating base, drift-compensated trajectory · **TC2.1** free-floating base, no compensation · **TC3** onboard stereo detection · **TC4** full autonomous approach and capture.

## My contribution

I **coordinated the software team** and owned the robot's control, trajectory and vision software:

- **trajectory planning and control**: inverse kinematics with joint limits, bang-coast-bang and via-point trajectories, the PID joint controllers and the drift-compensated approach;
- **cameras and computer vision**: stereo calibration, exposure setup for the lab, detection and triangulation of the target, and the stability filter that triggers the approach;
- **simulation**: the Gazebo model with dynamics, and one xacro shared by RViz and Gazebo;
- **experiments**: the test-case nodes, including the full autonomous sequence (TC4), plus platform control and data logging during the campaign at ESTEC.

<div align="center">
<img src="docs/media/team_integration.jpg" width="620" alt="Team members integrating the arm on REACSA"/><br>
<sub>Integration on REACSA before the tests. Photo: ESA – SJM Photography</sub>
</div>

## Repository layout

```
simulation/grasp_sim/        Gazebo Ignition + RViz model, simulated encoders, joint controller
  description/ models/       URDF/xacro and SDF of arm, REACSA, MANTIS (decimated CAD meshes)
  grasp_sim/                 Python nodes (controller, sensors)
hardware/grasp_hw/           Software that ran on the real robot
  grasp_hw/vision/           camera driver, detector, stereo node
  grasp_hw/utils/            kinematics, trajectories, calibration, tentacles, logging
  grasp_hw/controller/       PID, platform interface, test-case state machines TC1-TC4
  launch/                    arm, cameras, calibration, tentacles, full grasp
hardware/set_camera_exposure.sh  fixed exposure and white balance for the lab lighting
install_dependencies.sh      apt-packages.txt + requirements.txt + rosdep (+ micro-ROS agent)
```

## Run it

Tested on Ubuntu 22.04 with ROS 2 Humble and Ignition Fortress.

```bash
mkdir -p ~/grasp_ws/src && cd ~/grasp_ws/src
git clone https://github.com/Federico010/ESA_GRASP.git
./ESA_GRASP/install_dependencies.sh   # apt + pip + rosdep; add --microros for the real robot
cd ~/grasp_ws
colcon build && source install/setup.bash

# Simulation: via point -> pre-grasp keypoint -> straight approach (headless:=true for no GUI)
ros2 launch grasp_sim 3R_ignition.launch.py

# Real hardware (needs the robot, the stereo rig and the micro-ROS agent)
ros2 launch grasp_hw stereo_cameras.launch.py      # cameras + detection
ros2 launch grasp_hw grasp.launch.py test_case:=3  # one experiment: 1, 2, 2_1, 3, 4
```

Dependencies are listed in [`apt-packages.txt`](apt-packages.txt) (ROS 2 and system packages) and [`requirements.txt`](requirements.txt) (Python libraries), if you prefer to install them by hand.

The lab's platform and camera services are reached over HTTP. Set `GRASP_LAB_API` to the facility address before running on the real test bed.

## Team and credits

GRASP is a student team project of Sapienza University of Rome, supervised by **Prof. Antonio Genova** and selected for the **ESA Academy Orbital Robotics Lab** programme.

Team: Lorenzo Di Filippo, **Federico Urbini** (software team coordinator), Stefano De Gasperin, Daniele Petrini, Filippo Mecocci, Tommaso Onali, Riccardo Simoni, Giacomo Angelucci, Samuele Appolloni.

Photos: ESA – SJM Photography. Figures and results: GRASP Experiment Report (ER-ORL, issue 3, March 2026).

> This is a curated public copy of the team's private repositories (`GRASP` and `grasp_ws`), rebuilt as a readable history. Facility addresses are removed, CAD meshes are simplified, and firmware and raw data are not included.
