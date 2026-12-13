# Super-Twisting Sliding Mode Control for Omnidirectional USV Trajectory Tracking

ROS 2 Jazzy implementation of a super-twisting sliding mode controller (ST-SMC) for omnidirectional unmanned surface
vehicles (USVs). The controller defines one sliding surface per degree of freedom in the body frame, which decouples
the closed loop into three scalar systems. The discontinuous term acts only on the derivative of the integral state,
so the forces sent to the thrusters are continuous and chattering is removed. The integral state also estimates the
lumped disturbance without an additional observer.

The package runs the trajectory tracking and disturbance rejection experiments of the paper in simulation, and the
same controller runs on a real boat by setting the topic names in one file. It also contains the leader reference
used to follow the pose of another vehicle (leader–follower tracking).

<p align="center"><img src="media/usv_frames.png" width="600" alt="Frames and thrusters"/></p>
<p align="center"><em>Frames of the omnidirectional USV and its four thrusters in an X configuration.</em></p>

## Controller

<p align="center"><img src="media/controller_diagram.png" width="900" alt="Block diagram"/></p>

With the pose $\boldsymbol\eta=(x,y,\psi)$, the body velocity $\boldsymbol\nu=(u,v,r)$ and the reference
$\boldsymbol\eta_d$ with its derivatives,

$$
\boldsymbol e=\boldsymbol\eta_d-\boldsymbol\eta,\qquad
\boldsymbol\varepsilon=\boldsymbol J(\psi)^\top\boldsymbol e,\qquad
\boldsymbol\nu_d=\boldsymbol J(\psi)^\top\dot{\boldsymbol\eta}_d+\boldsymbol\Lambda\boldsymbol\varepsilon,\qquad
\boldsymbol s=\boldsymbol\nu-\boldsymbol\nu_d,
$$

$$
\boldsymbol\gamma=\dot{\boldsymbol\nu}_d-\boldsymbol K_1\lceil\boldsymbol s\rfloor^{1/2}+\boldsymbol w,\qquad
\dot{\boldsymbol w}=-\boldsymbol K_2\,\mathrm{sgn}(\boldsymbol s),\qquad
\boldsymbol\tau=\boldsymbol M\boldsymbol\gamma+\boldsymbol C(\boldsymbol\nu)\boldsymbol\nu+\boldsymbol D(\boldsymbol\nu)\boldsymbol\nu .
$$

The forces are distributed among the thrusters with the pseudo-inverse of the configuration matrix, shifted along
its null space into the range of the thrusters, and the commands are obtained by inverting the thrust curve
$f=k_\pm\,\mu|\mu|$.

### Leader reference

For leader–follower tracking, the sampled pose of the leader $\boldsymbol\eta_a$ is filtered component by
component by

$$
\dddot\eta_d+(2\zeta+1)\omega_n\ddot\eta_d+(2\zeta+1)\omega_n^2\dot\eta_d+\omega_n^3\eta_d=\omega_n^3\eta_a ,
$$

which gives a smooth reference and its first and second derivatives. The filter starts at the pose of the USV with
zero derivatives, so the reference starts at the vehicle and moves smoothly toward the leader.

## Package structure

| File | Class | Content |
|---|---|---|
| `main.py` | `StSmcNode` | Main node: reference, controller, allocation and ROS 2 interface |
| `controller.py` | `SuperTwistingController` | Sliding surfaces and super-twisting law |
| `model_parameters.py` | `ModelParameters` | Model $\boldsymbol M$, $\boldsymbol C(\boldsymbol\nu)$, $\boldsymbol D(\boldsymbol\nu)$, thrust curve and thruster geometry |
| `allocation.py` | `ThrusterAllocation` | Distribution of $\boldsymbol\tau$ among the thrusters and thruster commands |
| `disturbances.py` | `ConstantForce`, `SineForce`, `RotatingForce` | External forces of the simulations |
| `trajectories.py` | `LissajousTrajectory` | Reference trajectories $T_1$–$T_3$ with their derivatives |
| `reference_filter.py` | `ThirdOrderReferenceFilter` | Leader reference |
| `topics.py` | `TopicNames` | Topic names, read from `config/topics.yaml` |
| `simulator.py` | `USVPlant`, `SimulatorNode` | Simulated USV |

| Configuration | Content |
|---|---|
| `config/model_parameters.yaml` | Identified model, thrust curve and thruster positions |
| `config/controller.yaml` | Gains $\boldsymbol\Lambda$, $\boldsymbol K_1$, $\boldsymbol K_2$, options and leader reference |
| `config/experiments.yaml` | Trajectories, disturbances and durations of the experiments |
| `config/topics.yaml` | Topic and frame names |

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/BraJavSa/st-smc_usv_trajectory_traking.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select st_smc_usv_trajectory_traking
source install/setup.bash
```

## Running the experiments in simulation

```bash
ros2 launch st_smc_usv_trajectory_traking simulation.launch.py experiment:=T1
```

`experiment` is one of `T1`, `T2`, `T3` (trajectory tracking) or `T1d`, `T2d`, `T3d` (the same trajectories under
an external force, on a plant whose damping is 20% lower than the identified one). The launch ends with the
experiment and prints the root-mean-square errors. The test below runs the controller and the plant in lockstep and
reproduces the errors of the simulations of the paper.

```bash
cd ~/ros2_ws/src/st-smc_usv_trajectory_traking && python3 -m pytest test
```

## Running on your boat

1. Set the topic and frame names of your boat in `config/topics.yaml` (or pass your own file with
   `topics_file:=<file>`).
2. Set the model, the thrust curve and the position and angle of each thruster in `config/model_parameters.yaml`,
   in the order of the command array and with the same body-frame convention as the twist of your odometry.
3. Set the centre of the trajectories in `config/experiments.yaml` to the centre of your workspace.
4. Launch an experiment. The thrusters stop after its duration, and on Ctrl+C.

```bash
ros2 launch st_smc_usv_trajectory_traking boat.launch.py experiment:=T1
ros2 launch st_smc_usv_trajectory_traking boat.launch.py experiment:=LF    # follows topics.leader
```

| Topic (`config/topics.yaml`) | Type | Direction |
|---|---|---|
| `odometry` | `nav_msgs/Odometry`, pose in `frame_id`, twist $(u,v,r)$ in the body frame | input |
| `leader` | `nav_msgs/Odometry` of the leader (experiment `LF`) | input |
| `thrusters` | `std_msgs/Float32MultiArray`, commands $\mu_i\in[-1,1]$ | output |
| `autonomous` | `std_msgs/Bool`, true while the controller runs (optional) | output |
| `reference` | `nav_msgs/Odometry`, reference pose and velocity | output |
| `path` | `nav_msgs/Path`, reference path | output |
| `wrench` | `geometry_msgs/WrenchStamped`, applied forces $\boldsymbol\tau$ | output |
| `state` | `std_msgs/Float64MultiArray`, $(t,\boldsymbol e,\boldsymbol s,\boldsymbol w,\boldsymbol\tau)$ | output |

`config/controller.yaml` also lists the settings of the pool runs with PlaDyPos.

## Experiments

The experiments were conducted in the saltwater basin of the Maritime Exploration Hall of the DFKI Robotics
Innovation Center in Bremen, Germany. The pose of PlaDyPos is estimated from an AprilTag observed by an overhead
camera and fused with the IMU by an extended Kalman filter.

<table align="center"><tr>
  <td align="center" width="50%"><img src="media/scenario.png" width="100%" alt="Experimental setup"/></td>
  <td align="center" width="50%"><img src="media/camera_view.png" width="100%" alt="Overhead camera"/></td>
</tr></table>

| | Trajectory | Heading |
|---|---|---|
| $T_1$ | circle, $45$ s per lap | $\frac{\pi}{4}\sin 2\omega t$ |
| $T_2$ | figure eight, $85$ s per lap | one turn per lap |
| $T_3$ | Lissajous 2:3, $120$ s | $\frac{\pi}{3}\sin\omega t$ |
| $T_{1d}$ | $T_1$ under a constant force of $13.4$ N | |
| $T_{2d}$ | $T_2$ under a force $17\sin(2\pi t/40)$ N | |
| $T_{3d}$ | $T_3$ under a force of $6.5$ N whose direction rotates at $6$ deg/s | |
| $T_4$ | leader–follower, the USV follows the projected pose of a UUV | heading of the leader |

### Trajectory tracking (pool experiments with PlaDyPos)

<p align="center"><img src="media/gifs/T1.gif" width="800" alt="T1"/></p>
<p align="center"><img src="media/gifs/T2.gif" width="800" alt="T2"/></p>
<p align="center"><img src="media/gifs/T3.gif" width="800" alt="T3"/></p>

### Disturbance rejection (simulations)

The light blue lines move with the external force. On the right, the disturbance $\boldsymbol\delta$ and its
estimate $-\boldsymbol w$ in each degree of freedom.

<p align="center"><img src="media/gifs/T1d.gif" width="800" alt="T1d"/></p>
<p align="center"><img src="media/gifs/T2d.gif" width="800" alt="T2d"/></p>
<p align="center"><img src="media/gifs/T3d.gif" width="800" alt="T3d"/></p>

### Leader–follower tracking (pool experiment)

<p align="center"><img src="media/gifs/T4.gif" width="800" alt="T4"/></p>

## Rosbags

The rosbags of the pool experiments (MCAP) are organized by experiment.

```
rosbags/
├── model_identification/
│   ├── identification/      open-loop maneuvers used to identify the model
│   └── validation/          joystick run used to validate it
├── trajectory_tracking/
│   ├── T1/
│   ├── T2/
│   └── T3/
└── leader_follower/
    └── T4/
```

```bash
ros2 bag info rosbags/trajectory_tracking/T1
ros2 bag play rosbags/trajectory_tracking/T1
```

## Authors

Brayan Saldarriaga-Mesa, Alexandre Santos Brandão, Bilal Wehbe, and Juan M. Toibero.
