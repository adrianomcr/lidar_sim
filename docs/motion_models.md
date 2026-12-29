# Motion models

The motion models move the LiDAR through the scene and produce what an onboard IMU and a ground
truth system would measure. Both are ROS-free classes in `include/lidar_sim/motion/` with the same
interface: `step(t, dt)` advances the simulation, `state()` returns the body state and `imu()` the
IMU reading.

| Model | Class | Node | Motion |
| --- | --- | --- | --- |
| Circle | `MotionSimulator` | `sim_motion` | Kinematic body tracking a circle, constant orientation |
| Quadrotor | `DroneSimulator` | `sim_drone` | Quadrotor with thrust and body-rate control flying waypoints |

Notation: position $x$ and velocity $v$ in the world frame, orientation $q$ from body to world
with rotation matrix $R(q)$, body angular velocity $\omega$, gravity $g$, $\hat z = (0, 0, 1)$.

## Rigid body integration

`RigidBodyState::integrate(a, dt)` advances the state with one explicit Euler step, holding the
world acceleration $a$ and the body rates $\omega$ constant over the step:

```math
\begin{aligned}
x_{k+1} &= x_k + v_k\, \Delta t
\\ v_{k+1} &= v_k + a_k\, \Delta t
\\ q_{k+1} &= \mathrm{normalize}\!\left(q_k + \tfrac{\Delta t}{2}\, q_k \otimes (0, \omega_k)\right)
\end{aligned}
```

The last line is the quaternion kinematics $\dot q = \frac{1}{2}\thinspace q \otimes (0, \omega)$ for
body-frame rates, followed by a renormalization that keeps $q$ a unit quaternion. The position
uses the velocity from before the step. These are first-order schemes, accurate enough at the
default 120 Hz for the smooth motions simulated here.

## IMU model

`measureImu(body, f, q_m)` models an IMU at the body origin, mounted with the rotation $q_m$
(IMU to body). Given the specific force $f$ in the world frame
([Conventions](conventions.md#angular-velocity-and-acceleration)):

```math
q_{\text{imu}} = q \otimes q_m, \qquad
\omega_{\text{imu}} = R(q_m)^\top \omega, \qquad
f_{\text{imu}} = R(q_{\text{imu}})^\top f.
```

The published samples then add a constant bias and, when the standard deviation is positive,
independent Gaussian noise on each axis. Both are expressed in the IMU frame:

```math
\omega_{\text{meas}} = \omega_{\text{imu}} + b_g + n_g, \qquad
n_g \sim \mathcal N(0, \sigma_g^2 I), \qquad
f_{\text{meas}} = f_{\text{imu}} + b_a + n_a, \qquad
n_a \sim \mathcal N(0, \sigma_a^2 I).
```

$\sigma_g$ is `imu/gyro_noise_stddev` [rad/s], $\sigma_a$ is `imu/accel_noise_stddev` [m/s²], and
$b_g$, $b_a$ are `imu/gyro_bias` and `imu/accel_bias`. A standard deviation of zero, or a missing
`imu` block, leaves that channel ideal. The noise is drawn again at every step and is not fed back
into the motion. $q_{\text{imu}}$ is not noised.

The LiDAR and the IMU share the mount, so $q_{\text{imu}}$ is also the LiDAR orientation
published on `lidar_odom_gt`. The simulators measure the IMU after integrating, so the reading
combines the new orientation with the rates and forces applied during the step. The static pose
publishes the ideal specific force of gravity, without this noise or bias.

## Circle: `MotionSimulator`

### Reference trajectory

`CircularTrajectory` is a circle of radius $\rho$ around $c$. The parameter file gives the
tangential speed $v$ and one normal $n$ of the plane. The angular speed is $\Omega = v / \rho$
when $\rho \neq 0$, and zero when the radius is zero. Positive $v$ travels by the right-hand rule
about $n$. The simulator builds two orthogonal unit axes in that plane so that
$u_1 \times u_2$ points along $n$. For $n = (0, 0, 1)$ those axes are $\hat x$ and $\hat y$,
and the circle is parallel to the $xy$ plane:

```math
p_r(t) = c + \rho\left(\cos(\Omega t)\, u_1 + \sin(\Omega t)\, u_2\right), \qquad
v_r(t) = \rho\,\Omega\left(-\sin(\Omega t)\, u_1 + \cos(\Omega t)\, u_2\right).
```

The axes are normalized when the trajectory is built, and it throws if the normal is zero or the
axes are not orthogonal. With the defaults ($c = (0, 0, 6)$, $\rho = 6$, $v = 2.4$ m/s,
$n = \hat z$) the circle is horizontal, at height $z = 6$. Then $\Omega = 0.4$ rad/s, the
period is 15.7 s and the speed is 2.4 m/s.

### Tracking law

The body is a double integrator commanded in acceleration. A velocity command corrects the
reference velocity with the position error, and the acceleration drives the velocity towards it:

```math
v_c = v_r(t) + k_p\,\big(p_r(t) - x\big), \qquad a = k_v\,(v_c - v).
```

Before `start_delay` ($t < t_0$) the acceleration is zero and the body waits at its initial
position. The angular velocity is always zero, so the orientation stays at `initial_rpy_deg`.
The IMU feels $f = a + g\thinspace\hat z$.

### Closed-loop behavior

Taking Laplace transforms of $\ddot x = k_v\thinspace(\dot p_r + k_p\thinspace(p_r - x) - \dot x)$:

```math
\frac{X(s)}{P_r(s)} = G(s) = \frac{k_v\,(s + k_p)}{s^2 + k_v\, s + k_v k_p}.
```

With the default gains $k_p = 0.2$, $k_v = 0.4$ the poles are $s = -0.2 \pm 0.2j$ (damping 0.71,
time constant 5 s). The reference acceleration is not fed forward, so the body does not sit on
the reference point. At the circle frequency, $|G(j\Omega)| = 1$ (because
$\Omega^2 = 2 k_v k_p$ for these values) and $\arg G(j\Omega) = -53°$: the body converges to the
**same circle**, about 53° (2.3 s) behind the reference, which stays 5.4 m ahead of it. Other gains
change both the radius and the lag; use $G(j\Omega)$ to predict them.

## Quadrotor: `DroneSimulator`

### Dynamics

The drone is a point mass with an attitude. The inputs are the mass-normalized thrust $T$ along
the body z axis and the body rates $\omega$, which are tracked perfectly (no rotational
dynamics). Linear drag with coefficient $c_d$ opposes the velocity:

```math
\dot x = v, \qquad
\dot v = R(q)\begin{bmatrix}0\\0\\T\end{bmatrix} - g\,\hat z - c_d\, v, \qquad
\dot q = \tfrac{1}{2}\, q \otimes (0, \omega).
```

These are integrated with the Euler scheme above.

### Controller

`QuadrotorController::compute(state, target)` turns the target waypoint (position $p_w$, yaw
$\psi_w$) into $T$ and $\omega$ in four stages.

**1. Velocity field.** With $e = x - p_w$ and $\delta = \lVert e \rVert$, the desired velocity
points at the waypoint with a speed that saturates far away and fades out close to it:

```math
s(\delta) = v_{\text{cruise}}\, \frac{2}{\pi} \arctan(k_d\, \delta), \qquad
v_r = -s(\delta)\, \frac{e}{\delta + \varepsilon}, \quad \varepsilon = 10^{-6}.
```

Far away $s \to v_{\text{cruise}}$; close to the waypoint
$s \approx \frac{2}{\pi} v_{\text{cruise}} k_d\thinspace\delta$, a linear law that brings the drone in
exponentially with the rate $\frac{2}{\pi} v_{\text{cruise}} k_d$ (1.06 s⁻¹ with the defaults).
$\varepsilon$ avoids a division by zero at the waypoint.

**2. Desired thrust vector.** A proportional velocity loop plus gravity compensation:

```math
f_d = k_v\,(v_r - v) + g\,\hat z.
```

**3. Reference attitude.** The body z axis must point along $f_d$, and the body x axis as close as
possible to the waypoint heading $h = (\cos\psi_w, \sin\psi_w, 0)$ (Gram-Schmidt):

```math
z_r = \frac{f_d}{\lVert f_d \rVert}, \qquad
x_r = \frac{h - (h \cdot z_r)\, z_r}{\lVert h - (h \cdot z_r)\, z_r \rVert}, \qquad
y_r = z_r \times x_r, \qquad
R_r = [\,x_r \;\; y_r \;\; z_r\,].
```

The thrust is the projection of $f_d$ on $z_r$, which is simply its norm, limited to $\kappa$
times gravity (`max_thrust_to_weight`):

```math
T = \min\left(f_d \cdot z_r,\; \kappa\, g\right).
```

The thrust is applied along the **current** body z axis, not along $z_r$: horizontal acceleration
only builds up as the attitude loop tilts the drone.

**4. Attitude loop.** The attitude error, expressed in the body frame, is
$q_e = q^{\ast} \otimes q_r$, with axis $u$ and angle $\theta \in [0, \pi]$. The body rates rotate
the drone towards the reference:

```math
\omega = k_a\, \theta\; u, \qquad
\omega_z \leftarrow \mathrm{clamp}(\omega_z, -\omega_{z,\max}, \omega_{z,\max}).
```

A proportional loop on the rotation vector $\theta u$, with a time constant of $1/k_a$ (0.33 s with
the defaults). The quaternion-error feedback $\sin\theta\thinspace u$ would vanish at
$\theta = \pi$, so a goal yaw opposite to the heading would stall the turn. The yaw rate limit
makes heading changes slow and smooth.

The construction of $x_r$ breaks down if $f_d$ is horizontal, which would require the drone to
climb about $g / k_v$ faster than commanded; it does not happen in normal operation.

### Flight phases

`DroneSimulator::step(t, dt)` overrides the controller during take-off:

| Phase | Command | Effect |
| --- | --- | --- |
| Hover: $t <$ `hover_duration` | $T = g$, $\omega = 0$ | Hovers at the initial position (it starts at rest) |
| Climb: $z <$ `min_attitude_control_altitude` | $\omega = 0$ | Attitude frozen (level), so the drone climbs straight up |
| Flight | controller output | Waypoint tracking |

Take-off happens once. The climb ends for good when the drone reaches
`min_attitude_control_altitude`, so the mission can later fly lower with full attitude control.
It is skipped when the target is below that altitude, which a vertical climb would never reach.

A goal set with `setGoal(waypoint)` ends take-off: from the next step the controller flies to it
at any time and height. `clearGoal()` hands back to the current mission waypoint, still in flight. The goal is how the viewer knobs, the `drone_goal` topic and the RViz
marker move the drone ([live goal](#live-goal)).

The IMU uses the specific force of the thrust, $f = R(q)\thinspace(0, 0, T)$. Drag is not included, a
simplification kept from the original simulator.

### Waypoint mission

`WaypointMission` holds waypoints $(p_j, \psi_j, h_j)$ in order. The first is the target from the
start. After take-off, a waypoint counts as reached when the drone is within `arrival_distance`
(default 0.5 m). It then waits `hold` seconds, $h_j$, and switches to the next. The last waypoint
is never left, so its hold does not matter. The wait does not run during the hover: the drone is
still at the initial pose then. The default mission in `config/params.yaml` holds 5 s at each point:

| Order | Position [m] | Yaw [deg] | Hold [s] |
| --- | --- | --- | --- |
| 1 | (0, 0, 6) | 0 | 5 |
| 2 | (8, 5, 5) | 15 | 5 |
| 3 | (−8, 5, 5) | 30 | 5 |
| 4 | (−8, −5, 5) | 45 | 5 |
| 5 | (8, −5, 5) | 60 | 5 |
| 6 | (0, 0, 7) | 75 | 5 |

### Live goal

The mission can be replaced at run time by one goal: a position and a yaw. The waypoint `hold`
is ignored. In the viewer, the selected waypoint has a frame like the RViz goal marker: red, green and blue
axes, each with an arrow on both ends, and a ring for yaw. Hold Shift and drag the frame. A plain
left drag orbits. Checking the goal puts that same frame on the goal. Insert adds a waypoint at
the selected row instead of only at the end.

- **Viewer**: in Drone mode, check "Fly to this goal instead of the waypoints" in the Goal box,
  then move the X, Y, Z sliders and the yaw dial. They start at the current target and act at
  once, also while paused. Unchecking returns to the waypoints. The goal is drawn as a cyan cross
  with a heading line. It is not saved to the parameter file.
- **ROS**: drag the "Drone goal" interactive marker in RViz (arrows for x, y, z, ring for yaw), or
  publish a `geometry_msgs/PoseStamped` in `world_frame` on `drone_goal`. Until the first goal the
  marker follows the active waypoint. The mission does not resume; restart `sim_drone` for it.
- **Knobs window**: `scripts/goal_knobs.py` publishes `drone_goal` from X, Y, Z sliders and a yaw
  dial, on every change. It starts at the current target, so opening it does not move the drone.
  Start it with the launch argument `goal_knobs:=true` or `rosrun lidar_sim goal_knobs.py`.
  Private parameters: `~frame_id` (`world`), `~min` and `~max`, the slider limits
  (`[-50, -50, 0]` and `[50, 50, 30]` m).

```bash
roslaunch lidar_sim example.launch motion:=sim_drone goal_knobs:=true
rostopic pub -1 /drone_goal geometry_msgs/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 2, y: -3, z: 1.5}, orientation: {z: 0.7071068, w: 0.7071068}}}"
```

### Outputs

| Output | Content |
| --- | --- |
| `state()` | Drone pose and velocity, published on `drone_odom_gt` |
| `imu()` | IMU in the LiDAR frame; its orientation with the drone position is published on `lidar_odom_gt` |
| `target()` | Goal, or active waypoint, shown by the `marker_setpoint` marker |

The default mount is aligned with the drone body (`lidar_mount_rpy_deg` is zero).

## Time stepping

The ROS nodes call `step(t, dt)` at `update_rate` with $t$ the ROS time since the node started and
$\Delta t$ the time since the previous step (0 on the first step). They follow ROS time, so
`/use_sim_time` works, but $\Delta t$ depends on the actual loop timing and runs are not
bit-for-bit reproducible. The core classes are deterministic for a given sequence of $(t, \Delta t)$;
call them directly with a fixed $\Delta t$ for reproducible experiments or tests.
