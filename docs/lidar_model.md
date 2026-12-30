# LiDAR model

`LidarScanner` (`include/lidar_sim/lidar_scanner.h`) models a spinning multi-beam LiDAR: a column
of $N_r$ beams (rings) fired $N_a$ times per revolution at evenly spaced azimuths.

## Parameters

The sensor is described by a LiDAR model file in `config/lidars/`; the settings that do not
depend on the sensor are in the `sim_lidar` block of `params.yaml`
([Configuration](configuration.md#lidar-model-files)).
`SimulationConfig::Lidar::scannerConfig(model)` merges the two into one `LidarConfig`. The last
column is the default model, `ouster_os0_64.yaml`, and the shipped `params.yaml`.

| Symbol | `LidarConfig` field | Key | File | Default |
| --- | --- | --- | --- | --- |
| $f$ | `scan_rate` | `scan_rate` | model | 10 Hz |
| $N_a$ | `num_azimuth_steps` | `num_azimuth_steps` | model | 1024 (0.35°) |
| $N_r$ | `num_rings` | `num_rings` | model | 64 |
| $e_{\min}$ | `min_elevation` [rad] | `min_elevation_deg` | model | −45.4° |
| $e_{\max}$ | `max_elevation` [rad] | `max_elevation_deg` | model | 45.4° |
| $e_k$ | `elevations` [rad] | `elevations_deg` | model | empty: evenly spaced |
| $r_{\min}$, $r_{\max}$ | `min_range`, `max_range` | same | model | 0.5 m, 75 m |
| $\sigma_r$ | `range_noise_stddev` | `range_noise_stddev` | model | 0.01 m |
| | `counterclockwise` | `counterclockwise` | model | false |
| \(\alpha_0\) | `azimuth_offset` [rad] | `azimuth_offset_deg` | model | 180° |
| | `disable_skew` | `disable_skew` | params | false |
| | `signal`, `reflectivity` | same | model | see below |
| | `publish_ring` | `publish_ring` | model | true |
| | `intensity` | `intensity` | params | 60, only with no return channel |
| | `num_threads` | `num_threads` | params | 8 |

The other models in `config/lidars/` reproduce the Ouster OS0, OS1, OS2 and OSDome and the
Velodyne VLP-16, VLP-32C, HDL-32E and HDL-64E from their datasheets (list in the
[README](../README.md#lidar-models-configlidars)). The original simulator used 16 rings from
−22.5° to 19.6875°, spaced by 2.8125°.

The constructor rejects inconsistent values (non-positive rate, fewer than one ring or step,
$e_{\max} < e_{\min}$, an unsorted `elevations` table, an elevation outside $\pm 90°$,
$r_{\max} \le r_{\min}$, negative noise) and clamps `num_threads` to $[1, N_r]$.

## Beam geometry

Ring $k \in \lbrace 0, \dots, N_r - 1 \rbrace$ points at the elevation

```math
e_k = e_{\min} + k\, \Delta e, \qquad \Delta e = \frac{e_{\max} - e_{\min}}{N_r - 1}
```

($\Delta e = 0$ for a single ring), so ring 0 is the lowest beam. When `elevations` is not
empty, $e_k$ is its entry $k$ instead: $N_r$ is the table size and $e_{\min}$, $e_{\max}$ its
first and last entries. Real sensors whose beams are not evenly spaced (the OSDome, the
VLP-32C) use this table. Firing
$i \in \lbrace 0, \dots, N_a - 1 \rbrace$ happens at the azimuth

```math
\alpha_i = \mathrm{wrap}_{[0, 2\pi)}\!\left(\alpha_0 + \frac{2\pi\, i}{N_a}\right).
```

\(\alpha_0\) is `azimuth_offset`. The default is \(\pi\), so column 0, fired at time 0, points along
\(-x\) (the back) and the last column stops just short of returning there. Azimuth 0 remains the
sensor's \(+x\) axis: a beam aimed straight ahead is still reported as 0. Set
`azimuth_offset_deg: 0` to start the sweep on \(+x\).

The unit direction of beam $(i, k)$ in the sensor frame depends on `counterclockwise`. With the
default, false, the head spins **clockwise seen from above**:

```math
b_{i,k} = \begin{bmatrix} \cos e_k \cos\alpha_i \\ -\cos e_k \sin\alpha_i \\ \sin e_k \end{bmatrix}
= R_z(-\alpha_i)\begin{bmatrix} \cos e_k \\ 0 \\ \sin e_k \end{bmatrix}.
```

Azimuth 0 is the sensor's $+x$ axis and azimuth grows towards $-y$. That is a negative rotation
about $+z$. The azimuth of a point $p$ is $\mathrm{atan2}(-p_y, p_x)$, wrapped to $[0, 2\pi)$.

`counterclockwise: true` flips the sign of the $y$ component, so the same azimuth is
$R_z(+\alpha_i)$: $+x$ turns toward $+y$, counterclockwise from above, and a point's azimuth is
$\mathrm{atan2}(p_y, p_x)$.

Velodyne and Ouster heads both spin clockwise, so the default matches them. Velodyne's own frame
has $+y$ forward and azimuth 0 along $+y$; in the frame used here ($+x$ forward, $+y$ left,
$+z$ up) that same clockwise spin is the formula above, which is also what the ROS Velodyne
driver publishes. Ouster's sensor spins clockwise too, a negative rate about $+z$. Their lidar
frame counts azimuth counterclockwise, so the encoder angle decreases as the scan proceeds, and
a frame in their sensor frame starts at the connector ($-x$). With the default offset the simulated
revolution starts there too. Velodyne's azimuth 0 is still forward; its ROS driver splits a scan
at an optional `cut_angle`, and \(\pi\) puts that split on the back.

All directions, azimuths and firing times are computed once in the constructor.

A triangle mesh uses these same directions. The GPU traverses a bounding-volume hierarchy and
returns one distance per beam, plus the triangle and the hit's barycentric coordinates. Range
limits, range noise, reflectivity, azimuth, ring and firing time are applied on the host, so a
mesh scan and a primitive scan share one return path. Each column is cast from its own origin
and rotation, which is the motion skew; `disable_skew` uploads the pose at time 0 for every column.

## One revolution

`scan(world, position, orientation, returns)` simulates a full revolution with the sensor frozen
at the pose $(x, R)$. `scan(world, poses, returns)` does the same from a list of `TimedPose`
samples, so the sensor can be somewhere else at the end of the revolution than at the start.
One sample reproduces the frozen scan. Times are seconds after the start of the revolution and
must be non-decreasing.

Column $i$ is cast from the pose interpolated at its firing time $\tau_i$ (ring 0 of that
column). Position is linear between the surrounding samples and orientation is a slerp. A time
before the first sample or after the last sample holds that endpoint. Rings of one column share
the pose: inside a column they are only $\Delta t / N_r$ apart.

1. For each beam, cast the world ray from the firing pose $(x_i, R_i)$:
   $o = x_i$, $d = R_i\thinspace b_{i,k}$, and get the closest distance $t^\star$
   ([Ray casting](ray_casting.md)).
2. Keep the return only if $r_{\min} < t^\star < r_{\max}$. Misses ($t^\star = \infty$) and hits
   outside the range are marked invalid. A kept range is then reported as
   $t^\star + n$, where $n$ is a sample from $\mathcal{N}(0, \sigma_r^2)$. The samples are drawn
   once, one per beam, when the scanner is built. Their mean is then subtracted, so the values
   average to zero, and each revolution randomly permutes them onto the beams. $\sigma_r = 0$ adds nothing. A noisy range that falls outside
   $(r_{\min}, r_{\max})$ is dropped. Noise is not applied to misses, so it cannot create a
   return.
3. Store the hit in the sensor frame at the firing. The driver of a real spinning LiDAR does
   the same and does not remove ego-motion:

```math
p_{i,k} = (t^\star + n)\, b_{i,k}.
```

`azimuth` stays $\alpha_i$ and `distance` is the noisy range $t^\star + n$. The cloud frame
published with the scan is the pose at time 0. A point measured later was taken from another
pose, so treating every $p_{i,k}$ as a coordinate in that one frame shears the cloud. The world
point, and the input to a deskew, is

```math
p_w = x_i + R_i\, p_{i,k} = x_i + (t^\star + n)\, R_i\, b_{i,k}.
```

Each `LidarReturn` stores `valid`, the point, `distance` $= t^\star$, `azimuth` $= \alpha_i$, the
surface `reflectivity`, `ring` $= k$, and `time` (below). Returns are stored at index
$i \cdot N_r + k$: firing first, ring second.

## Timing

With the scan period $T = 1/f$, the columns are spaced by $\Delta t = T / N_a$. Beam $(i, k)$ is
stamped

```math
\tau_{i,k} = i\, \Delta t + k\, \frac{\Delta t}{N_r}
```

seconds after the start of the revolution. Ring 0 of a column has the column time, and each
following ring is one step of $\Delta t / N_r$ later. The first beam of the scan is at 0. With
the defaults ($T = 0.1$ s, 1024 columns, 64 rings) that step is about 1.53 µs, and the last beam
falls just short of 0.1 s.

The firing pose $(x(\tau), R(\tau))$ is that interpolation. It is not the analytic circle and not
an integration inside the scanner: the caller passes the poses the sensor actually had. The
viewer records a sample on every motion step while it advances through the revolution, then
casts. `sim_lidar` does the same with `lidar_odom_gt`. It waits out the scan period first,
buffering poses as they arrive, and only then casts, so a beam's firing time is already in the
past. A column later than the last sample received in the window keeps that last pose. At the
default 120 Hz motion update and 10 Hz scan that gap is at most one motion step.

`disable_skew` leaves that wait in place and then casts every beam from the pose at time 0, the
start of the revolution. Every point's `time` is 0 as well, so `stamp + time` is that same
instant. The cloud matches that one pose, with no shear.

The cloud stamp and the `world -> tf_child_frame` TF are the pose at time 0. Call that instant
$t_1$ and the end of the revolution $t_2 = t_1 + T$. `sim_lidar` waits until $t_2$, then casts
and publishes at $t_3$. The header stamp is $t_1$, the same convention as a real spinning lidar:
the cloud is dated when the revolution started and is only sent once the points exist. `time`
on a point is the offset from that stamp, so the ROS time of a beam is `stamp + time`. With skew
enabled, the pose of that beam is the interpolated `lidar_odom_gt` pose at that instant. Placing
the whole cloud with the TF alone leaves the skew in the scene; transforming each point by the
pose at `stamp + time` removes it.

$t_3 - t_2$ has to stay below $T$, or the next revolution is already over when its cast begins
and the stamp falls further behind the publish time. Once a second `sim_lidar` logs the period,
the mean and max of $t_3 - t_2$, the age of the stamp at publish ($t_3 - t_1$), and how many
scans exceeded the period. A compute longer than $T$ is also a warning. The viewer status line
shows the same comparison as `compute <ray-cast ms> / <period ms>`.

## Return strength

The hit surface has a reflectivity $\rho$. $1$ is a 100% Lambertian target and a value above $1$
is a retroreflector. Each object in a world file may set `reflectivity`; the default is $1$.

A triangle mesh takes $\rho$ from the hit. A texture is sampled at the barycentric point, so two
beams on the same face can differ. With no texture, a face color is used, then the interpolated
vertex color, then the OBJ material diffuse color `Kd`. $(R + G + B) / 3$ maps RGB in $[0, 1]$
onto $\rho$ in $[0, 1]$. A triangle with no color and no texture uses `default_reflectivity` from
`params.yaml`, which defaults to $1$.

A model publishes up to two channels. Each names its ROS field and its `sensor_msgs/PointField`
datatype, and clamps to its own `minimum` and `maximum`. `reflectivity` is the distance-corrected
value, $\mathrm{clamp}(\rho \cdot \mathrm{scale})$. `signal` is the raw return,
$\mathrm{clamp}\!\left(\rho \cdot \mathrm{scale}\,(r_{\mathrm{ref}} / r)^2\right)$, using that
block's scale and `reference_range` $r_{\mathrm{ref}}$.

Ouster's ROS driver (`ouster_ros::Point`) publishes the raw photon count as float32 `intensity`
(datatype 7, full scale 65535 at 1 m for $\rho = 1$) and the corrected value as uint16
`reflectivity` (datatype 4, 255 for $\rho = 1$). Velodyne's driver publishes only the corrected
value, as float32 `intensity`: 0–100 are diffuse 0–100%, and 101–255 are retroreflectors. The
model files in `config/lidars/` use those scales. `publish_ring: true` adds uint16 field `ring`
(datatype 4).

`params.yaml` `intensity` is the float32 field used only when a model defines neither channel.

## Point cloud format

`toPointCloud2()` (`ros/conversions.cpp`) writes an unorganized cloud (`height` 1). Fields are
packed in this order, each aligned to its size. Look them up by name: the offsets depend on which
channels the model enables.

| Order | Field | When |
| --- | --- | --- |
| 1 | `x`, `y`, `z` float32 | Always. Point in the `lidar` frame [m] |
| 2 | `signal.field` | Model `signal` block. Raw return |
| 3 | `reflectivity.field` | Model `reflectivity` block. Distance-corrected return |
| | `intensity` float32 | Neither block: the constant `intensity` parameter |
| 4 | timestamp | `point_time`, below |
| 5 | `ring` uint16 | `publish_ring` |
| 6 | `azimuth` float32 | $\alpha_i$ [rad], in $[0, 2\pi)$ |
| 7 | `distance` float32 | Range [m] |
| 8 | `return_number` uint8 | Always 1 |

| `point_time` | Field | Datatype | Unit |
| --- | --- | --- | --- |
| `sim` | `time` | 8, float64 | Seconds, $\tau_{i,k}$ |
| `velodyne` | `time` | 7, float32 | Seconds, $\tau_{i,k}$. This is what `ros-drivers/velodyne` writes in `PointcloudXYZIRT` |
| `ouster` | `t` | 6, uint32 | Nanoseconds, $\tau_{i,k} \times 10^9$. This is what `ouster_ros::Point` publishes |

- Only valid returns are written, in index order (by firing, then by ring). `width` is the number
  of valid returns, `is_dense` is true (no NaN points), and a scan without hits gives an empty
  cloud.
- Padding bytes are zero.

`investigate` prints a few points of every cloud with all their fields, which is handy to check
this layout against a consumer.

## Threads and performance

The rings are split into `num_threads` contiguous blocks; thread $j$ processes rings
$\lfloor j N_r / T_h \rfloor$ to $\lfloor (j+1) N_r / T_h \rfloor - 1$, where $T_h$ is the
number of threads. Each thread writes only its own returns, so no locking is needed.

The work per revolution is $N_a N_r$ rays times the number of objects (about 3.7 million
ray-primitive tests with the defaults and the example scene). The node logs a throttled warning
when a scan takes longer than the scan period, which means the published rate will drop below
`scan_rate`. Reduce `num_azimuth_steps`, the number of objects, or the rate, or add threads.

## What is not modeled

The sensor has no beam divergence or multiple returns, and no dropouts. Return strength follows
the surface reflectivity and, for the signal channel, an inverse-square falloff. Range noise is
optional white Gaussian noise on an accepted range. Motion
during a revolution is modeled as a rigid pose per column, interpolated from the poses the
caller supplies. The core library is the place to add the rest: the rays are cast in
`LidarScanner::scanRings()` and `LidarScanner::scanMovingRings()`.
