# VFH and A* navigation equations

**VFH turns LiDAR measurements into a forward speed $v$ and yaw rate $\omega$.** **A\*** searches the occupancy map for a route, and `path_follower.py` selects a waypoint on that route. In `vfh` mode, the local controller steers toward the final goal. In `vfh_astar` mode, the same controller steers toward the selected waypoint. Both modes check arrival against the final goal. The equations below follow the code and the supplied `vfh_params.yaml`. [Navigation coordinator](vfh_navigation/navigation.py#L124) · [Controller parameters](config/vfh_params.yaml)

## 1. Shared geometry and timing

### Robot pose, target, and heading error

Let the robot's odometry-frame pose be $(x_r,y_r,\psi)$, where $\psi$ is its yaw. Let $q=(q_x,q_y)$ be the current steering target expressed in the same frame. The controller computes the target's bearing and subtracts the robot's yaw.

$$
\theta_q=\operatorname{atan2}(q_y-y_r,\ q_x-x_r),
\qquad
\gamma=\operatorname{wrap}(\theta_q-\psi).
$$

The wrapping function is

$$
\operatorname{wrap}(\theta)
=\operatorname{atan2}(\sin\theta,\cos\theta).
$$

It returns the equivalent principal angle in $[-\pi,\pi]$. For example, a target at $-179^\circ$ with the robot facing $179^\circ$ requires a $+2^\circ$ turn. In the robot frame, $+x$ is forward and positive yaw turns left. [Angle and geometry functions](vfh_navigation/geometry.py#L10) · [Target bearing calculation](vfh_navigation/controller.py#L47)

### Coordinate transforms

Write $T_{A\leftarrow B}$ for the transform that expresses a point from frame $B$ in frame $A$. A planar transform with translation $t=(t_x,t_y)$ and yaw $\phi$ is

$$
p^A=t+\mathcal R(\phi)p^B,
\qquad
\mathcal R(\phi)=
\begin{bmatrix}
\cos\phi&-\sin\phi\\
\sin\phi&\cos\phi
\end{bmatrix}.
$$

The inverse follows by solving the transform for $p^B$.

$$
p^B=\mathcal R(-\phi)(p^A-t).
$$

This follows from $\mathcal R(\phi)^\top\mathcal R(\phi)=I$. The inverse transform therefore has yaw $-\phi$ and translation $-\mathcal R(-\phi)t$.

ROS supplies orientation as a quaternion $(x_q,y_q,z_q,w_q)$. The code first divides each component by the quaternion norm. For the normalized quaternion, the horizontal components of the rotated forward axis are

$$
\mathcal R_{11}=1-2(y_q^2+z_q^2),
\qquad
\mathcal R_{21}=2(x_qy_q+w_qz_q).
$$

The heading of that projected axis gives

$$
\psi=\operatorname{atan2}\!\left(
2(x_qy_q+w_qz_q),\ 1-2(y_q^2+z_q^2)
\right).
$$

The normalization check rejects a nonfinite norm or a norm below $10^{-9}$. [Transforms and quaternion yaw](vfh_navigation/geometry.py#L15)

### Aligning the LiDAR scan to the robot pose

The LiDAR scan and odometry sample can have different timestamps. Let $t_s$ be the scan timestamp, $t_o$ the odometry timestamp, $O$ the odometry frame, $B$ the robot base, and $L$ the LiDAR frame. The TF lookup effectively computes

$$
T_{B(t_o)\leftarrow L(t_s)}
=
T_{O\leftarrow B(t_o)}^{-1}
T_{O\leftarrow L(t_s)}.
$$

A point measured by the LiDAR at $t_s$ can then be expressed relative to the robot base at $t_o$. With a rigid mounting transform, $T_{O\leftarrow L(t_s)}=T_{O\leftarrow B(t_s)}T_{B\leftarrow L}$. This accounts for the robot's movement between the two samples as well as the LiDAR's mounting offset. The nominal forward mounting offset is $0.111125$ m. [Timestamped LiDAR transform](vfh_navigation/vfh_node.py#L164) · [LiDAR mounting joint](../my_robot_bringup/urdf/my_robot.urdf#L187)

The control timer runs nominally every $0.10$ s of simulation time. The controller uses the measured interval $\Delta t=t_k-t_{k-1}$, with $0.10$ s on the first tick. For each scan and odometry message, the freshness tests are

$$
0\le t_k-t_{\mathrm{received}}<0.50,
\qquad
-0.05\le t_k-t_{\mathrm{acquired}}<0.50.
$$

A failed input or transform check yields a zero command for that tick. A backward clock jump resets the navigation state. [Input freshness checks](vfh_navigation/vfh_node.py#L186) · [Control loop](vfh_navigation/vfh_node.py#L266)

## 2. VFH builds the obstacle histogram

Borenstein and Koren's VFH method represents the obstacle evidence around a robot as a polar histogram. The histogram lets the controller evaluate candidate steering directions by angle. This implementation builds the representation from the current scan and a short memory of nearby obstacle points. [Original VFH paper](https://public.websites.umich.edu/~ykoren/uploads/The_Vector_Field_HistogramuFast_Obstacle_Avoidance.pdf) · [Local controller](vfh_navigation/controller.py#L47)

### 2.1 LiDAR ranges become points in the robot frame

For beam index $i$, the sensor-frame bearing is

$$
b_i=b_{\min}+i\,\Delta b.
$$

For a finite valid range $r_i$, the sensor-frame point lies $r_i$ metres along that beam. Let $(s_x,s_y,\phi_s)$ be the compensated LiDAR pose in the base frame. Applying the planar transform gives

$$
p_i^B=
\begin{bmatrix}s_x\\s_y\end{bmatrix}
+
r_i
\begin{bmatrix}
\cos(b_i+\phi_s)\\
\sin(b_i+\phi_s)
\end{bmatrix}.
$$

The beam is usable when its bearing is within the reported FOV, allowing $10^{-7}$ rad of numerical tolerance, and its range is either $+\infty$ or a finite value in $[r_{\min},r_{\max}]$. A usable $+\infty$ reading contributes **observation coverage**. A usable finite reading contributes coverage and an **obstacle point**. The simulated LiDAR is configured for 720 samples over approximately $120^\circ$, with a $0.10$–$10.0$ m range. [Beam conversion and validity](vfh_navigation/geometry.py#L38) · [LiDAR configuration](../my_robot_bringup/urdf/my_robot.urdf#L354)

### 2.2 Nearby obstacles are remembered in odometry coordinates

The controller stores hits less than $D=1.50$ m from the base at their transformed odometry positions.

$$
p_i^O=
\begin{bmatrix}x_r\\y_r\end{bmatrix}
+\mathcal R(\psi)p_i^B.
$$

The memory key uses a $0.05$ m quantization. For $p_i^O=(X_i,Y_i)$,

$$
k_i=
\left(
\operatorname{round}\frac{X_i}{0.05},
\operatorname{round}\frac{Y_i}{0.05}
\right).
$$

The key selects the memory entry. The entry stores the actual hit coordinates and the local controller's elapsed time. A newer hit in the same cell replaces it. An entry remains eligible while its age is at most $5.0$ s and its distance from the current robot position is less than $1.50$ m. That clock advances by $\Delta t$ on each local controller update.

To reuse a stored point in the next histogram, the controller applies the inverse of the current robot pose.

$$
p_i^{B,\mathrm{memory}}
=\mathcal R(-\psi)
\left(
p_i^O-
\begin{bmatrix}x_r\\y_r\end{bmatrix}
\right).
$$

For a stationary obstacle, the stored $p_i^O$ stays fixed as the robot turns. Its bearing relative to the robot changes on the next update. The memory contributes occupied evidence, and coverage comes from the current scan. [Obstacle memory](vfh_navigation/controller.py#L53)

### 2.3 The scan is divided into angular sectors

Let $F=b_{\max}-b_{\min}$ be the scan's field of view and $\delta_0=5^\circ$ the requested sector width. The code computes

$$
N=\max\!\left(1,\operatorname{round}\frac{F}{\delta_0}\right),
\qquad
\delta=\frac{F}{N}.
$$

Sector $j$, for $0\le j<N$, has the base-frame center

$$
\theta_j=b_{\min}+\left(j+\frac12\right)\delta+\phi_s.
$$

A beam with sensor-frame bearing $b$ is assigned to

$$
j(b)=
\operatorname{clip}\!\left(
\left\lfloor\frac{b-b_{\min}}{\delta}\right\rfloor,
0,N-1
\right).
$$

The clipping puts a beam at the upper FOV endpoint in the last bin. With the nominal scan, $N=24$ and the sector centers run from approximately $-57.5^\circ$ to $+57.5^\circ$. The two centers nearest straight ahead are $-2.5^\circ$ and $+2.5^\circ$.

The code separately counts **expected** and **usable** rays in each sector. It constructs

$$
M=\operatorname{round}\frac{F}{\Delta b}+1
$$

evenly spaced expected bearings across the full reported FOV, including both endpoints. Write $E_j$ for the expected count in sector $j$, and $U_j$ for the usable rays actually received there. The observation flag is

$$
O_j=(E_j>0)\ \land\ (U_j\ge 0.80E_j).
$$

For example, a sector expecting 30 rays needs at least 24 usable rays. A truncated scan still has the same expected count, so a missing portion of the message reduces coverage. [Sector construction and coverage](vfh_navigation/histogram.py#L41)

### 2.4 The robot's footprint widens each obstacle's angular influence

The algorithms add a $0.10$ m margin $m$ to the $0.33$ m physical radius $r_b$ to form the circular footprint.

$$
R=r_b+m=0.43\ \mathrm m.
$$

Take an obstacle point $p=(p_x,p_y)$ in the base frame. Its range and bearing from the robot center are

$$
d=\sqrt{p_x^2+p_y^2},
\qquad
\beta=\operatorname{atan2}(p_y,p_x).
$$

To test a straight heading for a circular robot, treat the robot center as a point and place a disk of radius $R$ around the obstacle. For $d>R$, draw a tangent from the robot center to that disk. The radius to the tangent point is perpendicular to the tangent. The resulting right triangle has hypotenuse $d$, opposite side $R$, and angle $\alpha$ at the robot center. Thus

$$
\sin\alpha=\frac{R}{d},
\qquad
\boxed{\alpha=\arcsin(R/d)}.
$$

The code checks whether the **sector interval** overlaps this angular interval. The condition is

$$
\left|\operatorname{wrap}(\theta_j-\beta)\right|
\le \alpha+\frac{\delta}{2}.
$$

The half-sector term accounts for the width of the bin. A nearby obstacle affects more steering directions because $R/d$ grows as $d$ shrinks. When $d\le R$, the obstacle lies within the modeled clearance circle and the code sets every sector's density to $1$. [Footprint radius](vfh_navigation/models.py#L71) · [Angular obstacle inflation](vfh_navigation/histogram.py#L57)

### 2.5 Distance determines obstacle strength

An obstacle point outside the influence distance $D=1.50$ m contributes zero. For $R<d<D$, its contribution to every overlapping sector is

$$
w(d)=\left(1-\frac dD\right)^2.
$$

The quadratic is a chosen weighting law. Its derivative,

$$
w'(d)=-\frac{2}{D}\left(1-\frac dD\right),
$$

is negative inside the influence range and approaches zero at $D$. Close points therefore have stronger influence, and the weight tapers smoothly to zero at the cutoff.

Each sector uses the **strongest** contribution from current and remembered points that overlap it.

$$
\rho_j=
\max\!\left(
\{0\}
\cup
\left\{
w(d_i):
R<d_i<D,\
\left|\operatorname{wrap}(\theta_j-\beta_i)\right|
\le\arcsin(R/d_i)+\delta/2
\right\}
\right).
$$

The $d_i\le R$ rule overrides this expression by setting all $\rho_j=1$. Using the maximum means a second return with the same strength leaves a sector's density unchanged. The set of usable steering sectors is

$$
\boxed{\mathcal C=\{j: O_j\ \land\ \rho_j<\tau\}},
\qquad \tau=0.15.
$$

Under the default parameters, a single overlapping point reaches the density threshold at

$$
\left(1-\frac dD\right)^2=\tau
\quad\Longrightarrow\quad
d=D(1-\sqrt{\tau})\approx0.9191\ \mathrm m.
$$

The threshold is inclusive on the blocked side. A sector with $\rho_j=0.15$ is excluded. The $0.9191$ m distance applies to the angular score. The forward-distance gate later uses its own $0.45$ m threshold. [Density accumulation](vfh_navigation/histogram.py#L57) · [Heading eligibility](vfh_navigation/direction_selector.py#L23)

## 3. VFH chooses a heading

### 3.1 Steering cost

For a candidate heading $a=\theta_j$, let $\gamma$ be the current target bearing in the robot frame. Let $\Theta_{\mathrm{prev}}$ be the last selected heading stored in odometry coordinates. The controller expresses that heading relative to the current robot yaw $\psi$.

$$
a_{\mathrm{prev}}
=\operatorname{wrap}(\Theta_{\mathrm{prev}}-\psi).
$$

This keeps the steering preference attached to a direction in the environment as the robot rotates. The candidate cost is

$$
\begin{aligned}
J(a)={}&
3.0\,|\operatorname{wrap}(a-\gamma)|
+1.0\,|a|\\
&+1.0\,|\operatorname{wrap}(a-a_{\mathrm{prev}})|
+1.2\,\mathbf1\!\left[
G_{\mathrm{blocked}}
\land s\ne0
\land \operatorname{sign}(a)\ne s
\right].
\end{aligned}
$$

The third term is zero when no previous heading exists. The four terms have distinct effects.

| Cost term | Effect |
|---|---|
| Error to the target bearing | Favors headings that make progress toward the goal or waypoint. |
| Magnitude of the body-frame turn | Favors directions that require less turning from the current heading. |
| Error to the previous selected heading | Discourages switching between nearby directions as scans change. |
| Penalty for switching avoidance sides | Favors continuing a left or right detour while the target direction is blocked. |

Here $G_{\mathrm{blocked}}$ is true when the sector nearest the goal bearing is within $\delta/2+10^{-7}$ rad of that bearing, is observed, and has $\rho_j\ge0.15$. The avoidance side $s$ starts at zero. If the target is blocked and the selected turn exceeds $15^\circ$ in magnitude, the code remembers $s=\operatorname{sign}(a)$. It clears that preference after the target direction stays clear and within $20^\circ$ of straight ahead for $1.0$ continuous second of updates. [Heading cost and side preference](vfh_navigation/direction_selector.py#L23)

### 3.2 Hysteresis before switching headings

First, the controller finds the lowest-cost candidate $a_{\mathrm{best}}$. It also finds the current eligible candidate nearest $a_{\mathrm{prev}}$, called $a_{\mathrm{old}}$. The old heading keeps priority when the change in heading and the extra cost are within the hysteresis bounds.

$$
\begin{aligned}
|\operatorname{wrap}(a_{\mathrm{old}}-a_{\mathrm{prev}})|
&\le1.5\delta,\\
J(a_{\mathrm{old}})&\le J(a_{\mathrm{best}})+0.35.
\end{aligned}
$$

With $5^\circ$ bins, the first bound is $7.5^\circ$. A small cost improvement alone therefore has little effect on steering. The selected heading $a^*$ updates the stored world heading as $\Theta_{\mathrm{prev}}\gets\operatorname{wrap}(\psi+a^*)$. An empty candidate set yields a stop. [Heading hysteresis](vfh_navigation/direction_selector.py#L49)

## 4. The heading becomes forward speed and yaw rate

### 4.1 Forward observation and forward clearance

The code requires LiDAR coverage of a forward cross-section at $x=d_s$, with $d_s=0.45$ m. In base coordinates, the ends of that cross-section are $(d_s,-R)$ and $(d_s,+R)$. Subtracting the LiDAR position gives the vectors from the sensor to those ends. Taking their bearings gives

$$
\theta_-=
\operatorname{atan2}\!\left(
-R-s_y,\ \max(d_s-s_x,10^{-6})
\right),
\qquad
\theta_+=
\operatorname{atan2}\!\left(
R-s_y,\ \max(d_s-s_x,10^{-6})
\right).
$$

The $10^{-6}$ m lower bound keeps the forward denominator positive. At the nominal mount, $s_x=0.111125$ m and $s_y=0$, so the required arc is approximately $[-51.76^\circ,+51.76^\circ]$.

The `forward_observed` flag requires all of the following.

- The rotated LiDAR FOV contains the required arc.
- At least one sector overlaps the arc, and every overlapping sector is observed.
- At least one received beam points into the arc, and every such beam is usable.
- The advertised maximum range is at least $d_s+R=0.88$ m.

The code also computes a forward **distance** using a cone about the robot's forward axis. Its half-angle is

$$
\theta_{\mathrm{cone}}
=\operatorname{atan2}(R,d_s)\approx43.70^\circ.
$$

Among current and remembered points in this cone, the closest distance is

$$
d_{\mathrm{front}}=
\min_{i:\,|\beta_i|\le\theta_{\mathrm{cone}}} d_i,
$$

with $+\infty$ when the cone contains no such points. The arc checks what the LiDAR has observed. The cone distance measures how close the recorded obstacle evidence is in front of the robot. [Forward observation and distance checks](vfh_navigation/histogram.py#L73)

Finally, `facing_clear` tests the bins that include straight ahead. Define

$$
J_0=\{j:|\theta_j|\le\delta/2+10^{-7}\}.
$$

Then

$$
F_{\mathrm{clear}}=
(J_0\ne\varnothing)
\land
\bigwedge_{j\in J_0}
\left(O_j\land\rho_j<0.15\right).
$$

At the nominal mount, both the $-2.5^\circ$ and $+2.5^\circ$ sectors must pass this check. [Forward-sector check](vfh_navigation/velocity_controller.py#L35)

### 4.2 Angular velocity

With a selected heading $a^*$, measured yaw rate $\hat\omega$, and valid forward observation, the unsmoothed angular command is

$$
\omega_{\mathrm{target}}
=\operatorname{clip}
\left(
K_p a^*-K_d\hat\omega,\ -\omega_{\max},+\omega_{\max}
\right),
$$

where

$$
K_p=0.8,\qquad K_d=0.25,\qquad
\omega_{\max}=0.60\ \mathrm{rad/s}.
$$

The proportional term turns the robot toward the selected direction. The yaw-rate term damps rotation that is already underway. To see the relationship to a PD law, consider a fixed desired world heading $\Theta_d$. Locally, the error is $e=\Theta_d-\psi$, so $\dot e=-\dot\psi$. Then $K_p e+K_d\dot e=K_p e-K_d\dot\psi$. In the code, the selected sector supplies the angular error and odometry supplies the measured yaw rate.

If $F_{\mathrm{clear}}$ is true and **both** $|a^*|$ and $|\gamma|$ are strictly below $5^\circ$, the controller sets $\omega_{\mathrm{target}}=0$. The clear-sector condition lets small steering corrections survive when the forward direction is blocked.

The angular acceleration limit bounds the change from the previous command over the measured time step.

$$
\boxed{
\omega_k=
\omega_{k-1}
+\operatorname{clip}\!\left(
\omega_{\mathrm{target}}-\omega_{k-1},
-\dot\omega_{\max}\Delta t,\,
+\dot\omega_{\max}\Delta t
\right)
},
\qquad
\dot\omega_{\max}=0.80\ \mathrm{rad/s^2}.
$$

At a $0.10$ s tick, this permits a change of $0.08\ \mathrm{rad/s}$. An immediate stop sets the command and the stored angular command to zero. [Angular control law](vfh_navigation/velocity_controller.py#L17)

### 4.3 Linear velocity

The nominal forward speed scales with the magnitude of the turn selected by VFH.

$$
v_{\mathrm{nominal}}
=v_{\max}\max\!\left(0,1-\frac{|a^*|}{a_v}\right),
\qquad
v_{\max}=0.20\ \mathrm{m/s},
\qquad
a_v=0.45\ \mathrm{rad}\approx25.78^\circ.
$$

This is the line from full speed at $|a^*|=0$ to zero speed at $|a^*|=a_v$, clipped at zero. The final translation command is

$$
\boxed{
v_k=
\begin{cases}
v_{\mathrm{nominal}},&
F_{\mathrm{clear}}\ \land\ d_{\mathrm{front}}\ge 0.45\ \mathrm m,\\
0,&\text{otherwise}.
\end{cases}
}
$$

These equations apply after the input guards pass. A missing heading, insufficient forward observation, or invalid time or yaw rate produces $(v,\omega)=(0,0)$. When forward observation is valid and a clear turn exists, the robot can rotate with $v=0$. [Linear control law and stop guards](vfh_navigation/velocity_controller.py#L26)

### 4.4 Worked VFH example

Suppose the target is straight ahead, the robot is initially stationary, the scan coverage is complete, and the only nearby obstacle point is $p=(0.80,0.30)$ m in the base frame.

1. $d=\sqrt{0.80^2+0.30^2}=0.8544$ m and $\beta=20.56^\circ$.
2. The footprint adds $\alpha=\arcsin(0.43/0.8544)=30.22^\circ$. With the half-bin width, sector centers from approximately $-12.16^\circ$ to $53.27^\circ$ get the obstacle contribution.
3. The contribution is $(1-0.8544/1.50)^2=0.1852$, above the $0.15$ threshold. Both forward bins are blocked.
4. With no previous heading preference, the lowest-cost clear sector is $-12.5^\circ$. It requests a right turn. The raw yaw rate is $0.8(-12.5\pi/180)=-0.1745\ \mathrm{rad/s}$.
5. Starting at zero angular command, the slew limit gives $\omega=-0.08\ \mathrm{rad/s}$ on the first $0.10$ s tick. The blocked forward bins set $v=0$.

The command is **zero forward speed and a right turn**.

## 5. A* builds a grid the robot can traverse

### 5.1 Map coordinates, cell indices, and occupancy

Let the occupancy grid have width $W_g$, height $H_g$, and resolution $h$ metres per cell. The SLAM configuration uses $h=0.05$ m. Let the grid origin in `map` be translation $o$ and yaw $\phi_g$. For point $p^M$ in `map`,

$$
\bar p=\mathcal R(-\phi_g)(p^M-o),
\qquad
(i,j)=
\left(
\left\lfloor\frac{\bar p_x}{h}\right\rfloor,
\left\lfloor\frac{\bar p_y}{h}\right\rfloor
\right).
$$

Here $i$ is the column and $j$ is the row. The center of cell $(i,j)$ in `map` is

$$
C(i,j)=
o+\mathcal R(\phi_g)
h\begin{bmatrix}i+\tfrac12\\j+\tfrac12\end{bmatrix}.
$$

For occupancy value $M_{j,i}$, the raw obstacle mask is

$$
B_{\mathrm{raw}}(i,j)
=(M_{j,i}<0)\ \lor\ (M_{j,i}>25).
$$

Values $0$ through $25$ are eligible known-free cells. Unknown cells and values above the threshold are treated as obstacles in clearance checks. [Grid coordinates and occupancy](vfh_navigation/grid_map.py#L26) · [Map resolution](../my_robot_bringup/config/mapper_params_online_async.yaml#L35)

### 5.2 Conservative inflation for the search graph

Let $R_p$ be the footprint radius for the current planning pass. The grid blocks a candidate cell center when its distance to a raw obstacle cell center is at most

$$
R_{\mathrm{cell}}=R_p+\frac{\sqrt2}{2}h.
$$

In cell indices, an obstacle at $(i_o,j_o)$ blocks candidate $(i,j)$ when

$$
h\sqrt{(i-i_o)^2+(j-j_o)^2}
\le R_{\mathrm{cell}}+10^{-12}.
$$

The added distance $\sqrt2 h/2$ is half the square cell's diagonal. The Pythagorean theorem gives the distance from its center to a corner.

$$
\sqrt{(h/2)^2+(h/2)^2}=\frac{\sqrt2}{2}h.
$$

If a robot center is within $R_p$ of any point of the obstacle square, its distance to the square's center is at most $R_p+\sqrt2h/2$ by the triangle inequality. This gives a conservative cell-center mask. The border also blocks a cell center if its distance to the nearest map edge,

$$
d_{\mathrm{edge}}(i,j)=h\min\left(
i+\tfrac12,\,
j+\tfrac12,\,
W_g-i-\tfrac12,\,
H_g-j-\tfrac12
\right),
$$

is less than $R_p+h/2$. Cell indices outside the grid are blocked. [Cell inflation and map boundaries](vfh_navigation/grid_map.py#L38)

### 5.3 Continuous clearance along an edge

A route must be clear **between** waypoints as well as at them. In grid-local metres, let $a$ and $b$ be the proposed endpoints. The centerline is

$$
p(t)=a+t(b-a),\qquad 0\le t\le1.
$$

Sweeping a disk of radius $R_p$ along this line produces a capsule. The clearance condition for each raw occupied or unknown square $\mathcal B$ is

$$
\boxed{\min_{0\le t\le1}\operatorname{dist}\!\left(p(t),\mathcal B\right)>R_p.}
$$

Equality is rejected by the obstacle test. The boundary check requires both endpoints to lie in the rectangle inset by the footprint radius.

$$
[R_p,W_gh-R_p]\times[R_p,H_gh-R_p].
$$

That rectangle is convex, so if the endpoints are inside it, the centerline is inside it. The code then inspects raw obstacle cells whose squares can overlap the capsule's axis-aligned bounding box. On either axis, the lower cell index is $\max(0,\lceil(\min(a,b)-R_p)/h\rceil-1)$, and the exclusive upper index is $\min(N_g,\lfloor(\max(a,b)+R_p)/h\rfloor+1)$, where $N_g$ is the grid size along that axis. The lower-index adjustment includes a square whose upper edge exactly touches the bounding box. [Swept footprint and candidate cells](vfh_navigation/grid_map.py#L147)

For each candidate obstacle square, the distance check has three parts.

**1. Segment–square intersection.** Let the square have lower and upper corners $\ell,u$. Write $\Delta=b-a$. Along axis $d$, the centerline enters and leaves the square's coordinate interval at

$$
t_d^-=\min\left(\frac{\ell_d-a_d}{\Delta_d},
                        \frac{u_d-a_d}{\Delta_d}\right),
\qquad
t_d^+=\max\left(\frac{\ell_d-a_d}{\Delta_d},
                        \frac{u_d-a_d}{\Delta_d}\right).
$$

The segment intersects the square when the intersection of the two axis intervals and $[0,1]$ is nonempty.

$$
\max(0,t_x^-,t_y^-)\le\min(1,t_x^+,t_y^+).
$$

A parallel axis is handled by checking whether the constant coordinate lies in the square's interval. An intersection has distance zero. [Intersection test](vfh_navigation/grid_map.py#L164)

**2. Endpoint–square distance.** The nearest point in the square to an endpoint $x$ is obtained by clamping each coordinate to the square. The squared distance is

$$
d_{\mathcal B}^2(x)=
\sum_{d\in\{x,y\}}
\left[\max(\ell_d-x_d,\ x_d-u_d,\ 0)\right]^2.
$$

Both endpoints are tested against $R_p^2$. [Endpoint distance](vfh_navigation/grid_map.py#L179)

**3. Corner–segment distance.** For a corner $z$ of the square, minimize

$$
f(t)=\|a+t\Delta-z\|^2.
$$

Differentiating gives $f'(t)=2\Delta^\top(a+t\Delta-z)$. Setting it to zero and restricting the result to the segment gives

$$
t^*=\operatorname{clip}\!\left(
\frac{(z-a)^\top\Delta}{\|\Delta\|^2},0,1
\right),
\qquad
d_z^2=\|z-(a+t^*\Delta)\|^2.
$$

Each corner is checked against $R_p^2$. For a disjoint segment and square, the minimum is witnessed by an endpoint against the square or a square corner against the segment. For parallel edges with overlapping projections, one of those endpoint cases attains the same minimum. A stationary endpoint test is the case $a=b$. [Corner projection test](vfh_navigation/grid_map.py#L183)

For a configured radius of zero, `segment_clear` uses grid traversal. In scaled cell coordinates, the next crossing time on an axis is $(b_{\mathrm{edge}}-a_d)/\Delta_d$ and successive crossings are $1/|\Delta_d|$ apart. It advances on the earliest axis crossing and checks both side cells at a simultaneous corner crossing. The configured robot uses the positive-radius capsule calculation. [Zero-radius traversal](vfh_navigation/grid_map.py#L108)

## 6. A* finds a route through the grid

### 6.1 Neighbor edges and costs

The search tries the eight adjacent cell offsets

$$
(\Delta i,\Delta j)\in
\{-1,0,1\}^2\setminus\{(0,0)\}.
$$

Its edge cost in **grid units** is

$$
c(n,n')=
\sqrt{(\Delta i)^2+(\Delta j)^2}
=
\begin{cases}
1,&\text{horizontal or vertical},\\
\sqrt2,&\text{diagonal}.
\end{cases}
$$

The diagonal factor comes from Pythagoras. Multiplying the costs by $h$ expresses them in metres. The code uses the grid units directly since every edge cost has the same metre conversion.

An ordinary neighbor must be free in the inflated grid. For a diagonal step from $(i,j)$, both $(i+\Delta i,j)$ and $(i,j+\Delta j)$ must also be free. This prevents a diagonal jump through a blocked corner. The waypoint-to-waypoint edge must then pass the continuous clearance check above. [A* neighbor generation and relaxation](vfh_navigation/astar_planner.py#L74)

### 6.2 Exact start and goal positions

The robot and goal usually lie somewhere **inside** grid cells. The planner checks the exact start and goal for footprint clearance using `segment_clear(point, point)`. Unknown, occupied, and outside-map endpoint cells are rejected. A known-free endpoint can sometimes be safe even when the conservative mask blocks its cell center. In that case, or when the exact point cannot safely connect to its center, the search uses the **exact point** as that endpoint cell's waypoint. Edges to it still have to pass the capsule test.

If the start and goal share a cell and the exact segment between them is clear, the planner returns that segment directly. Otherwise, after search, it prepends the requested start, appends the requested goal, removes consecutive duplicate points, and validates the entire polyline. [Endpoint handling](vfh_navigation/astar_planner.py#L21) · [Route reconstruction](vfh_navigation/astar_planner.py#L63)

### 6.3 Deriving the octile heuristic

For cell $n=(i,j)$ and goal cell $g=(i_g,j_g)$, define

$$
d_x=|i-i_g|,\qquad d_y=|j-j_g|,
\qquad
D_{\min}=\min(d_x,d_y),\quad
D_{\max}=\max(d_x,d_y).
$$

On an unrestricted grid, take $D_{\min}$ diagonal steps. Each advances both axes. Then take $D_{\max}-D_{\min}$ straight steps along the remaining axis. The cost is

$$
\boxed{
H(n)=\sqrt2 D_{\min}+(D_{\max}-D_{\min})
=D_{\max}+(\sqrt2-1)D_{\min}.
}
$$

To show it is a lower bound, take any path with $s$ straight steps and $d$ diagonal steps. Each step can advance at most one unit along either axis, so $s+d\ge D_{\max}$. Counting total coordinate advances gives $s+2d\ge D_{\max}+D_{\min}$. Combining these two bounds,

$$
\begin{aligned}
s+\sqrt2\,d
&=(2-\sqrt2)(s+d)+(\sqrt2-1)(s+2d)\\
&\ge D_{\max}+(\sqrt2-1)D_{\min}.
\end{aligned}
$$

The constructed unrestricted path attains the bound. Obstacles and clearance checks remove edges from that grid, so $H$ remains a lower bound on every feasible route. The heuristic is also **consistent**. Taking any allowed edge from $n$ to $n'$, followed by the best unrestricted route from $n'$, is one unrestricted route from $n$. Thus

$$
H(n)\le c(n,n')+H(n').
$$

For example, a displacement of 5 cells by 3 cells has $H=2+3\sqrt2\approx6.2426$ grid units, or $0.3121$ m at $h=0.05$ m. [Octile heuristic in the code](vfh_navigation/astar_planner.py#L49) · [Hart, Nilsson, and Raphael's A* paper](https://doi.org/10.1109/TSSC.1968.300136)

### 6.4 Queue priority, relaxation, and optimality

Let $G(n)$ be the best known cost from the start to $n$. Initialize $G(\mathrm{start})=0$ and treat unseen costs as $+\infty$. The priority is

$$
F(n)=G(n)+H(n).
$$

On expanding $n$, an allowed edge to $n'$ proposes

$$
G_{\mathrm{trial}}(n')=G(n)+c(n,n').
$$

If $G_{\mathrm{trial}}(n')+10^{-12}<G(n')$, the planner updates $G(n')$, sets the parent of $n'$ to $n$, and pushes the updated priority. It uses insertion order to break equal-priority ties, then skips an outdated queue entry when its cost exceeds the recorded best by more than $10^{-12}$.

When the goal is popped, $H(\mathrm{goal})=0$. If a cheaper feasible route existed, some frontier cell on that route would have an $F$ value at most the cheaper route's cost, so the queue would expand it first. This is the grid-cost optimality argument. It applies to the **feasible graph for the current planning pass**. The graph uses cardinal and diagonal step costs even when an exact off-center endpoint changes the physical length of the first or last segment. The follower computes physical segment lengths from the coordinates of the returned path. [Queue and path reconstruction](vfh_navigation/astar_planner.py#L53)

### 6.5 The two clearance radii

The first search adds a tracking margin to the base clearance radius.

$$
R_{\mathrm{preferred}} = R+m = 0.43+0.10=0.53\ \mathrm m.
$$

If that search succeeds, it uses the result. When the preferred-radius search fails, it searches again with $R=0.43$ m. This gives first priority to finding a route with room for steering and localization error, then minimizes grid cost within the selected clearance pass. At $h=0.05$ m, the cell-center inflation radii are approximately $0.5654$ m and $0.4654$ m respectively. The continuous checks in each search use its actual footprint radius, $0.53$ m or $0.43$ m. [Two-pass clearance search](vfh_navigation/astar_planner.py#L93)

## 7. How the robot follows the A* route

### 7.1 Arc length and projection onto the route

For route vertices $P_0,\ldots,P_n$, define cumulative arc length by

$$
s_0=0,\qquad
s_{i+1}=s_i+\|P_{i+1}-P_i\|.
$$

Between vertices $P_i$ and $P_{i+1}$, the point at arc length $s$ is

$$
P(s)=P_i+
\operatorname{clip}\!\left(\frac{s-s_i}{s_{i+1}-s_i},0,1\right)
(P_{i+1}-P_i).
$$

The controller keeps a monotone cursor $s_c$ on this polyline. To update it, the follower projects the current map-frame robot position $p$ onto nearby route segments using the same dot-product projection derived for the capsule test. For $D_i=P_{i+1}-P_i$,

$$
u_i=
\operatorname{clip}\!\left(
\frac{(p-P_i)^\top D_i}{\max(\|D_i\|^2,10^{-12})},
0,1
\right),
\qquad
\tilde s_i=\max\!\left(s_c,\ s_i+u_i(s_{i+1}-s_i)\right).
$$

It skips segments ending before $s_c-10^{-9}$ and stops examining forward segments whose starting arc length exceeds $s_c+2L$, with $L=0.60$ m. This bounds the projection search near the current route position. A projection is eligible when the segment from $p$ to $P(\tilde s_i)$ clears the footprint. The closest eligible projection advances $s_c$, with the earlier arc length breaking equal-distance ties. If there is no eligible projection, the cursor stays at its previous value. [Polyline interpolation and projection](vfh_navigation/path_follower.py#L32)

### 7.2 Choosing the next local target

The lookahead ends at

$$
s_{\mathrm{lim}}=\min(s_n,s_c+L).
$$

The candidates are $s_{\mathrm{lim}}$, route vertices inside that interval, and 12 evenly spaced samples from $s_c$ to $s_{\mathrm{lim}}$. The follower tests them in descending arc-length order and takes the farthest available $s^*$ whose connector from the robot passes `segment_clear`. The target for VFH is

$$
q^O=T_{O\leftarrow M}\,P(s^*).
$$

The remaining route distance is

$$
D_{\mathrm{route}}=s_n-s_c+e_{\mathrm{route}},
$$

where $e_{\mathrm{route}}$ is the distance to the selected projection, or to the previous cursor point if the projection search found none. The extra term accounts for the robot being off the route. The $0.60$ m lookahead is measured **along the route**. Each proposed shortcut to a waypoint gets its own straight-connector footprint check. [Lookahead selection](vfh_navigation/path_follower.py#L77) · [Conversion of waypoint to odometry](vfh_navigation/navigation.py#L162)

### 7.3 Arrival, progress, and replanning

An episode succeeds when the robot's distance to the **final** goal $g_f^O$ falls below the position tolerance.

$$
D_f=\|p_r^O-g_f^O\|,
\qquad
\mathrm{SUCCEEDED}\ \Longleftrightarrow\ D_f<0.20\ \mathrm m.
$$

The progress monitor uses $D_f$ for plain VFH and $D_{\mathrm{route}}$ for VFH+A*. Route distance lets a detour register progress even during a portion that increases the straight-line distance to the final goal. [Arrival and remaining distance](vfh_navigation/navigation.py#L142)

Let $D(t)$ denote the mode's remaining distance and $t_0$ the oldest sample retained for the current $W=5.0$ s progress window. The measured progress toward completion is

$$
P=D(t_0)-D(t).
$$

The monitor also credits a turn that reduces the alignment error or changes the robot heading. Using target bearing $\gamma(t)$ and robot yaw $\psi(t)$,

$$
\begin{aligned}
P_{\mathrm{align}}&=R\max\left(0,|\gamma(t_0)|-|\gamma(t)|\right),\\
P_{\mathrm{yaw}}&=R\,|\operatorname{wrap}(\psi(t)-\psi(t_0))|.
\end{aligned}
$$

The factor $R$ converts angular change to a length scale using the circular arc relation $s=R\theta$. These terms are progress credits measured in metres. The monitor refreshes a translation reference whenever remaining distance drops by at least $\Delta_{\min}=0.15$ m from that reference. From the most recent refresh, turning credit is available for

$$
T_{\mathrm{grace}}=W+\frac{\pi}{\omega_{\max}}
=5+\frac{\pi}{0.60}
\approx10.24\ \mathrm s.
$$

The $\pi/\omega_{\max}$ term is the nominal time for a half-turn at maximum yaw rate. While the grace period applies, $P_{\mathrm{turn}}=\max(P_{\mathrm{align}},P_{\mathrm{yaw}})$. After it expires, $P_{\mathrm{turn}}=0$. The stuck condition is

$$
\boxed{
t-t_0\ge5.0\ \mathrm s
\quad\land\quad
P+P_{\mathrm{turn}}<0.15\ \mathrm m.
}
$$

Planning and input waits restart the progress window. The monitor counts a turn reversal when the angular command changes sign between meaningful turns, where $|\omega|>0.05\ \mathrm{rad/s}$. Small commands preserve the last meaningful turn sign. [Progress and turning calculations](vfh_navigation/progress_monitor.py#L40)

A stuck plain-VFH run stops with `stuck_without_global_planner`. VFH+A* drops the route and requests a new one. It also replans when a map change makes the remaining route invalid, when it cannot find a clear waypoint connector, or when route deviation exceeds $0.50$ m. Search submissions are at least $1.0$ s apart. A background result is accepted only for the current goal and map revisions. A stuck replan advances the retry counter if it fails or returns the same cell-sequence signature. A progress window reaching $0.15$ m resets that counter, and three counted attempts reach `stuck_replan_limit`. [Replan decisions and retry logic](vfh_navigation/navigation.py#L59)

## 8. The command at the wheels

`vfh_node.py` sends $v_k$ as `Twist.linear.x` and $\omega_k$ as `Twist.angular.z` on `/cmd_vel`. The ideal planar motion represented by this command is

$$
\dot x=v_k\cos\psi,\qquad
\dot y=v_k\sin\psi,\qquad
\dot\psi=\omega_k.
$$

Gazebo's differential drive system converts the limited command into left and right wheel rates. Let $b=0.4618$ m be the wheel separation and $r_w=0.089$ m the wheel radius. With left and right tangential velocities $v_L,v_R$,

$$
v=\frac{v_L+v_R}{2},
\qquad
\omega=\frac{v_R-v_L}{b}.
$$

Solving this pair of linear equations and using $v_{\mathrm{wheel}}=r_w\dot\phi$ gives

$$
\boxed{
\dot\phi_L=\frac{v-b\omega/2}{r_w},
\qquad
\dot\phi_R=\frac{v+b\omega/2}{r_w}.
}
$$

The corresponding command is applied to the two left and two right wheel joints. For the worked VFH example, $v=0$ and $\omega=-0.08\ \mathrm{rad/s}$ give approximately $+0.208\ \mathrm{rad/s}$ on the left and $-0.208\ \mathrm{rad/s}$ on the right. Gazebo computes the resulting motion and publishes the next scan and odometry. [ROS command publication](vfh_navigation/vfh_node.py#L223) · [Robot wheel configuration](../my_robot_bringup/urdf/my_robot.urdf#L303) · [Gazebo DiffDrive equations](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8_8.10.0/src/systems/diff_drive/DiffDrive.cc#L563-L589)

**A\* grid cost**, **remaining route distance**, and **distance driven** measure different quantities. The recorder's distance driven is the sum of consecutive odometry displacements during the run,

$$
L_{\mathrm{driven}}=\sum_k\|p_k^O-p_{k-1}^O\|.
$$

The reported LiDAR clearance uses current finite hits and the physical body radius, $C_{\mathrm{obs}}=\min_i\|p_i^B\|-r_b$. The observer takes the minimum finite value across the episode. These definitions relate the planned route, the robot's actual trajectory, and the clearance reported by its sensor. [LiDAR clearance calculation](vfh_navigation/histogram.py#L89) · [Trial measurements](../thesis_test/thesis_test/comparison_runner.py#L126)
