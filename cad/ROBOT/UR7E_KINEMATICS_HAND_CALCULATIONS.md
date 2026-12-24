---
title: "UR7e Kinematics – Hand Calculations"
subtitle: "Design III – 3D-Printer Tending Robot Cell"
date: "2026-11-21"
geometry: margin=0.8in
fontsize: 10.5pt
---

# Setup

Steps 1–6 derive the UR7e's forward and inverse kinematics entirely in symbols; Step 7 then puts in the robot's dimensions and one set of joint angles and checks that the arm comes back to the same angles.

- **Forward kinematics (FK):** joint angles $\theta_1 \dots \theta_6$ → the flange's position and orientation.
- **Inverse kinematics (IK):** a flange (or TCP) position and orientation → the joint angles.
- **Frames:** frame 0 = the robot's Base frame (Z up; the frame the pendant shows X, Y, Z in). Frame 6 = the tool flange (tool0, +Z out of the flange). TCP = a tool point fixed to the flange.
- **Pose of a frame:** a 4×4 matrix $T = \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix}$, where $R$ is the 3×3 rotation (its columns are the frame's x, y, z axes) and $p = (p_x, p_y, p_z)$ is its origin.
- **Short forms:** $c_i = \cos\theta_i$, $s_i = \sin\theta_i$; $c_{23} = \cos(\theta_2 + \theta_3)$, $s_{23} = \sin(\theta_2 + \theta_3)$; $c_{234} = \cos(\theta_2 + \theta_3 + \theta_4)$, $s_{234} = \sin(\theta_2 + \theta_3 + \theta_4)$.
- **Matrix entries:** $r_{ij}$ = row $i$, column $j$ of $R$; ${}^{i}T_{j}$ = pose of frame $j$ seen from frame $i$; $A_i = {}^{i-1}T_i$.

# Step 1 – DH parameters

The arm is described by one row of Denavit–Hartenberg (DH) parameters per joint; only the $\theta$ column changes as the robot moves.

| Joint $i$ | Name | $\theta_i$ | $d_i$ | $a_i$ | $\alpha_i$ |
|---|---|---|---|---|---|
| 1 | shoulder_pan | $\theta_1$ | $d_1$ | 0 | +90° |
| 2 | shoulder_lift | $\theta_2$ | 0 | $a_2$ | 0 |
| 3 | elbow | $\theta_3$ | 0 | $a_3$ | 0 |
| 4 | wrist_1 | $\theta_4$ | $d_4$ | 0 | +90° |
| 5 | wrist_2 | $\theta_5$ | $d_5$ | 0 | −90° |
| 6 | wrist_3 | $\theta_6$ | $d_6$ | 0 | 0 |

- $d_i$ = offset along the previous joint's z axis; $a_i$ = length along the new x axis; $\alpha_i$ = twist from the previous z axis to the new one, about x.
- $d_1$ = shoulder height, $a_2$ = upper arm, $a_3$ = forearm, $d_4$ = sideways offset of the wrist, $d_5$ and $d_6$ = the two wrist lengths. Their values for the UR7e are in Step 7.
- Joints 2, 3 and 4 all turn about parallel axes. That is what makes a closed-form IK possible.

# Step 2 – The six link matrices

Each DH row turns into one 4×4 matrix, the pose of frame $i$ seen from frame $i-1$:

$$
A_i = \begin{bmatrix}
c_i & -s_i\cos\alpha_i & s_i\sin\alpha_i & a_i c_i \\
s_i & c_i\cos\alpha_i & -c_i\sin\alpha_i & a_i s_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Put in each row of the table. With $\alpha = 90°$: $\cos\alpha = 0$, $\sin\alpha = 1$. With $\alpha = -90°$: $\cos\alpha = 0$, $\sin\alpha = -1$. With $\alpha = 0$: $\cos\alpha = 1$, $\sin\alpha = 0$.

$$
A_1 = \begin{bmatrix} c_1 & 0 & s_1 & 0 \\ s_1 & 0 & -c_1 & 0 \\ 0 & 1 & 0 & d_1 \\ 0 & 0 & 0 & 1 \end{bmatrix} \quad
A_2 = \begin{bmatrix} c_2 & -s_2 & 0 & a_2 c_2 \\ s_2 & c_2 & 0 & a_2 s_2 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix} \quad
A_3 = \begin{bmatrix} c_3 & -s_3 & 0 & a_3 c_3 \\ s_3 & c_3 & 0 & a_3 s_3 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

$$
A_4 = \begin{bmatrix} c_4 & 0 & s_4 & 0 \\ s_4 & 0 & -c_4 & 0 \\ 0 & 1 & 0 & d_4 \\ 0 & 0 & 0 & 1 \end{bmatrix} \quad
A_5 = \begin{bmatrix} c_5 & 0 & -s_5 & 0 \\ s_5 & 0 & c_5 & 0 \\ 0 & -1 & 0 & d_5 \\ 0 & 0 & 0 & 1 \end{bmatrix} \quad
A_6 = \begin{bmatrix} c_6 & -s_6 & 0 & 0 \\ s_6 & c_6 & 0 & 0 \\ 0 & 0 & 1 & d_6 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

Two identities used over and over in Step 3: $c_2c_3 - s_2s_3 = c_{23}$ and $s_2c_3 + c_2s_3 = s_{23}$ (angle-sum rules). The same rules give $c_{234}$ and $s_{234}$ from $c_{23}$, $s_{23}$, $c_4$, $s_4$.

# Step 3 – Forward kinematics

Multiplying the six matrices in order gives the flange pose; doing it one joint at a time keeps every intermediate result short.

$$ {}^{0}T_6 = A_1 A_2 A_3 A_4 A_5 A_6 $$

Two short names make the results readable. $W$ is how far the wrist reaches out horizontally in the arm's plane, and $H$ is how high it is:

$$ W = a_2 c_2 + a_3 c_{23}, \qquad H = d_1 + a_2 s_2 + a_3 s_{23} $$

**3a. ${}^{0}T_1 = A_1$** (from Step 2).

**3b. ${}^{0}T_2 = {}^{0}T_1 A_2$.** Each entry is a row of ${}^{0}T_1$ times a column of $A_2$. For example, row 1 × column 4 $= c_1(a_2c_2) + 0(a_2s_2) + s_1(0) + 0(1) = a_2c_1c_2$.

$$
{}^{0}T_2 = \begin{bmatrix} c_1 c_2 & -c_1 s_2 & s_1 & a_2 c_1 c_2 \\ s_1 c_2 & -s_1 s_2 & -c_1 & a_2 s_1 c_2 \\ s_2 & c_2 & 0 & d_1 + a_2 s_2 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**3c. ${}^{0}T_3 = {}^{0}T_2 A_3$.** The angle-sum rules collapse the products. For example, row 1 × column 1 $= c_1c_2c_3 - c_1s_2s_3 = c_1(c_2c_3 - s_2s_3) = c_1c_{23}$.

$$
{}^{0}T_3 = \begin{bmatrix} c_1 c_{23} & -c_1 s_{23} & s_1 & c_1 W \\ s_1 c_{23} & -s_1 s_{23} & -c_1 & s_1 W \\ s_{23} & c_{23} & 0 & H \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**3d. ${}^{0}T_4 = {}^{0}T_3 A_4$.** Joint 4 is parallel to joints 2 and 3, so its angle adds on ($c_{234}$, $s_{234}$), and $d_4$ shifts the origin sideways along $z_3 = (s_1, -c_1, 0)$.

$$
{}^{0}T_4 = \begin{bmatrix} c_1 c_{234} & s_1 & c_1 s_{234} & c_1 W + d_4 s_1 \\ s_1 c_{234} & -c_1 & s_1 s_{234} & s_1 W - d_4 c_1 \\ s_{234} & 0 & -c_{234} & H \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**3e. ${}^{0}T_5 = {}^{0}T_4 A_5$.** $d_5$ moves the origin along $z_4 = (c_1s_{234},\ s_1s_{234},\ -c_{234})$.

$$
{}^{0}T_5 = \begin{bmatrix}
c_1 c_{234} c_5 + s_1 s_5 & -c_1 s_{234} & s_1 c_5 - c_1 c_{234} s_5 & c_1 W + d_4 s_1 + d_5 c_1 s_{234} \\
s_1 c_{234} c_5 - c_1 s_5 & -s_1 s_{234} & -c_1 c_5 - s_1 c_{234} s_5 & s_1 W - d_4 c_1 + d_5 s_1 s_{234} \\
s_{234} c_5 & c_{234} & -s_{234} s_5 & H - d_5 c_{234} \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**3f. ${}^{0}T_6 = {}^{0}T_5 A_6$.** Joint 6 turns columns 1 and 2 about the flange axis, and $d_6$ moves the origin along $z_5$ (column 3, which $A_6$ leaves unchanged). This is the full forward kinematics:

$$
\begin{aligned}
r_{11} &= c_6 (c_1 c_{234} c_5 + s_1 s_5) - s_6 c_1 s_{234} \\
r_{21} &= c_6 (s_1 c_{234} c_5 - c_1 s_5) - s_6 s_1 s_{234} \\
r_{31} &= c_6 s_{234} c_5 + s_6 c_{234} \\[4pt]
r_{12} &= -s_6 (c_1 c_{234} c_5 + s_1 s_5) - c_6 c_1 s_{234} \\
r_{22} &= -s_6 (s_1 c_{234} c_5 - c_1 s_5) - c_6 s_1 s_{234} \\
r_{32} &= -s_6 s_{234} c_5 + c_6 c_{234} \\[4pt]
r_{13} &= s_1 c_5 - c_1 c_{234} s_5 \\
r_{23} &= -c_1 c_5 - s_1 c_{234} s_5 \\
r_{33} &= -s_{234} s_5
\end{aligned}
$$

$$
\begin{aligned}
p_x &= c_1 W + d_4 s_1 + d_5 c_1 s_{234} + d_6 r_{13} \\
p_y &= s_1 W - d_4 c_1 + d_5 s_1 s_{234} + d_6 r_{23} \\
p_z &= H - d_5 c_{234} + d_6 r_{33}
\end{aligned}
$$

The orientation is $R = [r_{ij}]$; the flange position is $p = (p_x, p_y, p_z)$. Step 5 turns $R$ into the pendant's RX, RY, RZ.

# Step 4 – Adding a TCP

A TCP is one more fixed transform on the end of the chain. Write the TCP's offset from the flange as a rotation $R_t$ and a position $p_t = (x_t, y_t, z_t)$, both measured in the flange frame:

$$ {}^{6}T_{TCP} = \begin{bmatrix} R_t & p_t \\ 0 & 1 \end{bmatrix}, \qquad {}^{0}T_{TCP} = {}^{0}T_6 \; {}^{6}T_{TCP} $$

Multiplying the block matrices out:

$$ R_{TCP} = R \, R_t, \qquad p_{TCP} = p + R \, p_t = p + x_t \, x_6 + y_t \, y_6 + z_t \, z_6 $$

where $x_6, y_6, z_6$ are columns 1, 2 and 3 of $R$. So the TCP sits $x_t$ along the flange's x axis, $y_t$ along its y axis and $z_t$ along its z axis.

- **A TCP straight out of the flange** ($x_t = y_t = 0$, $R_t = I$) only moves the point: $p_{TCP} = p + z_t z_6$, $R_{TCP} = R$.
- **A TCP tilted by angle $\beta$ about the flange's y axis** (like tcp_parts and tcp_clean) has

$$ R_t = R_y(\beta) = \begin{bmatrix} \cos\beta & 0 & \sin\beta \\ 0 & 1 & 0 \\ -\sin\beta & 0 & \cos\beta \end{bmatrix} $$

**Going backwards, for IK:** given a TCP target $(R_{TCP}, p_{TCP})$, find the flange target first by undoing the TCP. Since $R_t$ is a rotation, its inverse is its transpose:

$$ R = R_{TCP} \, R_t^{T}, \qquad p = p_{TCP} - R \, p_t $$

# Step 5 – Rotation matrix ↔ pendant RX, RY, RZ

The pendant (and the Inventor rule) gives orientation as a rotation vector: a unit axis $k = (k_x, k_y, k_z)$ and an angle $\varphi$ about it, combined as $(RX, RY, RZ) = \varphi k$.

**5a. Rotation vector → matrix** (Rodrigues' formula; use it to turn a typed-in target into $R$ before IK).

$$ \varphi = \sqrt{RX^2 + RY^2 + RZ^2}, \qquad k = \frac{1}{\varphi}\begin{bmatrix} RX \\ RY \\ RZ \end{bmatrix} $$

$$
R = \begin{bmatrix}
c + k_x^2 v & k_x k_y v - k_z s & k_x k_z v + k_y s \\
k_y k_x v + k_z s & c + k_y^2 v & k_y k_z v - k_x s \\
k_z k_x v - k_y s & k_z k_y v + k_x s & c + k_z^2 v
\end{bmatrix}, \qquad c = \cos\varphi,\; s = \sin\varphi,\; v = 1 - \cos\varphi
$$

If $\varphi = 0$ there is no rotation and $R = I$.

**5b. Matrix → rotation vector** (use it after FK). Two facts about the matrix above give $\varphi$ and $k$ back:

1. Adding the diagonal: $r_{11} + r_{22} + r_{33} = 3c + v(k_x^2 + k_y^2 + k_z^2) = 3c + (1 - c) = 1 + 2c$.
2. Subtracting opposite off-diagonal entries cancels the $v$ terms: $r_{32} - r_{23} = 2s k_x$, $r_{13} - r_{31} = 2s k_y$, $r_{21} - r_{12} = 2s k_z$.

So:

$$
\varphi = \arccos\!\left(\frac{r_{11} + r_{22} + r_{33} - 1}{2}\right), \qquad
k = \frac{1}{2\sin\varphi}\begin{bmatrix} r_{32} - r_{23} \\ r_{13} - r_{31} \\ r_{21} - r_{12} \end{bmatrix}, \qquad
\begin{bmatrix} RX \\ RY \\ RZ \end{bmatrix} = \varphi \, k
$$

- $\varphi = 0$: $(RX, RY, RZ) = (0, 0, 0)$.
- $\varphi = 180°$: $\sin\varphi = 0$ and the division fails. Use the diagonal instead: $r_{ii} = -1 + 2k_i^2$, so $k_i = \sqrt{(r_{ii} + 1)/2}$, with the signs of the pairs set by $r_{12} = 2k_xk_y$, $r_{13} = 2k_xk_z$, $r_{23} = 2k_yk_z$.

# Step 6 – Inverse kinematics

IK solves the Step 3 equations backwards: given $R = [r_{ij}]$ and $p = (p_x, p_y, p_z)$, find $\theta_1 \dots \theta_6$. The order is $\theta_1$, $\theta_5$, $\theta_6$, then $(\theta_2 + \theta_3 + \theta_4)$, $\theta_3$, $\theta_2$ and finally $\theta_4$. If the target is a TCP, first turn it into a flange target with Step 4.

**6a. Wrist point.** Step back from the flange along its own z axis, $z_6 = (r_{13}, r_{23}, r_{33})$, by $d_6$. From 3f, this removes every $d_6$ term:

$$
\begin{aligned}
p_{5x} &= p_x - d_6 r_{13} = c_1 (W + d_5 s_{234}) + d_4 s_1 \\
p_{5y} &= p_y - d_6 r_{23} = s_1 (W + d_5 s_{234}) - d_4 c_1 \\
p_{5z} &= p_z - d_6 r_{33} = H - d_5 c_{234}
\end{aligned}
$$

**6b. $\theta_1$ (shoulder_pan).** Multiply $p_{5x}$ by $s_1$ and $p_{5y}$ by $c_1$ and subtract. The $(W + d_5 s_{234})$ terms cancel:

$$ p_{5x} s_1 - p_{5y} c_1 = d_4 (s_1^2 + c_1^2) = d_4 $$

Write the wrist point in polar form, $p_{5x} = \rho\cos\psi$ and $p_{5y} = \rho\sin\psi$. Then the left side is $\rho(s_1\cos\psi - c_1\sin\psi) = \rho\sin(\theta_1 - \psi)$:

$$ \rho = \sqrt{p_{5x}^2 + p_{5y}^2}, \quad \psi = \operatorname{atan2}(p_{5y}, p_{5x}), \quad \sin(\theta_1 - \psi) = \frac{d_4}{\rho} $$

$$ \theta_1 = \psi + \arcsin\!\left(\frac{d_4}{\rho}\right) \quad \text{or} \quad \theta_1 = \psi + 180^\circ - \arcsin\!\left(\frac{d_4}{\rho}\right) $$

The two answers are the shoulder on the left or the right. No answer if $\rho < d_4$: the target is inside the column straight above the base.

**6c. $\theta_5$ (wrist_2).** Do the same with the flange position from 3f. Every term cancels except $d_4$ and the $d_6$ term:

$$ p_x s_1 - p_y c_1 = d_4 + d_6 (r_{13} s_1 - r_{23} c_1), \qquad r_{13} s_1 - r_{23} c_1 = c_5 (s_1^2 + c_1^2) = c_5 $$

$$ \theta_5 = \pm \arccos\!\left(\frac{p_x s_1 - p_y c_1 - d_4}{d_6}\right) $$

The ± is the wrist flipped or not. No answer if the bracket is outside −1 to 1.

**6d. $\theta_6$ (wrist_3).** Combine the first two columns of $R$ the same way:

$$ r_{11} s_1 - r_{21} c_1 = c_6 s_5, \qquad r_{12} s_1 - r_{22} c_1 = -s_6 s_5 $$

$$ \theta_6 = \operatorname{atan2}\!\left(\frac{-r_{12} s_1 + r_{22} c_1}{s_5},\; \frac{r_{11} s_1 - r_{21} c_1}{s_5}\right) $$

If $s_5 = 0$ the wrist is singular (joints 4 and 6 line up) and $\theta_6$ can be anything; pick 0.

**6e. $\theta_{234} = \theta_2 + \theta_3 + \theta_4$.** From column 3 of $R$ in 3f, $r_{33} = -s_{234}s_5$, and $r_{13}c_1 + r_{23}s_1 = -c_{234}s_5$:

$$ \theta_{234} = \operatorname{atan2}\!\left(\frac{-r_{33}}{s_5},\; \frac{-(r_{13} c_1 + r_{23} s_1)}{s_5}\right) $$

**6f. The arm's plane.** Undo the known parts of 6a to get $W$ and $H$, then name the two numbers the planar arm ($a_2$, $a_3$) must reach:

$$ x = W = p_{5x} c_1 + p_{5y} s_1 - d_5 s_{234}, \qquad y = H - d_1 = p_{5z} + d_5 c_{234} - d_1 $$

By the definitions of $W$ and $H$ in Step 3:

$$ x = a_2 c_2 + a_3 c_{23}, \qquad y = a_2 s_2 + a_3 s_{23} $$

**6g. $\theta_3$ (elbow).** Square and add. With $c_2c_{23} + s_2s_{23} = \cos(\theta_{23} - \theta_2) = c_3$:

$$ x^2 + y^2 = a_2^2 + a_3^2 + 2 a_2 a_3 c_3 \quad\Rightarrow\quad \theta_3 = \pm \arccos\!\left(\frac{x^2 + y^2 - a_2^2 - a_3^2}{2 a_2 a_3}\right) $$

The ± is elbow up or down. No answer if the bracket is outside −1 to 1: the target is out of reach.

**6h. $\theta_2$ (shoulder_lift).** Expand $c_{23} = c_2c_3 - s_2s_3$ and $s_{23} = s_2c_3 + c_2s_3$, and collect with $k_1 = a_2 + a_3c_3$ and $k_2 = a_3s_3$:

$$ x = k_1 c_2 - k_2 s_2, \qquad y = k_1 s_2 + k_2 c_2 $$

That is the point $(k_1, k_2)$ rotated by $\theta_2$, so its angle is $\operatorname{atan2}(k_2, k_1) + \theta_2$:

$$ \theta_2 = \operatorname{atan2}(y, x) - \operatorname{atan2}(a_3 s_3,\; a_2 + a_3 c_3) $$

**6i. $\theta_4$ (wrist_1).**

$$ \theta_4 = \theta_{234} - \theta_2 - \theta_3 $$

Bring each angle into −180° to 180° (add or subtract 360°) at the end.

**Number of answers.** $\theta_1$ has 2 choices, $\theta_5$ has 2 and $\theta_3$ has 2, so a reachable target has up to 2 × 2 × 2 = 8 joint sets. Each choice changes the angles worked out after it. The Inventor rule keeps the set with the smallest total change from where the arm is now, after shifting each angle by ±360° to its nearest copy (UR joints turn ±360°).

# Step 7 – Try it with numbers

With the UR7e's dimensions and $\theta = (40°, -70°, 100°, -120°, -60°, 20°)$, FK puts the flange at (−330.22, −516.11, 279.51) mm, and IK brings back exactly those six angles. Keep 4 decimals; by hand, expect the last digit to drift by 1.

**7a. Robot dimensions (mm).** UR7e, the same as the UR5e (Universal Robots, "DH parameters for calculations of kinematics and dynamics"):

| $d_1$ | $a_2$ | $a_3$ | $d_4$ | $d_5$ | $d_6$ |
|---|---|---|---|---|---|
| 162.5 | −425.0 | −392.2 | 133.3 | 99.7 | 99.6 |

Quick check with the arm straight up, $\theta = (0, -90°, 0, -90°, 0, 0)$: Step 3 gives $p = (0,\ -d_4 - d_6,\ d_1 - a_2 - a_3 + d_5) = (0, -232.9, 1079.4)$, the pendant's reading.

**7b. Sines and cosines.**

| | cos | sin |
|---|---|---|
| $\theta_1 = 40°$ | $c_1 = 0.7660$ | $s_1 = 0.6428$ |
| $\theta_2 = -70°$ | $c_2 = 0.3420$ | $s_2 = -0.9397$ |
| $\theta_3 = 100°$ | $c_3 = -0.1736$ | $s_3 = 0.9848$ |
| $\theta_4 = -120°$ | $c_4 = -0.5000$ | $s_4 = -0.8660$ |
| $\theta_5 = -60°$ | $c_5 = 0.5000$ | $s_5 = -0.8660$ |
| $\theta_6 = 20°$ | $c_6 = 0.9397$ | $s_6 = 0.3420$ |
| $\theta_2+\theta_3 = 30°$ | $c_{23} = 0.8660$ | $s_{23} = 0.5000$ |
| $\theta_2+\theta_3+\theta_4 = -90°$ | $c_{234} = 0$ | $s_{234} = -1$ |

**7c. Forward kinematics (Step 3).**

- $W = a_2c_2 + a_3c_{23} = (-425.0)(0.3420) + (-392.2)(0.8660) = -145.3586 - 339.6552 = -485.0137$
- $H = d_1 + a_2s_2 + a_3s_{23} = 162.5 + 399.3694 - 196.1 = 365.7694$
- $r_{13} = s_1c_5 - c_1c_{234}s_5 = (0.6428)(0.5) - 0 = 0.3214$
- $r_{23} = -c_1c_5 - s_1c_{234}s_5 = -(0.7660)(0.5) - 0 = -0.3830$
- $r_{33} = -s_{234}s_5 = -(-1)(-0.8660) = -0.8660$
- $r_{11} = c_6(c_1c_{234}c_5 + s_1s_5) - s_6c_1s_{234} = 0.9397(0 - 0.5567) - 0.3420(0.7660)(-1) = -0.5231 + 0.2620 = -0.2611$
- $r_{21} = c_6(s_1c_{234}c_5 - c_1s_5) - s_6s_1s_{234} = 0.9397(0 + 0.6634) + 0.2198 = 0.8433$
- $r_{31} = c_6s_{234}c_5 + s_6c_{234} = (0.9397)(-1)(0.5) + 0 = -0.4698$
- $r_{12} = -s_6(c_1c_{234}c_5 + s_1s_5) - c_6c_1s_{234} = -0.3420(-0.5567) + 0.7198 = 0.9102$
- $r_{22} = -s_6(s_1c_{234}c_5 - c_1s_5) - c_6s_1s_{234} = -0.3420(0.6634) + 0.6040 = 0.3771$
- $r_{32} = -s_6s_{234}c_5 + c_6c_{234} = -0.3420(-1)(0.5) + 0 = 0.1710$
- $p_x = c_1W + d_4s_1 + d_5c_1s_{234} + d_6r_{13} = -371.5421 + 85.6836 - 76.3746 + 32.0108 = \mathbf{-330.2223}$
- $p_y = s_1W - d_4c_1 + d_5s_1s_{234} + d_6r_{23} = -311.7608 - 102.1137 - 64.0859 - 38.1490 = \mathbf{-516.1095}$
- $p_z = H - d_5c_{234} + d_6r_{33} = 365.7694 - 0 - 86.2561 = \mathbf{279.5132}$

$$
{}^{0}T_6 = \begin{bmatrix} -0.2611 & 0.9102 & 0.3214 & -330.2223 \\ 0.8433 & 0.3771 & -0.3830 & -516.1095 \\ -0.4698 & 0.1710 & -0.8660 & 279.5132 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**7d. With tcp_plate (Step 4).** $z_t = 140$ straight out: $p_{TCP} = p + 140\,(0.3214, -0.3830, -0.8660) = (-285.2272, -569.7326, 158.2697)$ mm, same $R$.

**7e. Pendant RX, RY, RZ (Step 5b).**

- $r_{11} + r_{22} + r_{33} = -0.2611 + 0.3771 - 0.8660 = -0.7500$, so $\cos\varphi = (-0.7500 - 1)/2 = -0.8750$, $\varphi = 151.04°$, $\sin\varphi = 0.4841$
- $(r_{32} - r_{23},\ r_{13} - r_{31},\ r_{21} - r_{12}) = (0.5540, 0.7912, -0.0669)$; divided by $2\sin\varphi = 0.9682$: $k = (0.5722, 0.8172, -0.0692)$
- $(RX, RY, RZ) = 151.04° \times k = \mathbf{(86.43°,\ 123.43°,\ -10.45°)}$

**7f. Inverse kinematics (Step 6), starting only from ${}^{0}T_6$ above.**

1. **Wrist point:** $p_5 = p - 99.6\,(0.3214, -0.3830, -0.8660) = (-362.2331, -477.9605, 365.7694)$.
2. **$\theta_1$:** $\rho = \sqrt{362.2331^2 + 477.9605^2} = 599.7158$; $\psi = \operatorname{atan2}(-477.9605, -362.2331) = -127.16°$; $\arcsin(133.3/599.7158) = 12.84°$. So $\theta_1 = -127.16 + 12.84 = -114.31°$, or $-127.16 + 180 - 12.84 = \mathbf{40.00°}$. Take 40.00°: $s_1 = 0.6428$, $c_1 = 0.7660$.
3. **$\theta_5$:** $p_x s_1 - p_y c_1 - d_4 = -212.2628 + 395.3628 - 133.3 = 49.80$; $49.80/99.6 = 0.5000$, so $\theta_5 = \pm 60.00°$. Take $\mathbf{-60.00°}$: $s_5 = -0.8660$.
4. **$\theta_6$:** $-r_{12}s_1 + r_{22}c_1 = -0.5851 + 0.2889 = -0.2962$; $r_{11}s_1 - r_{21}c_1 = -0.1678 - 0.6460 = -0.8138$. Divided by $s_5$: $(0.3420, 0.9397)$. $\theta_6 = \operatorname{atan2}(0.3420, 0.9397) = \mathbf{20.00°}$.
5. **$\theta_{234}$:** $-r_{33}/s_5 = 0.8660/(-0.8660) = -1$; $r_{13}c_1 + r_{23}s_1 = 0.2462 - 0.2462 = 0$, so the second argument is 0. $\theta_{234} = \operatorname{atan2}(-1, 0) = -90.00°$.
6. **$x$ and $y$:** $x = p_{5x}c_1 + p_{5y}s_1 - d_5s_{234} = -277.4867 - 307.2271 + 99.7 = -485.0137$; $y = p_{5z} + d_5c_{234} - d_1 = 365.7694 + 0 - 162.5 = 203.2694$. (They match $W$ and $H - d_1$ from 7c.)
7. **$\theta_3$:** $x^2 + y^2 = 276\,556.7$; $(276\,556.7 - 180\,625.0 - 153\,820.8)/(2 \times (-425.0)(-392.2)) = -57\,889.1/333\,370 = -0.1736$, so $\theta_3 = \pm 100.00°$. Take $\mathbf{100.00°}$: $s_3 = 0.9848$, $c_3 = -0.1736$.
8. **$\theta_2$:** $k_1 = a_2 + a_3c_3 = -425.0 + 68.1048 = -356.8952$; $k_2 = a_3s_3 = -386.2416$. $\operatorname{atan2}(y, x) = \operatorname{atan2}(203.2694, -485.0137) = 157.26°$; $\operatorname{atan2}(k_2, k_1) = -132.74°$. $\theta_2 = 157.26 + 132.74 = 290.00° = \mathbf{-70.00°}$.
9. **$\theta_4$:** $\theta_{234} - \theta_2 - \theta_3 = -90 + 70 - 100 = \mathbf{-120.00°}$.

Result: $\theta = (40.00°, -70.00°, 100.00°, -120.00°, -60.00°, 20.00°)$, the angles we started with. Taking the other branch at steps 2, 3 or 7 gives the 7 other joint sets that reach the same flange pose.

**Source for the DH parameters:** Universal Robots, "DH parameters for calculations of kinematics and dynamics," https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
