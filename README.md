# Hexapod Robot: Kinematics and Control in CoppeliaSim

##  Technical Implementation

### 1. Forward Kinematics (FK)
The forward kinematics mapping determines the foot position $(x, y, z)$ based on the joint angles:
* **$\theta_1$**: Coxa joint (Yaw)
* **$\theta_2$**: Femur joint (Pitch)
* **$\theta_3$**: Tibia joint (Pitch)



Given the link lengths $L_1$ (Coxa), $L_2$ (Femur), and $L_3$ (Tibia), the analytical equations derived and implemented in the `FK_leg` function are:

$$x = \cos(\theta_1) \cdot [L_1 + L_2 \cos(\theta_2) + L_3 \cos(\theta_2 + \theta_3)]$$
$$y = \sin(\theta_1) \cdot [L_1 + L_2 \cos(\theta_2) + L_3 \cos(\theta_2 + \theta_3)]$$
$$z = L_2 \sin(\theta_2) + L_3 \sin(\theta_2 + \theta_3)$$

### 2. Inverse Kinematics (IK)
To follow a path, we invert the FK equations to find the required joint angles for a target $(x, y, z)$ position. This uses the **Law of Cosines** to solve for the "elbow" configuration.
#### Reachability Analysis
In the `IK_leg` function, a critical check was implemented for the knee angle ($\theta_3$):
$$\cos(\theta_3) = \frac{s^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
If $|\cos(\theta_3)| > 1$, the target point is outside the robot's workspace (the "singular" configuration). The code includes an `ok` flag to prevent the simulation from attempting impossible movements.

### 2. Path Following (Task Space Control)
The robot follows an arbitrary circular trajectory in Cartesian space. The controller:
1.  Generates a target $(x, y, z)$ on a circular path: $xd = xc + R\cos(2\pi ft)$.
2.  Solves the IK for those coordinates in real-time.
3.  Updates the joint target positions at a high frequency of **200Hz** ($dt = 0.005s$) for smooth motion.

### 3. PID Control Law
To ensure precise joint positioning, a closed-loop PID controller was implemented. This allows the robot to compensate for joint dynamics and maintain tracking accuracy.



The control law implemented is:
$$u(t) = K_p e(t) + K_i \int e(t)dt + K_d \frac{de(t)}{dt}$$

**Tuned Gains:**
* **$K_p = 3$**: High enough to provide a fast response.
* **$K_d = 0.4$**: Provides damping to prevent oscillations during rapid trajectory changes.
* **$K_i = 0.1$**: Corrects steady-state error without inducing significant lag.

---

