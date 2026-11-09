# Mechanical Design & 3-RPS Inverse Kinematics

The robot uses a **3-DOF Rotary Parallel Manipulator (3-RPS Stewart Platform)** driven by three symmetrically spaced NEMA 17 stepper motors at `120°` intervals. By coordinating the angles of the three crank arms (`M1`, `M2`, `M3`), the top plate can pitch (`θ_x`), roll (`θ_y`), and heave vertically (`Z`).

---

## 1. Geometric Parameters

The default mechanical dimensions configured in [`main/config.h`](../main/config.h) and [`main/kinematics.c`](../main/kinematics.c) are:

| Symbol | Parameter | Default Value | Description |
| :---: | :--- | :---: | :--- |
| $D_p$ | **Top Plate Diameter** | `250.0 mm` | Physical balancing surface diameter (configurable in Web UI; `160 mm` square also supported) |
| $R_p$ | **Platform Joint Radius** | `110.0 mm` | Radial distance from plate center to each upper ball joint (`220 mm` PCD) |
| $R_b$ | **Base Motor Shaft Radius** | `181.0 mm` (`7.125 in`) | Radial distance from base center to each motor shaft axis |
| $L_1$ ($L_c$) | **Lower Crank Arm Length** | `157.5 mm` (`6.20 in`) | Length of the servo/stepper horn attached to the NEMA 17 shaft |
| $L_2$ ($L_r$) | **Upper Pushrod Length** | `114.3 mm` (`4.50 in`) | Tie-rod length connecting the crank arm tip to the top plate ball joint |
| $h_0$ | **Nominal Home Height** | `114.3 mm` | Operating Z-height when all three crank arms are horizontal (`0°`) |
| $\alpha_i$ | **Actuator Azimuth Angles** | `330°, 210°, 90°` | Angular positions of `M1`, `M2`, and `M3` in the platform coordinate frame |

---

## 2. Coordinate Frame & Actuator Layout

Viewed from the overhead camera looking down at the plate:

```text
                        +Y_world (Camera Top)
                             Motor 3 (90°)
                                 [M3]
                                  |
                                  |
             -X_world ------------+------------ +X_world (0°)
                                 / \
                                /   \
                               /     \
                          [M2]         [M1]
                   Motor 2 (210°)   Motor 1 (330°)
                        -Y_world (Camera Bottom)
```

- **Motor 1 (`M1`, `330°`)**: Located at $\alpha_1 = 330^\circ$ ($\cos 330^\circ = +0.866$, $\sin 330^\circ = -0.500$).
- **Motor 2 (`M2`, `210°`)**: Located at $\alpha_2 = 210^\circ$ ($\cos 210^\circ = -0.866$, $\sin 210^\circ = -0.500$).
- **Motor 3 (`M3`, `90°`)**: Located at $\alpha_3 = 90^\circ$ ($\cos 90^\circ = 0.000$, $\sin 90^\circ = +1.000$).

---

## 3. Closed-Form Inverse Kinematics Derivation

Given desired plate tilt angles $\theta_x$ (tilt along the X-axis, in degrees), $\theta_y$ (tilt along the Y-axis, in degrees), and vertical heave offset $z_{\text{offset}}$ (in mm), the firmware computes the required crank angles $\phi_1, \phi_2, \phi_3$ at `1000 Hz` inside [`kinematics_calculate()`](../main/kinematics.c).

### Step 1: Upper Ball Joint Positions

For actuator $i \in \{1, 2, 3\}$ at azimuth angle $\alpha_i$, the horizontal coordinates of the upper platform joint are:

$$P_{x,i} = R_p \cos(\alpha_i), \qquad P_{y,i} = R_p \sin(\alpha_i)$$

Under small-to-moderate plate tilts $(\theta_x, \theta_y)$, the vertical height $P_{z,i}$ of each platform ball joint above the motor shaft plane is:

$$P_{z,i} = h_0 + z_{\text{offset}} - P_{x,i}\sin(\theta_x) - P_{y,i}\sin(\theta_y)$$

### Step 2: Radial Crank-to-Pushrod Triangle Solution

Each crank arm of length $L_1$ rotates in the vertical radial plane passing through the origin and azimuth $\alpha_i$. When the crank arm is at angle $\phi_i$ (where $\phi_i = 0^\circ$ is horizontal pointing inward toward the center, positive $\phi_i$ raises the joint, and negative $\phi_i$ lowers the joint):

- The radial distance from the base center to the crank tip is:
  $$r_{\text{crank}}(\phi_i) = R_b - L_1 \cos(\phi_i)$$
- The vertical height of the crank tip above the motor shaft is:
  $$z_{\text{crank}}(\phi_i) = L_1 \sin(\phi_i)$$

Let $\Delta R = R_b - R_p$ be the horizontal radial offset between the base pivot radius and the platform joint radius when the crank points inward. Enforcing the fixed length $L_2$ of the upper pushrod gives the constraint equation:

$$\left(\Delta R - L_1 \cos\phi_i\right)^2 + \left(P_{z,i} - L_1 \sin\phi_i\right)^2 = L_2^2$$

Expanding and collecting trigonometric terms in $\phi_i$:

$$A_i \cos\phi_i + B_i \sin\phi_i = C_i$$

where:

$$A_i = 2 L_1 \Delta R, \qquad B_i = 2 L_1 P_{z,i}, \qquad C_i = \Delta R^2 + P_{z,i}^2 + L_1^2 - L_2^2$$

Solving this classic harmonic equation yields the exact crank angle $\phi_i$:

$$\phi_i = \text{atan2}(B_i, A_i) - \arccos\!\left(\frac{C_i}{\sqrt{A_i^2 + B_i^2}}\right)$$

### Step 3: Stepper Pulse Conversion

With `200` full steps per revolution and `16×` microstepping (`3200 steps/rev`), each degree of crank rotation corresponds to:

$$\text{Steps per Degree} = \frac{3200}{360^\circ} \approx 8.8889\text{ steps/deg}$$

The target step count for motor $i$ is then:

$$\text{TargetSteps}_i = \text{round}\!\left(\left(\phi_i + \phi_{\text{trim},i}\right) \times 8.8889\right)$$

where $\phi_{\text{trim},i}$ combines the user's static calibration trim (`trim_m1`, `trim_m2`, `trim_m3`) and the autonomous 9-sector spatial level/mistake learning offset.
