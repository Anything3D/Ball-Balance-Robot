# Control Theory, Vision Pipeline & Autonomous Learning Architecture

This document explains the real-time vision, state estimation, non-linear control, online spatial learning, and trajectory tracking algorithms implemented in [`main/robot_logic.c`](../main/robot_logic.c) and [`main/vision_math.c`](../main/vision_math.c).

---

## 1. High-Speed Vision & Sub-Pixel Tracking (`50 Hz`)

1. **MIPI-CSI Acquisition**:
   - The OV5647 sensor streams high-rate frames over 2-lane MIPI-CSI into the ESP32-P4 ISP pipeline.
   - Frames are downscaled to `320×240` (`RGB565`) for zero-latency ball segmentation while simultaneously feeding the hardware JPEG encoder for live MJPEG browser streaming.
2. **Spatial Mask & Specular Glare Rejection**:
   - Pixels outside the calibrated platform boundary (circular radius `plate_r_px` or oriented 4-corner polygon) are rejected immediately.
   - Pixels matching the configured HSV range (`H`, `S`, `V` min/max) are accumulated into a connected-component / centroid pass with automatic **hot-pixel and glare rejection** so bright overhead LED reflections on the dark plate are never mistaken for the orange ball.
3. **Sub-Pixel Centroid & Coordinate Transformation**:
   - The raw pixel centroid $(u, v)$ is converted to physical millimeters $(x_{\text{raw}}, y_{\text{raw}})$ relative to the calibrated plate center $(c_x, c_y)$ using the calibrated scale factor:
     $$\text{mm\_per\_px} = \frac{R_{\text{plate,mm}}}{R_{\text{plate,px}}}$$
   - Optional axis inversions (`Invert X`, `Invert Y`) and rotation by `cam_angle_offset` align the camera axes with the physical actuator coordinate frame.

---

## 2. Steady-State Kalman Velocity Filter & Latency Compensation

To eliminate finite-difference quantization noise at `50 Hz` while maintaining zero phase lag during fast ball motion, the firmware runs a 2-state α–β steady-state **Kalman filter** on each axis $(x, v_x)$ and $(y, v_y)$:

$$\begin{aligned}
\hat{x}_{\text{pred}} &= \hat{x}_{k-1} + \hat{v}_{x,k-1}\,\Delta t \\
r_x &= x_{\text{meas},k} - \hat{x}_{\text{pred}} \\
\hat{x}_k &= \hat{x}_{\text{pred}} + \alpha\, r_x \\
\hat{v}_{x,k} &= \hat{v}_{x,k-1} + \frac{\beta}{\Delta t}\, r_x
\end{aligned}$$

with gains $\alpha = 0.55$ and $\beta = 0.18$, followed by a secondary velocity smoothing filter ($\alpha_v = 0.65$).

### Lookahead Latency Prediction

Because camera exposure, ISP readout, and stepper mechanical response introduce ~`55 ms` of transport delay, the controller evaluates position error using a **phase-lead lookahead position** ($t_{\text{lookahead}} = 0.055\text{ s}$):

$$x_{\text{lead}} = \hat{x} + 0.055\,\hat{v}_x, \qquad y_{\text{lead}} = \hat{y} + 0.055\,\hat{v}_y$$

---

## 3. Closed-Loop Balancing Controller

The inner balancing law computes desired plate tilt angles $(\theta_x, \theta_y)$ by combining five physical control terms:

```mermaid
flowchart TD
    CAM["OV5647 MIPI-CSI (50 Hz)"] --> VISION["HSV Segmentation + Centroid (x, y)"]
    VISION --> KALMAN["α-β Kalman Filter (x, y, vx, vy)"]
    TRICK["Continuous Trajectory Generator (tx, ty, tvx, tvy, tax, tay)"] --> ERR["Tracking Error & Phase-Lead (ex_lead, ey_lead)"]
    KALMAN --> ERR
    ERR --> PD["Proportional + Corner Boost + Damping (Kp, Kd)"]
    ERR --> STICTION["Static Stiction Breakaway Boost"]
    ERR --> INT["Full-Plate Anti-Overshoot Integrator (Ki)"]
    KALMAN --> ML["9-Sector Spatial Level & Mistake Learner"]
    PD --> SUM(("Total Tilt Command"))
    STICTION --> SUM
    INT --> SUM
    ML --> SUM
    SUM --> IK["3-RPS Inverse Kinematics + Slew Limiter (1000 Hz)"]
    IK --> TMC["3× TMC2209 Steppers (M1, M2, M3)"]
```

### 1. Proportional + Radial Edge Boost
$$u_{P,x} = K_p^{\text{eff}} \left(1 + 0.0022\, r_{\text{err}}\right) e_{x,\text{lead}}$$
Slightly increases restoring authority near the outer perimeter of the plate (`r > 40 mm`) while keeping center gain smooth.

### 2. Static Stiction Breakaway Boost
When a light table-tennis ball stops moving ($|\hat{v}| < 18\text{ mm/s}$) away from the target ($r_{\text{err}} > 2.5\text{ mm}$), pure linear proportional tilt ($K_p \cdot e$) can fall below the mechanical rolling-friction threshold of the ball on the plate surface. A smooth breakaway boost applies up to `0.55°` of additional radial tilt pointing toward the target and automatically fades to zero as soon as the ball accelerates past `18 mm/s`.

### 3. Full-Plate Anti-Overshoot Integrator
- Accumulates position error across the entire plate (`r < 95 mm`) whenever ball speed is moderate ($|\hat{v}| < 75\text{ mm/s}$) so the ball cannot park statically off-center due to slight table tilt.
- **Zero-Crossing / Overshoot Bleed**: The moment the ball is moving toward the target ($e_x \cdot v_{\text{err},x} < -80$) or crosses the target axis, the integrator bleeds at `6×` normal rate (`× 0.90` per frame) so stored windup never pushes the ball past the target.

### 4. Velocity Damping + Centripetal Braking
$$u_{D,x} = K_d^{\text{eff}}\left(v_{\text{err},x} + d_{\text{scale}}\,v_{\text{err},x}|v_{\text{err},x}|\right)$$
Applies linear derivative damping plus non-linear quadratic braking when the ball approaches the center at high speed, preventing coast-through overshoot.

---

## 4. Autonomous 9-Sector Spatial Level & Mistake Learning

Even after mechanical homing, real-world tables, floors, and printed crank linkages exhibit slight static tilt or warping across the surface of the plate. The firmware includes a persistent **3×3 Biquadratic Spatial Learner** (`level_trim_m[3][3][3]` and `mistake_trim_m[3][3][3]`) stored in non-volatile flash (`NVS`):

1. **Spatial Grid Mapping**:
   - The plate (`-75 mm` to `+75 mm` in X and Y) is divided into a **3×3 grid of 9 sectors** (Center, North, South, East, West, NE, NW, SE, SW) with smooth bilinear interpolation between grid nodes.
2. **Online Gravity Drift Learning (`level_trim_m`)**:
   - Whenever the ball is on the plate and not pinned against the outer physical bezel (`r < 68 mm`), the learner compares the actual ball acceleration $\vec{a}_{\text{meas}}$ against the expected gravity acceleration from the commanded plate tilt:
     $$\vec{a}_{\text{expected}} = 65.0\,\vec{\theta}_{\text{cmd}}\quad (\text{mm/s}^2\text{ per degree})$$
   - Any persistent discrepancy $\vec{a}_{\text{err}} = \vec{a}_{\text{meas}} - \vec{a}_{\text{expected}}$ is projected onto the three motor unit vectors (`330°`, `210°`, `90°`), zero-sum normalized so average plate height $Z$ never drifts, and integrated into the local sector weights.
3. **Mistake Learning (`mistake_trim_m`)**:
   - When the ball deviates outward at high radial velocity ($r > 35\text{ mm}$, $v_{\text{rad}} > 15\text{ mm/s}$), the mistake learner records a localized counter-tilt correction in that sector so repeated roll-offs in the same direction are preemptively countered on subsequent passes.
   - All learned weights are automatically saved to `NVS` (`cal_v3`) every 60 seconds and can be inspected or reset from the Web UI.

---

## 5. Continuous Autonomous Trajectory Tricks

Instead of stepping point-to-point between discrete waypoints (which causes jerky start-stop motion), all six autonomous trick modes generate **continuous parametric trajectories** $\big(x_d(t), y_d(t)\big)$ along with analytic **target velocity** $\big(\dot{x}_d(t), \dot{y}_d(t)\big)$ and **centripetal acceleration feedforward** $\big(\ddot{x}_d(t), \ddot{y}_d(t)\big)$:

| Trick Mode | Mode ID | Trajectory Description |
| :--- | :---: | :--- |
| **Center Hold** | `0` | Holds the ball stationary at $(0, 0)$ (or user-clicked manual target) |
| **Circle Orbit** | `1` | Smooth circular orbit of radius $R = 36\text{ mm}$ at angular rate $\omega = 1.05\text{ rad/s}$ with centripetal tilt feedforward |
| **Rounded Square** | `2` | Continuous perimeter traversal ($L = 34\text{ mm}$) with cosine velocity easing into and out of corners |
| **Triangle** | `3` | Continuous 3-vertex equilateral path ($R = 38\text{ mm}$) with smooth corner deceleration |
| **5-Point Star** | `4` | Continuous pentagram star path ($R = 38\text{ mm}$) connecting alternating vertices `[0, 2, 4, 1, 3]` |
| **Figure-8 (Lemniscate)** | `5` | Smooth Lissajous figure-8 ($x = R\sin\theta$, $y = 0.62 R\sin 2\theta$) with analytical first and second derivatives |
| **Spiral** | `6` | Continuous breathing spiral smoothly expanding and contracting between $r = 8\text{ mm}$ and $r = 42\text{ mm}$ while orbiting |

### Adaptive Phase Pacing (Cross-Track Error Sync)

If the ball encounters a perturbation or lags more than `18 mm` behind the moving virtual target, the trajectory clock rate `phase_rate` smoothly slows down (down to `15%` speed) and waits for the ball to catch up before resuming full orbital speed—ensuring the ball stays locked onto the geometric path instead of cutting corners.
