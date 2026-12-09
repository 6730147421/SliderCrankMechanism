# Design, Kinematic Analysis, and Prototyping of a Slider–Crank Mechanism

Mechanics of Machinery (2103322), Semester 1/2026

**Project Team**

| Member | Student ID | Part |
| --- | --- | --- |
| Krittikorn Luangkasiphong | 6730019821 | Mathematical model and MATLAB analysis |
| Pattarakorn Mongprom | 6730403021 | Simscape Multibody model |
| Natchaphat Julawong | 6730147421 | Hardware design and prototype |

**Project Supervisor**

Assoc. Prof. Ratchatin Chancharoen, Ph.D.

## Slider–Crank Mechanism

This repository contains the complete design and analysis workflow for a **slider–crank mechanism**: the kinematic diagram with its extreme positions and workspace, the mathematical model solved in MATLAB, a Simscape Multibody simulation compared against that model, and the hardware design and 3D-printed prototype. Full report: [`docs/CrankSlider_Report.pdf`](docs/CrankSlider_Report.pdf)

| Symbolic Math (MATLAB) | Multibody Model (Simscape Multibody) | Prototype |
| :---: | :---: | :---: |
| ![MATLAB animation](Clips/clips_matlab.gif) | ![Simscape animation](Clips/clips_slx.gif) | ![Prototype motion](Clips/clips_real.gif) |

All three models are built to the same geometry. The mathematical model and the Simscape model are driven at the same constant crank speed; the prototype is turned by hand at the crank shaft.

| Parameter | Value |
| --- | ---: |
| Crank radius, r (O₂–A, centre to centre) | 45 mm |
| Connecting rod length, L (A–B, centre to centre) | 90 mm |
| Offset, e | 0 mm |
| Ratio L / r | 2.0 |
| Crank speed used in the analysis | 30 RPM (ω₂ = π rad/s), constant |
| Initial crank angle used in the analysis, θ₂(0) | 0° |

---

## Mechanism Kinematics Diagram

![Kinematic diagram](docs/img/kinematic_diagram.png)

| Link | Name | Motion |
| :---: | --- | --- |
| 1 | Ground (frame and slider guide) | Fixed |
| 2 | Crank O₂A | Full rotation about O₂ |
| 3 | Connecting rod AB | General plane motion |
| 4 | Slider | Translation along X |

| Joint | Type | Connects |
| :---: | --- | :---: |
| O₂ | Revolute (lower pair) | 1 – 2 |
| A | Revolute (lower pair) | 2 – 3 |
| B | Revolute (lower pair) | 3 – 4 |
| Guide | Prismatic (lower pair) | 4 – 1 |

Mobility (Gruebler–Kutzbach), with n = 4 links, J₁ = 4 lower pairs, J₂ = 0 higher pairs:

```math
M = 3(n-1) - 2J_1 - J_2 = 3(4-1) - 2(4) - 0 = 1
```

One input, the crank angle θ₂, fixes the position of every link.

### Extreme Positions

The slider reaches a limit when the crank and the connecting rod are collinear, which is where the slider velocity is zero.

![Extreme positions](docs/img/extreme_positions.png)

| | Extended limit | Retracted limit |
| --- | :---: | :---: |
| Crank angle θ₂ | 0° | 180° |
| Configuration | O₂–A–B in line | A–O₂–B in line (rod folded over crank) |
| Slider position x<sub>B</sub> | L + r = 135 mm | L − r = 45 mm |
| Rod angle φ₃ | 0° | 0° |
| Slider velocity v<sub>B</sub> | 0 | 0 |
| Slider acceleration a<sub>B</sub> (30 RPM) | −rω₂²(1 + r/L) = −666.2 mm/s² | +rω₂²(1 − r/L) = +222.1 mm/s² |

Results from the two limits:

- **Stroke:** S = (L + r) − (L − r) = 2r = 90 mm.
- **Time ratio:** the crank turns 180° from one limit to the other in both directions, so Q = 180°/180° = 1. With zero offset there is no quick-return effect; the forward and return strokes each take 1.0 s at 30 RPM.
- **Full rotation:** the crank can rotate completely when L ≥ r + |e|. Here 90 ≥ 45, so the crank passes both limits without locking.
- **Rod angle:** sin φ₃ = −(r/L) sin θ₂, so |φ₃| is largest at θ₂ = 90° and 270°, where |φ₃| = sin⁻¹(r/L) = 30°. The transmission angle at the slider therefore never falls below 60°.
- **Dead centres:** both limits are dead centres if the slider is the driver, because the force along the rod passes through O₂ and produces no torque. The prototype is driven at the crank, so this does not occur.

### Workspace

![Workspace](docs/img/workspace.png)

- **Point A (crank pin):** a circle of radius r = 45 mm centred at O₂.
- **Point B (slider pin):** a straight segment on the line y = 0 from x<sub>B</sub> = 45 mm to x<sub>B</sub> = 135 mm.
- **Connecting rod:** sweeps the region between the circle and the segment. Its midpoint traces a closed coupler curve within 0 ≤ x ≤ 90 mm and −22.5 ≤ y ≤ 22.5 mm.
- **Whole mechanism:** all joint centres stay inside a rectangle of (L + 2r) × 2r = 180 × 90 mm, from x = −45 mm to x = 135 mm and y = −45 mm to y = 45 mm, measured from O₂.

---

## Symbolic Math

### Mathematical Model

Origin at O₂, +X toward the slider, θ₂ measured counter-clockwise from +X. The vector loop is

```math
r e^{i\theta_2} + L e^{i\phi_3} = x_B + i e
```

**Position**

```math
\sin\phi_3 = \frac{e - r\sin\theta_2}{L}, \qquad x_B = r\cos\theta_2 + L\cos\phi_3
```

**Velocity**

```math
\omega_3 = -\frac{r \omega_2\cos\theta_2}{L\cos\phi_3}, \qquad v_B = -r \omega_2\sin\theta_2 - L \omega_3\sin\phi_3
```

**Acceleration**

```math
\alpha_3 = \frac{r \omega_2^2\sin\theta_2 - r \alpha_2\cos\theta_2 + L \omega_3^2\sin\phi_3}{L\cos\phi_3}
```

```math
a_B = -r \alpha_2\sin\theta_2 - r \omega_2^2\cos\theta_2 - L \alpha_3\sin\phi_3 - L \omega_3^2\cos\phi_3
```

### MATLAB Analysis of Position, Velocity and Acceleration

Script: [`Matlab/CrankSlider_Kinematics.m`](Matlab/CrankSlider_Kinematics.m). Running it prints a summary of the results, plots the position, velocity and acceleration graphs (saved as `CrankSlider_PVA.png`), writes `CrankSlider_PVA_results.csv` and plays the animation of the mechanism.

![MATLAB analysis window](docs/img/matlab_analysis_window.png)

Results at 30 RPM, θ₂(0) = 0° (MATLAB R2026b, 1° steps):

| θ₂ | x<sub>B</sub> (mm) | v<sub>B</sub> (mm/s) | a<sub>B</sub> (mm/s²) | φ₃ |
| ---: | ---: | ---: | ---: | ---: |
| 0° | 135.00 | 0.00 | −666.20 | 0° |
| 68° | 96.60 | −158.79 (maximum speed) | +4.28 | −27.62° |
| 90° | 77.94 | −141.37 | +256.42 | −30° |
| 180° | 45.00 | 0.00 | +222.07 | 0° |
| 270° | 77.94 | +141.37 | +256.42 | +30° |

- Stroke = 90.00 mm, equal to 2r.
- Maximum slider speed is 158.8 mm/s at θ₂ ≈ 68° and 292° (where a<sub>B</sub> passes through zero), not at 90°, because the rod is of finite length (L/r = 2).
- Maximum acceleration magnitude is 666.2 mm/s² at the extended limit, three times the value at the retracted limit (222.1 mm/s²).
- The analytical velocity and acceleration agree with numerical differentiation of x<sub>B</sub> (largest difference 0.014 mm/s and 0.066 mm/s² with 1° steps).

![Slider position, velocity and acceleration over one crank revolution](Matlab/CrankSlider_PVA.png)

The graphs above are the output of the script. The full table for all 361 crank angles is in [`Matlab/CrankSlider_PVA_results.csv`](Matlab/CrankSlider_PVA_results.csv).

### Force Ratio from Virtual Work

The animation also shows the force ratio between the slider and the crank pin. With no friction and massless links, the work put in at the crank pin equals the work taken out at the slider, F<sub>in</sub> ds<sub>A</sub> = F<sub>out</sub> dx<sub>B</sub>, so

```math
\frac{F_{\text{out}}}{F_{\text{in}}} = \left|\frac{ds_A}{dx_B}\right| = \frac{r \omega_2}{|v_B|}
```

- The ratio is lowest, 0.89, where the slider is fastest (θ₂ ≈ 68° and 292°).
- It equals 1 at θ₂ = 90° and 270°, where the slider moves at the speed of the crank pin.
- It grows without bound toward the two limit positions, where v<sub>B</sub> goes to zero: a small force at the crank pin gives a large force at the slider over a very short travel (toggle effect).

Video: [`Clips/clips_matlab.mp4`](Clips/clips_matlab.mp4)

---

## Multibody Model

Files in [`Matlab Multibody/`](Matlab%20Multibody):

- [`build_SliderCrank_Simscape.m`](Matlab%20Multibody/build_SliderCrank_Simscape.m) builds the model from the STL parts and runs it.
- [`Parts_300pct/`](Matlab%20Multibody/Parts_300pct) holds the 13 STL parts of the assembly (300 % scale, mm), the same geometry as the print file in `Hardware/`.
- [`SliderCrank_results.csv`](Matlab%20Multibody/SliderCrank_results.csv) and [`SliderCrank_PVA.png`](Matlab%20Multibody/SliderCrank_PVA.png) are the output of the run reported below.
- [`SliderCrank_3Kelor_Simscape.slx`](Matlab%20Multibody/SliderCrank_3Kelor_Simscape.slx) is the model saved by the script. It refers to the STL parts by file name and adds `Parts_300pct` to the MATLAB path when it is opened, so it runs from a copy of this repository without being rebuilt.

![Simscape Multibody model in Multibody Explorer](docs/img/simscape_model_1.jpg)

![Simscape block diagram](docs/img/simscape_block_diagram.png)

| Block | Represents |
| --- | --- |
| World Frame, Mechanism Configuration, Solver Configuration | Ground reference, gravity (−9.81 m/s² in Y), solver |
| Base (Frame) | Link 1, imported STL |
| Crank_Joint (Revolute) | Joint O₂, driven by the prescribed angle |
| Crank (White) | Link 2, r = 45 mm |
| PinB_Joint (Revolute) | Crank pin, point A in the kinematic diagram |
| Connecting Rod (Red) | Link 3, L = 90 mm |
| PinA_Joint (Revolute) | Slider pin, point B in the kinematic diagram |
| Slider (Pink) | Link 4 |
| Slider_Joint (Prismatic) | Slider guide, link 4 on link 1 |
| Crank Angle (Ramp) → Simulink-PS Converter | Input motion, slope 6 × RPM = 180 °/s |

Simulation settings: MATLAB R2026b with Simulink, Simscape and Simscape Multibody; solver ode23t, relative tolerance 1e-6, 2 crank revolutions (4 s); resin density 1150 kg/m³ for mass and inertia from the STL geometry. The prescribed crank angle passes through the second-order input filter of the Simulink-PS Converter, with a time constant of 1 ms.

### Analysis Performed by the Script

With `Matlab Multibody` as the current folder, running `build_SliderCrank_Simscape(30, 0, 2)` uses the same speed and initial crank angle as the MATLAB analysis above (30 RPM, θ₂(0) = 0°, 2 revolutions) and does the following:

1. Builds the model, drives the crank joint with the prescribed angle and lets Simscape compute the required torque.
2. Logs the crank angle from `Crank_Joint` and the slider position and velocity from `Slider_Joint`; the slider acceleration is obtained by differentiating the logged velocity.
3. Evaluates the closed-form equations of the mathematical model at the logged crank angles.
4. Plots slider position, velocity and acceleration from Simscape against the analytical curves, prints the stroke, the peak speed and acceleration and the maximum position error, and writes the data to `SliderCrank_results.csv`.

### Results and Comparison with the Mathematical Model

![Slider position, velocity and acceleration: Simscape against the analytical model](Matlab%20Multibody/SliderCrank_PVA.png)

| Quantity | Mathematical model | Simscape Multibody | Difference |
| --- | ---: | ---: | --- |
| Stroke | 90.000 mm | 90.000 mm | none |
| Slider position range, x<sub>B</sub> | 45.000 – 135.000 mm | 45.000 – 135.000 mm | about 1 × 10⁻¹² mm at the worst logged point |
| Maximum slider speed | 158.79 mm/s | 158.79 mm/s | below 0.000001 mm/s after start-up |
| Maximum slider acceleration, steady rotation | 666.20 mm/s² | 666.19 mm/s² | about 0.05 mm/s² at most after start-up (0.008 %) |
| Maximum slider acceleration, including start-up | 666.20 mm/s² | 684.08 mm/s² | start-up transient, explained below |

"After start-up" means t > 0.02 s. The run logged 2694 points over 4 s.

- **Position.** The slider position from Simscape equals the closed-form value to within about 1 × 10⁻¹² mm at every logged point. The assembled STL parts and joints therefore reproduce r = 45 mm, L = 90 mm and zero offset, and the stroke is 2r = 90 mm.
- **Velocity and acceleration.** After the first 0.02 s the Simscape curves lie on the analytical curves. The peak speed of 158.79 mm/s and the peak acceleration of 666.2 mm/s² at the extended limit are the same in both models.
- **Start-up.** The two models differ only in the first 0.02 s. The mathematical model assumes that the crank already turns at 30 RPM at t = 0, while the Simscape mechanism starts from rest: the input filter lets the crank reach 96 % of full speed after 5 ms and 99.9 % after 10 ms. In that interval the slider velocity differs by up to 0.17 mm/s and the slider acceleration rises from zero to a peak of 684 mm/s², about 3 % above the steady value. This is the vertical line at t = 0 in the acceleration graph. Afterwards the crank follows the ideal ramp with a constant lag of 0.36° (2 ms).
- **Mass and gravity.** The multibody model includes the mass and inertia of the printed parts and gravity. Because the crank motion is prescribed and the mechanism has one degree of freedom, they do not change the motion; they only change the torque that the crank joint has to supply. This is why the kinematic results of the two models coincide.

Video: [`Clips/clips_slx.mp4`](Clips/clips_slx.mp4)

---

## Hardware Design with Fusion 360

Designed in Fusion 360 and printed in resin at 300 % of the original CAD scale.

- Print file: [`Hardware/SliderCrankMechanismAssymbly.3mf`](Hardware/SliderCrankMechanismAssymbly.3mf) (13 parts, saved with the link colours listed below)
- Assembled 3D model: [`Hardware/SliderCrank_Assembly.stl`](Hardware/SliderCrank_Assembly.stl) (opens in the 3D viewer on GitHub; exported from the print file, units mm)

![Dimensional drawing](docs/img/dimension_drawing.png)

The drawing is in third-angle projection, and every value is measured on the STL parts of the assembly. The front elevation also marks the crank radius r, the rod length L, the line of stroke through O₂ (offset e = 0) and the slider at the two ends of its stroke.

| Dimension | Value |
| --- | ---: |
| Frame (W × D × H) | 210 × 100.95 × 97.5 mm |
| Overall (L × D × H) | 210 × 134.76 × 142.05 mm |
| Material | 3D-printed resin |

Link colours, taken from the prototype:

| Link | Parts | Colour | Hex | RGB (MATLAB / Simscape) |
| :---: | --- | --- | :---: | :---: |
| 1 | Frame, front rail, fasteners | Slate grey | `#4F5560` | `[0.31 0.33 0.38]` |
| 2 | Crank | White | `#F2F2F2` | `[0.95 0.95 0.95]` |
| 3 | Connecting rod | Red | `#B0121C` | `[0.69 0.07 0.11]` |
| 4 | Slider | Rose pink | `#C8546A` | `[0.78 0.33 0.42]` |
| – | Joint pins at A and B, spline shaft | Slate grey | `#4F5560` | `[0.31 0.33 0.38]` |

The pins and the spline shaft are grey, the same as the frame. Kinematically the shaft is part of the crank (link 2), and the pins only form the revolute joints at A and B.

---

## Prototype

The prototype is printed in resin from the print file above; the crank, connecting rod and slider are painted in the link colours. The crank is turned by hand with the knob on the spline shaft, and the slider runs along the front rail of the frame between its two limit positions.

| | | |
| :---: | :---: | :---: |
| ![Prototype 1](docs/img/prototype_1.jpg) | ![Prototype 2](docs/img/prototype_2.jpg) | ![Prototype 3](docs/img/prototype_3.jpg) |

Video: [`Clips/clips_real.mp4`](Clips/clips_real.mp4)

---

## Repository Contents

| Folder | Contents |
| --- | --- |
| `Clips/` | Motion videos (`.mp4`) and GIFs of the MATLAB animation, the Simscape model and the prototype |
| `Hardware/` | Printable assembly (`.3mf`) and assembled 3D model (`.stl`) |
| `Matlab/` | Kinematic analysis and animation script, with its output graph and table |
| `Matlab Multibody/` | Simscape Multibody build script, results of the run, saved model and STL parts (`Parts_300pct/`) |
| `docs/` | Project report (PDF) and the figures used in this README (`docs/img/`) |
