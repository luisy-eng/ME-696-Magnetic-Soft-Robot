# ME 696 — Magnetic Soft Robot: System Overview

**Course:** ME 696 — Miniature Mobile Bio-inspired Soft Robotics  
**Project topic:** Topic 1 — Millimeter-scale magnetic soft robot  
**Institution:** University of Hawaiʻi at Mānoa  
**Instructor:** Prof. Tianlu Wang  
**Project status:** Assembled and operational; system verification documentation in progress  
**Date:** December 2026  

> **Rubric alignment — Project Outcome / System (20 points):** “Functional system; meets design requirements.” This document provides the system design, implementation, operating procedure, evidence index, and outstanding verification checks. It does not substitute for the separate modeling, experimental validation, and simulator deliverables.

## 1. Objective and system requirements

The goal is to control the deformation and motion of a supplied, pre-programmed magnetic soft strip using a motorized permanent-magnet actuation system. Following Topic 1 in the course project description, the apparatus positions a rotating permanent magnet beneath a stationary sample platform. Magnetic fields induce strip deformation and, under suitable conditions, motion across a flat surface.

**Hardware requirements drawn from the project description:**

1. Design and build a motorized permanent-magnet actuation setup, such as an X–Y positioning stage carrying a rotating magnet.
2. Control magnet position within the supplied hardware's capabilities and record actuation settings.
3. Collect experimental observations of magnetic-strip deformation and rolling on a flat surface.
4. Maintain an operable, reproducible apparatus suitable for model-versus-experiment studies.

The broader project separately requires a predictive model, quantitative validation, simulated obstacle traversal, and an interactive website. Those are documented under their own deliverables.

## 2. Implemented apparatus

The constructed apparatus consists of:

- **Two-axis X–Y translation stage:** custom 3D-printed, stacked sliding carriages actuated by two DS3245SG positional servos through crank-and-slot mechanisms.
- **Rotary magnetic actuator:** an INJORA continuous-rotation servo carrying a **3/4 × 3/4 × 3/4 in N52 neodymium cube magnet**, inside a retained mount and protective barrier.
- **Stationary sample support:** transparent acrylic testing platform supported independently of the translating magnet stage, permitting strip observation from above and the side.
- **Controller:** Arduino Uno R3 communicating via USB serial. Servo power uses an external supply with Arduino/external supply common ground.
- **Test specimen:** supplied pre-programmed magnetic soft strip. The course description explicitly states students are not required to fabricate the provided magnetic specimen; sample fabrication and magnetization principles will be described in the separate report/website materials.

**Figure 1 — Full assembly photograph:** `02_Assembly_Photos/10_XY_Stage_Front_View.jpg` (side view) and `02_Assembly_Photos/11_Complete_System_Top_View.jpg` (top view).

### 2.1 Mechanical architecture

The fixed lower plate supports an X carriage. A second carriage translates along Y above the X carriage. An upright INJORA magnet mount is attached to the Y carriage. The magnetic actuator therefore moves beneath the stationary acrylic platform.

The **X–Y Lite v0.4** CAD/assembly documentation specifies the following *design dimensions*, not independently measured final-system dimensions:

| Component | Nominal CAD size (mm) | Role |
|---|---:|---|
| Fixed `x_base` | 220 × 198 × 30.3 | Bottom rails, X-servo mount and Y-servo clearance opening |
| `x_carriage` | 182 × 172 × 30.3 | Moving X carriage and integrated Y rails |
| `y_carriage` | 138 × 146 × 14 | Moving Y carriage with INJORA support pads |
| Crank adapters | Ø36 × 5, two units | Couple factory horns to crank pins |
| Feet | Ø27 × 53, four units | Raise the stationary base |

The nominal crank-pin radius is **12 mm**. Actual translational travel, backlash and endpoint clearance must be measured on the completed assembly; electrical pulse limits are **not** calibrated millimeter coordinates.

**Figure 2 — X–Y stage close-up / annotated assembly:** `02_Assembly_Photos/10_XY_Stage_Front_View.jpg` and `02_Assembly_Photos/11_Complete_System_Top_View.jpg`.

### 2.2 Magnetic actuation and sample geometry

The N52 magnet rotates about the INJORA output axis while the X–Y stage translates its center below the specimen. The printed magnet mount retains the magnet; a protective physical barrier and a physical motor-power cutoff are installed, as reported during assembly. The acrylic sample surface remains stationary.

### 2.3 Measured geometry and measurement provenance

| Parameter | Value | Provenance and qualification |
|---|---:|---|
| Strip reference length, **L** | **3.7 mm** | Hu et al. (2018), Figure 1a; *reference geometry*, not a direct measurement of this specimen |
| Strip reference width, **w** | **1.5 mm** | Hu et al. (2018), Figure 1a; reference geometry |
| Strip reference thickness, **h** | **185 μm = 0.185 mm** | Hu et al. (2018), Figure 1a; reference geometry |
| X travel from commanded center | **±0.5 in = ±12.7 mm** | Operator-reported approximate physical travel; total travel ≈ **25.4 mm** |
| Y travel from commanded center | **±0.5 in = ±12.7 mm** | Operator-reported approximate physical travel; total travel ≈ **25.4 mm** |
| Acrylic testing dish wall/rim measurement | **0.92 mm (caliper display)** | `04_Dish_Edge_Thickness.jpg`: measurement of a visible clear plastic edge. Confirm whether this is the specimen-supporting floor thickness; it may instead be the rim/wall. |
| Separate assembly height measurement | **27.84 mm (caliper display)** | `03_Magnet_Platform_Height.jpg`: caliper reading taken across part of the assembly; exact measurement endpoints are not established by the photograph. **Do not use as magnet-to-strip gap without further verification.** |
| Magnet-to-strip working separation | **Estimated from assembly stack-up; not yet numerically resolved** | The measured 27.84 mm assembly span is not magnet-face to strip. Correct for the printed magnet-holder wall/inset and the thicknesses of the acrylic plate and sample dish using the relationship below. |
| Minimum guard/platform clearance | **Not independently established** | Smallest air gap between *any rotating magnet holder/guard or moving hardware* and the underside of the stationary platform during the entire X/Y excursion and full rotor revolution. |

**Provisional magnetic working-distance calculation (using the supplied photographs).** The caliper in `03_Magnet_Platform_Height.jpg` reads **27.84 mm**, and `04_Dish_Edge_Thickness.jpg` shows **0.92 mm** at an edge of the clear sample dish. The latter is **not confirmed to be the supporting floor thickness**. In `03_Magnet_Platform_Height.jpg`, the caliper jaws appear to reference the underside of the large acrylic platform and a lower surface on the printed magnet assembly; that reading is therefore an *assembly stack-up*, not the required face-to-face distance. The N52 magnet is enclosed within printed plastic, so the holder wall/inset also changes the location of the actual magnet face.

Define \(H=27.84\,\mathrm{mm}\), \(a\) as the vertical distance **upward from the lower caliper reference to the nearest actual N52 magnet face** (including the printed holder/cup geometry and magnet inset), \(t_p\) as the large acrylic-platform thickness, and \(t_d\) as the dish **floor** thickness at the sample (not the wall/rim). If those reference surfaces are as interpreted in the photo, the approximate vertical magnet-face-to-strip distance is

\[
 d_{\mathrm{work}} \approx H-a+t_p+t_d = (27.84-a+t_p+t_d)\,\mathrm{mm}.
\]

The **3D-print wall thickness is accounted for in \(a\)**. For example, an inset magnet face sits lower than the printed cup's top and changes \(a\); it cannot be corrected reliably by arbitrarily subtracting a nominal 1–2 mm wall thickness. Since \(a\), \(t_p\), and the actual \(t_d\) were not measured, **do not report 27.84 mm or 28.76 mm as the confirmed working distance**. Until these dimensions are recovered from CAD or a non-contact cross-sectional measurement, report **“nominal assembly span: 27.84 mm; magnetic working gap: estimated by geometric stack-up, not yet verified.”** This preserves all measured information without implying precision we do not have. The reading **0.92 mm** should remain an edge measurement rather than an assumed dish-floor measurement.

The course project description says the supplied pre-programmed sheet uses design parameters following Hu et al. (2018). For modeling we can start with their **3.7 × 1.5 × 0.185 mm** reference specimen, but must disclose that the supplied specimen dimensions were **not verified destructively or with potentially damaging caliper force**. No fragile sample needs to be squeezed to produce the hardware-evidence package. If a different supplied-specimen datasheet is available, its documented dimensions take precedence.

The caliper photographs also include readings **0.0495 in** (`06_Dish_Measurement_0495.jpg`) and **0.1110 in** (`05_Dish_Measurement_1110.jpg`). These are preserved as raw measurement photographs, but their exact feature assignments are not assumed here. They correspond numerically to 1.2573 mm and 2.8194 mm, respectively, and must **not** be silently substituted for the reference strip geometry.

**Figures 3a–3d — Geometry and measurement photographs:** `02_Assembly_Photos/03_Magnet_Platform_Height.jpg`, `04_Dish_Edge_Thickness.jpg`, `05_Dish_Measurement_1110.jpg`, and `06_Dish_Measurement_0495.jpg`.

**Figure 3e — Magnet, protective enclosure and transparent sample platform:** `02_Assembly_Photos/10_XY_Stage_Front_View.jpg` (side) and `11_Complete_System_Top_View.jpg` (top).

## 3. Electronic architecture and control

```text
Mac / Arduino Serial Monitor (115200 baud)
                    |
                    v
              Arduino Uno R3
                |    |    |
               D9   D10  D11
                |    |    |
            X servo Y servo INJORA rotor
                \    |    /
                 X–Y + rotating N52 magnet
                          |
                  Spatial magnetic field
                          |
                Soft-strip deformation/motion
```

| Signal | Arduino Uno pin | Actuator | Function |
|---|---|---|---|
| X position | D9 | DS3245SG | X-carriage motion |
| Y position | D10 | DS3245SG | Y-carriage motion |
| Rotor speed/direction | D11 | INJORA continuous servo | Magnet rotation |

The **tested experimental firmware** is `ME696_Experiment_Controller_v2/ME696_Experiment_Controller_v2.ino`. It generates approximately **50 Hz positional signals** for X and Y and an approximately **330 Hz rotor signal** for INJORA. It uses the following commanded pulse values:

| Parameter | Current firmware values | Interpretation |
|---|---|---|
| X/Y range | 1300–1800 µs | Allowed pulse commands; not mechanically verified full travel |
| X/Y nominal center | 1500 µs each | Software reference; calibrate against actual stage center |
| Rotor neutral | 1500 µs | Stop command; does not determine absolute N/S angle |
| Rotor forward test | 1700 µs | Direction/speed command, not a measured RPM |
| Rotor reverse test | 1300 µs | Opposite direction/speed command, not a measured RPM |

The firmware accepts `ARM`, `RESET`, `STATUS`, `STOP`, `X`, `Y`, `SPIN`, `CALIBRATE`, `SCAN`, `ROLL`, `SINE`, `COSINE`, `C`, and `V`. The four named shape routines are **candidate experimental presets**, not validated guarantees of the corresponding strip shapes. `RESET` moves X/Y to a nominal center and stops rotation; absolute north-up alignment requires manual positioning with power disconnected because the continuous servo provides no angle feedback.

**Figure 4 — Arduino and motor-power wiring:** `02_Assembly_Photos/07_Arduino_Uno_Wiring.jpg` (Arduino pins), `08_Breadboard_Ground_Wiring.jpg` (breadboard connections), and `09_Laboratory_Power_Supply.jpg` (bench power supply). The supply's **actual set voltage/current and wire-to-terminal routing still require a measured check**; the photograph does not confirm power supply output settings or that all motor current bypasses the breadboard.

## 4. Operation and demonstrated behavior

### 4.1 Basic system check

1. Check the fixed sample support, magnet retention, physical guard, wiring, and emergency motor-power cutoff.
2. Confirm the rotor and all X/Y components have clearance; start testing without the sample.
3. Open Arduino Serial Monitor at **115200 baud**, with newline enabled.
4. Send `ARM`, then `CALIBRATE` while observing the mechanism and being ready to cut motor power.
5. Record whether each axis moves freely and whether the rotor operates in both directions.

The current `CALIBRATE` routine moves X/Y to commanded test positions (including 1300 and 1800 µs), returns the carriages to 1500 µs, runs the rotor forward at **1700 µs for 5 s**, pauses at neutral for **0.5 s**, and runs reverse at **1300 µs for 5 s** before stopping. **This sequence has been reported working**, but a passing electrical command sequence alone does not establish collision-free endpoint travel or measured positioning accuracy.

**Video A — System calibration:** `03_Demonstration_Videos/01_System_Calibration.mp4` (recorded; detailed travel and direction verification limited by camera view)

### 4.2 Magnetic-strip curling

The operator has observed and recorded magnetic-strip bending/curling under actuation on the transparent platform. Still photographs and videos of the assembled setup were collected during development. Curling angle, curvature, and repeatability have **not yet been quantified** in this System evidence package.

**Video B — Curling:** `03_Demonstration_Videos/02_Magnetic_Strip_Curling.MOV` (qualitative demonstration)  
**Figure 5 — Initial and curled strip configurations:** `02_Assembly_Photos/01_Magnetic_Strip_Extended.jpg` and `02_Assembly_Photos/02_Magnetic_Strip_Curled.jpg` (overhead images; curvature not quantified).

### 4.3 Magnetic-strip translation and rolling tests

The operator observed the strip **curling and moving across the testing surface** during magnetic actuation. This supports preliminary magnetic locomotion. Confirmation of a **complete rollover**, controlled direction/steering, and measured net displacement is a remaining verification task; translation alone does not prove pure rolling.

The `ROLL` routine applies a forward rotation command for 5 s, then reverse rotation for 5 s at stationary commanded X/Y. Equal forward/reverse durations do **not** guarantee return to the initial strip position.

**Video C — Movement / rolling trial:** `03_Demonstration_Videos/03_Magnetic_Strip_Rolling.MOV` (qualitative demonstration)  
**Displacement (initial to final):** not measured (mm).  
**Visible complete strip rotations:** not independently counted.  
**Magnet-to-strip separation:** estimated by assembly stack-up; numerical value unverified (mm).

## 5. Functional verification matrix

Record the final measured outcomes in `07_System_Verification.csv`; this table is a concise overview.

| Verification item | Present evidence | Current classification | Evidence to add |
|---|---|---|---|
| Constructed motorized X/Y magnet stage | Assembled prototype and successful commanded movement | Demonstrated | Full-system photo, stage close-up |
| Rotor control in both directions | Operator reports successful `CALIBRATE` | Demonstrated | Continuous calibration video and observed direction |
| Arduino serial control | Tested command interface and source sketch | Demonstrated | Exact firmware, command log |
| Stationary transparent specimen platform | Photographs/videos of stand | Demonstrated | Platform dimensions and clearance |
| Magnetic bending/curling | Operator observations and photos | Observed | Labeled side-view before/after images |
| Net strip translation | Operator observation during actuation | Observed | Ruler-calibrated video and displacement |
| Complete rolling and controlled steering | Not yet confirmed quantitatively | Pending | Full-cycle footage and trajectory |
| Approximate X/Y travel in millimeters | Operator reports ±12.7 mm from center on each axis | Preliminary measurement | Confirm mapping to command endpoints and repeatability |
| Rotor RPM, field strength, minimum clearance | Not measured | Pending | Instrumented measurements/explicit limitations |

## 6. Safety and limitations

- The strong N52 magnet is retained and guarded. Use the **physical motor-power disconnect**, not only Arduino `STOP`, for an emergency or to access the magnet.
- Servo motor power must come from a suitably rated external supply, not the Arduino's 5 V pin or a breadboard power rail; connect grounds appropriately.
- The commanded **1300–1800 µs** X/Y limits were adopted for testing. They are not proof that the assembled linkage has safe mechanical travel at every setting.
- `RESET` commands a nominal centered position but cannot measure carriage location or orient the magnet's north pole automatically.
- Servo pulse width is not a direct measurement of actuator position, rotor angle, field magnitude, or magnetic-strip deformation.
- Strong local field gradients from the nearby rotating permanent magnet differ from idealized approximately uniform magnetic-field conditions often used in the literature.
- Curling and translation have been observed; measured rolling distance, full-body rotation, repeatability and steering remain to be documented.

## 7. Evidence package index

```text
01_System/
├── 01_System_Overview.md
├── 02_Assembly_Photos/
│   ├── 01_Magnetic_Strip_Extended.jpg
│   ├── 02_Magnetic_Strip_Curled.jpg
│   ├── 03_Magnet_Platform_Height.jpg
│   ├── 04_Dish_Edge_Thickness.jpg
│   ├── 05_Dish_Measurement_1110.jpg
│   ├── 06_Dish_Measurement_0495.jpg
│   ├── 07_Arduino_Uno_Wiring.jpg
│   ├── 08_Breadboard_Ground_Wiring.jpg
│   ├── 09_Laboratory_Power_Supply.jpg
│   ├── 10_XY_Stage_Front_View.jpg
│   ├── 11_Complete_System_Top_View.jpg
│   └── PHOTO_INDEX.md
├── 03_Demonstration_Videos/
│   ├── 01_System_Calibration.mp4
│   ├── 02_Magnetic_Strip_Curling.MOV
│   ├── 03_Magnetic_Strip_Rolling.MOV
│   └── VIDEO_INDEX.md
├── 04_Arduino_Controller/
│   ├── ME696_Experiment_Controller_v2/
│   │   └── ME696_Experiment_Controller_v2.ino
│   ├── README.md
│   └── PINOUT.md
├── 05_CAD_Files/
├── 06_Hardware_Specifications.csv
└── 07_System_Verification.csv
```

Photo and video filenames above reflect the proposed organized names; confirm they exist on the local Mac before submission.

## 8. Immediate sign-off actions for the System rubric

- [ ] Copy final assembled-system photographs into `02_Assembly_Photos/`.
- [ ] Add unedited calibration, curling, and translation/rolling videos to `03_Demonstration_Videos/`.
- [ ] Verify the archived Arduino file matches the sketch actually uploaded to the Uno.
- [x] Record paper-reference strip dimensions (3.7 × 1.5 × 0.185 mm) as literature values, not measured specimen dimensions.
- [x] Record operator-reported approximate X/Y travel (±12.7 mm from center per axis).
- [ ] Confirm the **supporting floor** thickness of the sample dish (0.92 mm may be a rim/wall).
- [ ] Resolve the geometric working-gap estimate from 27.84 mm assembly span, 0.92 mm dish-edge reading, actual supporting thicknesses, and printed-holder magnet inset; verify minimum moving-guard-to-platform clearance. Keep gap **unverified** until those surfaces are established.
- [ ] Confirm repeatability and commanded endpoint mapping for X and Y.
- [ ] Record actual rolling behavior, distance and controlled steering if reproducible; describe any unsuccessful tests accurately.
- [ ] Add final motor wiring/power specifications and CAD files.
- [ ] Export this completed overview as PDF if required for convenient grading.

## 9. Source documents

1. **Wang, Tianlu.** *ME 491/696 Fall 2026 — Final Project Description, v1.0*, Topic 1, §4.1.
2. **Wang, Tianlu.** *Grading Rubrics for the Final Project, v1.0*, “Project Outcome — System (20 points).”
3. *ME 696 X–Y Lite v0.4 Assembly Guide* and archived prototype CAD/STL files.
4. *ME696_Experiment_Controller_v2/ME696_Experiment_Controller_v2.ino*, archived Arduino source and command README.
5. **Hu et al.** *Small-scale soft-bodied robot with multimodal locomotion*, *Nature* (2018), as the assigned magnetic-robot reference; physical-model validation will be addressed separately.

---

**Evidence policy:** Reported observations are identified as such. Replace placeholders with measured results and actual filenames; do not describe untested presets as confirmed shape reproduction or treat software endpoints as measured positions.
