# ME 696 — Magnetic Soft Robot: Modeling Report

**Course:** ME 696 — Miniature Mobile Bio-inspired Soft Robotics  
**Project:** Millimeter-scale magnetic soft robot  
**Date:** December 2026  
**Rubric criterion (20 points):** *Physically justified predictive model; documented assumptions, parameters, and numerical checks.*  
**Model version:** Reduced-order planar magnetoelastic equilibrium, v0.3; expanded multistart search  
**Status:** Computational prototype with numerical checks and literature-based reference properties; one **exploratory, non-metric experimental shape comparison** completed, but calibrated predictive validation remains outstanding.

## 1. Objective and scope

This model estimates the static deformed shape and a preferred horizontal position of a millimeter-scale magnetic soft strip exposed to a permanent magnet below a stationary acrylic dish. It represents the competition between elastic bending and magnetic potential energy, with an approximate rigid-floor contact condition. A spatially uniform field supplies a reference case; the point-dipole field represents the experimental magnet in a first approximation.

The primary predictions are the centerline geometry \((x_i,z_i)\), maximum height, horizontal equilibrium offset, and total energy. **Neither horizontal equilibrium offset nor a sequence of equilibrium shapes is a prediction of rolling speed, traveled distance, or frictional motion.** The experimental apparatus demonstrated curling and motion. One exploratory, arc-length-normalized stationary-curl shape comparison is reported in Section 5; absolute dimensional validation remains outstanding.

## 2. Physical formulation

### 2.1 Discrete strip and bending energy

The strip has undeformed length \(L\), width \(w\), and thickness \(t\). It is modeled as \(N\) inextensible straight links, each of length \(\Delta s=L/N\), with absolute planar tangent angles \(\theta_i\). Link increments are

\[
\mathbf r_{i+1}-\mathbf r_i=\Delta s\begin{bmatrix}\cos\theta_i\\\sin\theta_i\end{bmatrix}.
\]

The reduced-order approximation to Euler–Bernoulli bending is

\[
U_{\rm bend}=\frac{EI}{2\Delta s}\sum_{i=0}^{N-2}(\theta_{i+1}-\theta_i)^2,\qquad EI=E\frac{wt^3}{12}.
\]

This treats the cross-section as rectangular with uniform, linear elastic modulus \(E\). Axial extension and shear are neglected.

### 2.2 Programmed magnetization and magnetic energy

Following the harmonic magnetization description in Hu et al., Supplementary Section S3A, the local reference direction is

\[
\beta(s)=\frac{2\pi s}{L}+\beta_0.
\]

In the deformed planar configuration, the material magnetization direction of element \(i\) is \(\theta_i+\beta_i\). For magnetization magnitude \(M\) and local applied flux density \(\mathbf B(\mathbf r_i)\), midpoint quadrature gives

\[
U_{\rm mag}=-Mwt\Delta s\sum_{i=0}^{N-1}
\begin{bmatrix}\cos(\theta_i+\beta_i) & \sin(\theta_i+\beta_i)\end{bmatrix}
\mathbf B(\mathbf r_{i+1/2}).
\]

The numerical equilibrium minimizes \(U=U_{\rm bend}+U_{\rm mag}\). Note that the code rotates the reference magnetization by each segment's tangent angle; its equivalence to the **actual specimen's** programmed phase/orientation has not been independently measured.

### 2.3 External magnetic field

Two field models are implemented:

1. **Uniform reference:** \(\mathbf B=B_0[\cos\alpha,\sin\alpha]^T\), spatially independent, similar in spirit to the idealized field in the paper.
2. **Point-dipole approximation:** for \(\mathbf R=\mathbf r-\mathbf r_m\), \(R=\|\mathbf R\|\), and magnet dipole moment \(\mathbf m\),

\[
\mathbf B(\mathbf r)=\frac{\mu_0}{4\pi R^3}\big[3(\mathbf m\cdot\hat{\mathbf R})\hat{\mathbf R}-\mathbf m\big],\qquad
|\mathbf m|\approx\frac{B_r}{\mu_0}a^3.
\]

Here \(a\) is cube side length and \(B_r\) a nominal N52 remanent-flux-density estimate. The actual cube is finite; this is not a calibrated magnetic field map. The code uses a 2D X–Z slice, assumes a prescribed magnet orientation, and does not model servo-driven field rotation over time.

### 2.4 Contact and horizontal equilibrium

Unlike the original **clamped** baseline, the free-contact variant allows all \(N\) link angles to vary. After constructing the centerline, it shifts its vertical coordinates so the **lowest node** is at \(z=t/2\). Consequently, at least one node is always in nominal contact with the acrylic surface, and vertical lift-off of the entire robot is excluded by construction.

The v0.3 model also minimizes energy over a horizontal offset \(x_0\) within the numerical search window **−3 to +3 mm**. These are optimization bounds, **not** the physical X–Y stage travel limits (approximately ±12.7 mm per axis from center). In an ideal uniform field, the model has no horizontal-position preference: horizontal translation is an energy-neutral mode. In the dipole field, the spatial gradient allows a preferred equilibrium position.

**Contact-model caveats:** The floor is enforced through the lowest centerline node and a thickness offset; the solver does not include Coulomb friction, contact force balance, gravity, lift-off dynamics, or finite-thickness nonpenetration constraints during optimization. Contact at all nodes does not automatically establish full solid-ribbon admissibility.

## 3. Model parameters and provenance

| Parameter | Current nominal value | Evidence / status |
|---|---:|---|
| Strip length \(L\) | 3.7 mm | Hu et al. (2018), Supplementary Section S1A; reference robot, not specimen measurement |
| Strip width \(w\) | 1.5 mm | Same paper; reference robot |
| Strip thickness \(t\) | 0.185 mm | Same paper; reference robot |
| Young's modulus \(E\) | **84.5 ± 2.5 kPa** | Published characterization of 1:1 NdFeB/Ecoflex-10 composite; adopted as a literature **reference** |
| Remanent magnetization magnitude \(M\) | **62,000 ± 10,000 A/m** | Published characterization of 1:1 composite; adopted as a literature **reference** |
| Magnetization phase \(\beta_0\) | 45° | Literature default; actual strip orientation not independently verified |
| Density \(\rho\) | 1,860 kg/m³ | Literature reference; not used in quasi-static energy |
| Magnet cube side \(a\) | 19.05 mm (3/4 in) | Nominal hardware specification; not dimensionally metrologized here |
| Magnet remanence \(B_r\) | 1.42 T | Indicative N52 estimate; supplier/field calibration outstanding |
| Magnet vertical center \(z_m\) | **−41.02 mm** | Apparatus geometry estimate: 34.73 mm vertical reference + 5.37 mm acrylic + 0.92 mm assumed dish floor |
| Magnet horizontal center \(x_m\) | 1.85 mm | Assumed within the model coordinate frame, not physically calibrated |
| Magnet orientation | 90° from +x toward +z | Demonstration orientation, not measured actuator phase |
| Uniform reference field | 5 mT, 225° | Illustrative comparator, not the measured rotating-cube field |
| Mesh | N=12 for demonstration; N=10,14,18,24,32 for study | Numerical discretization choices |
| Horizontal optimization bounds | ±3 mm | User-selected search domain, not hardware travel |

**Geometry calculation:** With the top of the dish floor set to \(z=0\), the nominal magnet-center separation is

\[
34.73+5.37+0.92=\boxed{41.02\ \mathrm{mm}}.
\]

The 34.73 mm dimension was identified by the operator as an underside-of-platform-to-magnet-center reference. The dish-floor thickness is **assumed equal to its rim thickness**, not directly measured at the center. Any dish-to-plate air gap is neglected; no measurement uncertainty has yet been propagated. This is a geometry-informed estimate, not a magnetometer calibration.

**Important provenance:** The reference strip's mechanical and magnetic properties apply to the authors' measured material, not necessarily to the supplied course specimen. Their reported 1.65 T magnetizing field is a **manufacturing field**, not the magnetic field used to actuate our apparatus.

## 4. Numerical method and checks

The energy is minimized using SciPy's L-BFGS-B routine. A multistart procedure searches candidate uniform initial link angles \(\theta_0\in\{-1.4,-0.7,0,0.7,1.4\}\) radians and candidate horizontal offsets \(\{-2,0,2\}\) mm for free-position dipole equilibria. The latest comparison also uses an expanded search of initial angles for the prescribed-position \(x=0\) case. Each candidate is a **local** minimization; selecting the best successful result does not prove global optimality.

Checks performed in the project include: zero-magnetization/reference behavior, field invariance for uniform excitation, finite dipole-field evaluation in the tested configuration, link-length preservation, floor-node contact, optimizer success, mesh refinement, and parameter perturbations. Several source scripts originally used illustrative settings; the results in this report are from the **later literature-parameter, expanded-search runs**.

### 4.1 Fixed vs. freely translating equilibrium (N=12)

| Metric | Fixed horizontal reference | Optimized horizontal position |
|---|---:|---:|
| Horizontal offset | 0 mm (prescribed) | **+1.51298 mm** |
| Total energy | −1.1036411 × 10⁻⁶ J | **−1.1071614 × 10⁻⁶ J** |
| Optimizer reported success | True | True |
| Horizontal window boundary reached | Not applicable | False |

The energy reduction is \(3.5203\times10^{-9}\) J, or about **0.319%** of the magnitude of the fixed-position energy. The optimized shape is an equilibrium configuration; **1.513 mm is not a predicted rolling distance**. Different mesh sizes yield slightly different equilibrium offsets.

![Figure 1 — Fixed versus free equilibrium](results/v03_translation_comparison.png)

*Figure 1. Two multistart quasi-static equilibria with the same paper-reference material properties and dipole geometry. The comparison is model-generated; the drawn centerline is not an experimental trace.*

### 4.2 Mesh-refinement study

| Segments | Horizontal offset (mm) | Maximum centerline height (mm) | Energy (J) | Shape RMS to N=32 (mm) |
|---:|---:|---:|---:|---:|
| 10 | 1.37181 | 1.35457 | −1.1081166×10⁻⁶ | 0.120867 |
| 14 | 1.58167 | 1.34593 | −1.1047774×10⁻⁶ | 0.083999 |
| 18 | 1.42535 | 1.35674 | −1.1034479×10⁻⁶ | 0.066217 |
| 24 | 1.49336 | 1.35408 | −1.1023712×10⁻⁶ | **0.001538** |
| 32 | 1.49313 | 1.35270 | −1.1018978×10⁻⁶ | 0 (reference) |

Between \(N=24\) and \(N=32\), the shape RMS difference is **1.54 µm** and the relative energy difference is approximately **0.043%**. Their maximum heights differ by 0.00138 mm, and the horizontal offsets differ by 0.00023 mm. Coarser configurations diverge substantially in horizontal position and full shape, so the report claims **close agreement at 24/32**, not demonstrated uniform convergence at every resolution or all parameter settings.

![Figure 2 — Mesh refinement](results/v03_mesh_convergence.png)

*Figure 2. Centerline shapes produced by expanded multistart search at five resolutions. RMS shape errors are computed against the numerical N=32 reference—not against experiment.*

### 4.3 Parameter sensitivity (N=12)

The study varied one assumed model parameter at a time, using the synchronized expanded-search settings. These are numerical *what-if* experiments, not measured material characterization.

| Perturbation | Horizontal position (mm) | Maximum height (mm) |
|---|---:|---:|
| Baseline | 1.51298 | 1.33847 |
| Young's modulus ×0.5 | 1.39026 | 1.25404 |
| Young's modulus ×2 | 1.87211 | 1.59205 |
| Magnetization ×0.5 | 1.87211 | 1.59205 |
| Magnetization ×2 | 1.38966 | 1.25405 |
| Remanence ×0.9 | 1.55560 | 1.36846 |
| Remanence ×1.1 | 1.48135 | 1.32390 |
| Magnet center −2 mm (downward) | 1.57737 | 1.38001 |
| Magnet center +2 mm (upward) | 1.46551 | 1.31515 |

The paired outcomes \(E\times2\leftrightarrow M\times0.5\) and \(E\times0.5\leftrightarrow M\times2\) are consistent with competition between bending and magnetic energy, approximately scaling with \(MBL^2/(Et^2)\) for fixed geometry. The **maximum height is not a monotonic proxy for deformation magnitude** when the robot is strongly curled. A bar/point chart is preferable to a connected line for these independent categorical tests.

![Figure 3 — Parameter sensitivity](results/v03_parameter_sensitivity.png)

*Figure 3. One-factor perturbations of the illustrative field and geometry combined with paper-reference material properties. Points are discrete scenarios; connecting lines are visual only and do not imply continuous parameter interpolation.*

### 4.4 Geometric integrity checks (N=32)

A separate diagnostic of the selected equilibrium reported:

| Diagnostic | Result |
|---|---:|
| Solver success / translation boundary | True / False |
| Maximum link-length error | 0.0000 µm at printed precision |
| Nonadjacent straight centerline crossings | 0 |
| Minimum checked material–floor clearance | +0.00027 mm |
| Pairwise proximity warnings for segments two indices apart | 30 |
| Nonlocal warnings for index separation ≥3 | 0 |
| Minimum nonlocal centerline separation | 0.230125 mm |

The nominal link length is 3.7/32 = **0.115625 mm**, smaller than the physical strip thickness (0.185 mm). Therefore, the 30 proximity warnings between segments separated by one intervening link should **not** automatically be interpreted as physical self-contact. Those local distances largely reflect the short link length and adjacent geometry. The diagnostic found no nonlocal threshold violation, but is **not** a proof of finite-thickness self-contact admissibility or collision-free dynamics. The near-zero reported floor clearance must not be treated as a robust safety margin.

See `results/v03_geometry_verification.md` and `results/v03_geometry_contact_diagnostics.csv`.

## 5. Experimental evidence and stationary-curl comparison

### 5.1 Experiment 01 — Stationary curl

The recorded experiment `IMG_6054.MOV` captures the soft magnetic strip in a curled configuration while the permanent magnet was **stationary**, with its **North pole directed upward toward the strip**. In the model coordinate convention, the magnet dipole moment points in the +z direction, corresponding to `magnet_angle_rad = pi/2`. The nominal magnet-center vertical coordinate is −41.02 mm, inferred from apparatus geometry. The **physical horizontal alignment of the magnet relative to the strip was not established**; the model's `magnet_x_m = +1.85 mm` is assumed and is not experimentally confirmed.

A frame extracted at approximately **10.0 s** was analyzed by manually clicking **30 sequential centerline points** from one end of the strip to the other. The first tracing attempt contained artificial chords crossing the C-shaped interior and was discarded. A corrected, continuous trace was compared against the selected **32-link quasi-static dipole equilibrium** (the same expanded multistart settings used in the mesh study).

For the comparison, both curves were interpolated at equal **fractions of contour arc length** and divided by their respective total arc lengths. The model curve was aligned by **translation and planar rotation**, without reflection; its endpoint order could be reversed to establish corresponding trace directions. Thus, the reported discrepancy is a shape-comparison statistic after alignment, **not a measurement of predicted absolute position, height, or physical motion**:

\[
\operatorname{RMSE}_{\rm norm}=\sqrt{\frac{1}{K}\sum_{k=1}^{K}\left\|\hat{\mathbf r}_{\rm exp}(u_k)-\hat{\mathbf r}_{\rm model,aligned}(u_k)\right\|^2},\qquad K=120.
\]

| Quantity | Result / provenance |
|---|---|
| Source video | `IMG_6054.MOV` |
| Selected frame | Approximately 10.0 s |
| Magnetic excitation | Stationary cube, North pole up (+z) |
| Experimental digitization | 30 manually selected centerline points |
| Numerical model | v0.3, 32 links, point-dipole approximation, expanded multistart search |
| **Normalized centerline RMSE** | **0.06748 (dimensionless)** |
| Predicted maximum centerline height | 1.35270 mm **in the model only** |
| Experimental height in millimeters | **Not determined** |
| Actual horizontal magnet-to-strip alignment | **Not measured** |

![Figure 4 — Stationary experimental curl versus normalized 32-link model shape](validation/comparisons/Experiment_01_Stationary_Curl/stationary_curl_shape_comparison.png)

*Figure 4. Left: manual experimental centerline trace on the stationary-curl video frame. Right: arc-length-normalized, rigidly aligned experimental and model curves. The C-shaped morphology is broadly similar, particularly near the lower arc, but the model is more compact and the experimental free ends differ. The RMSE of 0.06748 is dimensionless and must not be interpreted as a 6.748% error in curl height or as millimeter-scale accuracy.*

This comparison **supports qualitative shape similarity** but does not establish that the model predicts the correct dimensional deformation. In particular, image perspective/refraction through the dish, point selection, unverified physical magnet horizontal alignment, adopted material-reference constants, and approximate cube-field modeling could all contribute to the discrepancy. Rigid alignment and arc-length normalization intentionally remove translation, orientation, and scale differences; therefore those physical quantities are **not validated** by this metric.

### 5.2 Attempted dimensional calibration and measurement interference

Subsequent calibration recordings (`IMG_6055.MOV` and `IMG_6056.MOV`) included metal digital calipers with their jaws set to a **confirmed 5.00 mm opening**. However, the initial curl and calibration recordings did not maintain a reliably identical camera position/zoom. The same-scene recording did not provide an unambiguous, simultaneously traceable curled centerline and calibration reference at the specimen plane. Therefore, **no pixels-per-millimeter conversion is transferred to the stationary-curl trace**.

During attempts to bring the metal calipers near the magnetic specimen, the strip **moved unexpectedly**. This introduces a serious measurement-disturbance concern and a potential risk of damaging the fragile sample. Caliper-based measurements near the specimen were discontinued. There is insufficient evidence to identify whether the motion came primarily from magnetic field perturbation, mechanical proximity, or both; the observation nonetheless makes the attempted measurement unsuitable as a non-invasive equilibrium measurement.

Future dimensional experiments should use a **nonmagnetic optical calibration reference** (such as a dimensionally checked polymer feature), measured safely away from the active magnet, and positioned in the specimen's imaging plane without contacting the strip. Camera perspective, focus, zoom, magnet-center horizontal coordinate, and magnet angle should remain documented and fixed during the comparison.

### 5.3 Rolling demonstration: scope of evidence

The separate curling and rolling demonstration videos from the System portion of the project demonstrate that the prototype deforms and can move. They are **qualitative system evidence**. The present energy-minimization model does not represent frictional contact, dynamic slip, angular speed, or rolling displacement, and no quantitative rolling prediction is claimed.

## 6. Assumptions and limitations

1. **Two-dimensional quasi-static** energy minimization; no velocities, inertial effects, damping, slip, or true rolling dynamics.
2. **Literature material constants**, not independent measurements of the supplied strip; potential specimen-to-paper differences and uncertain programmed magnetization orientation.
3. **Point dipole** instead of finite-cube magnetic field; nominal N52 remanence and unverified magnet angle/horizontal alignment.
4. **Approximate specimen vertical separation**, including assumed dish-floor thickness and neglected possible air gaps.
5. **Artificial persistent floor contact** through vertical shifting to the lowest-node contact; no complementary unilateral contact reactions or static-friction constraints.
6. **No finite-thickness self-contact energy/constraints**; pairwise distance diagnostics are post hoc, not enforced during optimization.
7. **Multistart local optimizers**, not certified global minimization. Mesh and start-seed effects are visible especially at low N.
8. **Discrete shape approximation and phase convention** must be reconciled with the actual material orientation and operating frame.
9. **One uncalibrated, normalized experimental shape comparison** is available (Section 5); absolute deformation, energy, translation, speed, and obstacle traversal are not quantitatively validated. Metallic calibration tools disturbed the specimen and could risk damage.
10. The original `magnetic_strip.py` clamped-end solution is a **baseline-only variant** and is not used as a substitute for the freely deforming specimen in the dish.

## 7. Numerical evidence and reproducibility

The results in this package are copies of the **latest** supplied outputs. Keep them together under `02_Modeling/` so the Markdown figure links resolve:

```text
02_Modeling/
  Modeling_Report.md
  model/
    magnetic_strip.py
    free_contact_strip.py
    free_translation_strip.py
    mesh_convergence_v03.py
    parameter_sensitivity_v03.py
    check_strip_geometry_v03.py
  calibration/
    01_Magnet_Assembly_Vertical_Reference.jpg
    Magnet_Geometry_Worksheet.md
    Magnet_Geometry_Measurements.csv
  results/
    v03_translation_comparison.png
    v03_mesh_convergence.png
    v03_mesh_convergence.csv
    v03_parameter_sensitivity.png
    v03_parameter_sensitivity.csv
    v03_geometry_contact_diagnostics.csv
    v03_geometry_verification.md
  validation/
    comparisons/Experiment_01_Stationary_Curl/
      stationary_curl_shape_comparison.png
      experiment_centerline_pixels.csv
      normalized_shape_comparison.csv
      comparison_metadata.json
      selected_frame.png
    measurements/Experiment_01_Stationary_Curl/
      metadata.md
```

Suggested reproduction (run from project `02_Modeling/model/` directory with NumPy, SciPy, and Matplotlib installed):

```bash
python3 test_model.py
python3 test_free_contact.py
python3 test_free_translation.py
python3 free_translation_strip.py
python3 mesh_convergence_v03.py
python3 parameter_sensitivity_v03.py
python3 check_strip_geometry_v03.py
```

**Version control note:** Older copies of the same result filenames were generated with placeholder \(E,M\), earlier magnet offsets, and narrower search seeds. The values quoted in this report require the *literature-parameter settings* \(E=84.5\ \mathrm{kPa}, M=62\ \mathrm{kA/m}\), \(z_m=-41.02\ \mathrm{mm}\), and the **expanded** multistart configuration. Preserve code and results from that same run for auditability. The active `Parameters.md` and `README.md` were synchronized with the reference parameters and current implementation. Preserve the experimental CSV and comparison metadata generated on the Mac; the illustration in this report is not a substitute for those raw trace records.

## 8. Conclusion and remaining improvements

A physically motivated reduced-order model has been implemented and subjected to multiple numerical checks. With published reference material properties and an estimated apparatus geometry, expanded multistart minimization finds a consistent curled equilibrium. The 24- and 32-link shapes agree closely, and adding horizontal translation modestly lowers the computed energy. Parameter perturbations show sensitivity to stiffness, magnetization, remanence, and separation.

**Rubric evidence:** documented physical formulation, parameter provenance, test results, mesh-refinement comparison, parameter-sensitivity comparison, and explicit limitations. **Preliminary experimental result:** a manually traced stationary C-shaped strip yielded a **dimensionless normalized centerline RMSE of 0.06748** after rigid shape alignment, with no physical image-scale calibration. **Not demonstrated:** absolute specimen shape accuracy, fully validated permanent-magnet field, contact-force/self-contact physics, or dynamically predicted rolling. Bringing metal calipers near the specimen disturbed the configuration, so the recommended next calibration is nonmagnetic and optical. Those are the highest-priority scientific extensions, rather than reasons to portray the current model as experimentally validated.

## References

1. W. Hu, G. Z. Lum, M. Mastrangeli, and M. Sitti, “Small-scale soft-bodied robot with multimodal locomotion,” *Nature* **554**, 81–85 (2018), DOI: [10.1038/nature25443](https://doi.org/10.1038/nature25443).
2. Hu et al., *Supplementary Information*, especially **S1A** (material fabrication and characterization), **S3A** (quasi-static magnetoelastic bending formulation), **S5** (rolling model), and **Fig. S1** (programmed magnetization). Official supplementary PDF supplied with the project: `41586_2018_BFnature25443_MOESM1_ESM.pdf`.
3. ME 696 project description and user's prototype measurements / simulation scripts (December 2026); measurement conventions and figures as identified above.
