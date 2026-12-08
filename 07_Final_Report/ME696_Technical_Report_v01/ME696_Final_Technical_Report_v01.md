# Magnetically Actuated Millimeter-Scale Soft Robot

**ME 696 Final Technical Report | Fall 2026**<br/>Project topic: miniature magnetic sheet robot, X-Y rotating-magnet actuation, reduced-order magnetoelastic model, experimental screening, and obstacle-contact study.

**Executive summary.** An X-Y servo stage positions a rotating N52 cube beneath a fixed acrylic-supported magnetic strip. The controller provides magnet position and continuous-servo drive commands, and the robot was recorded under three commanded rotation rates. A discretized quasi-static model produces a candidate rolling/curling cycle, while a separate obstacle-aware contact study tests interaction with a step ten times the strip thickness. The website replays saved numerical predictions in two distinct modes.

![Figure 1. CAD-style view of the student-developed magnet-positioning stage (illustrative design visualization).](cad_isometric_x_y_stage_assembly.png)


## Principal outcomes and qualifications

Deliverable / metric | Documented result

Predicted flat-ground candidate COM travel | +4.172 mm per modeled 360-degree sequence; not a validated experimental displacement

Recorded actuation conditions | SPIN 1625, 1650, 1700 microseconds; approximately 6.00, 8.57, 14.74 RPM

Obstacle study | 1.850 mm step (10t); contact at ~164.90 degrees; no complete traversal

Website | Five-section local web site, with interactive replay of 428 baseline and 306 obstacle states

Unmet validation criterion | Matched experimental-versus-model COM or shape error remains unavailable



**Submission status.** This report documents genuine achievements and known gaps. Quantitative error under matched three-condition measurements, a successful obstacle crossing, and a verified improvement in experimental prediction accuracy have **not** been demonstrated.


---


# 1. Motivation, goals, and literature

Magnetically programmed soft robots can change configuration under remote magnetic fields, making them attractive as research platforms for small-scale locomotion and obstacle negotiation. Hu et al. (2018) demonstrated multimodal motion with patterned magnetization. This project examines whether a low-cost rotating permanent magnet and servo-positioning stage can produce controlled shape change and whether a reduced-order computational representation captures key deformation trends.

## Project objectives

The course asks for a motorized permanent-magnet platform, real measurements of deformation and rolling under controlled settings, a physics-based predictive model and interactive web simulator, comparison of predictions to experiments under at least three conditions, and a simulated traversal of an obstacle of height at least ten body thicknesses. Graduate-level work additionally requires identifying a model limitation, implementing a justified refinement, and quantifying whether predictions improve.

## Technical approach

The platform combines three subsystems: (1) a stationary level acrylic specimen holder, (2) a movable X-Y stage with a continuously rotating magnet, and (3) a Python-based numerical model. The model treats the strip as a planar, approximately inextensible chain of elastic links, with a programmed magnetization direction that varies along arclength. A point dipole represents the cube magnetic field. The obstacle investigation introduces separate geometric contact constraints, support candidates, and angular continuation.

## Research contribution and scope

The main project contribution is an integrated design-to-test workflow: mechanical actuation, command-level speed calibration, numerical equilibrium and geometric audits, three-camera-trial screening, and a transparent website showing both the nominal rolling prediction and unsuccessful obstacle engagement. The obstacle results reveal why a sequence of feasible constrained shapes is insufficient to prove locomotion: contact mode, support reaction, friction and continuous force balance remain necessary.

![Figure 2. Exploded design visualization of the magnet X-Y carriage; dimensions and final printed revisions should be checked against submitted CAD files.](xy_lite_exploded.png)


**Foundational source.** W. Hu, G. Z. Lum, M. Mastrangeli, and M. Sitti, “Small-scale soft-bodied robot with multimodal locomotion,” Nature (2018), doi:10.1038/nature25443. Material parameters below are adopted as literature reference values, not independent specimen measurements.


---


# 2. Hardware design and fabrication

## Actuation architecture

A rotating 19.05 mm (3/4 in) N52 neodymium cube is carried on a servo-controlled X-Y translation stage under a stationary acrylic plate and clear sample dish. The sample holder is approximately 59.66 mm in outside diameter, measured by caliper. The robot itself remains on the stationary support; the X-Y servos translate the **magnet**, not the acrylic platform.

Subsystem | Implemented configuration

Controller | Arduino Uno R3; controller firmware issues servo microsecond commands

X-Y actuators | Two DS3245SG position servos; D9 and D10; 1500 microseconds nominal neutral

Rotating actuator | INJORA INJS035-360 continuous-rotation servo, D11

Supply | Approximately 5 V servo power supply; electrical power not independently characterized

Magnet | N52 cube, nominal 19.05 mm side

Specimen and support | Provided preprogrammed magnetic strip in clear dish on rigid acrylic platform

Estimated center-to-specimen-plane gap | 41.02 mm; from 34.73 + 5.37 + assumed 0.92 mm; needs physical verification



## Assembly and setup

The stage components were designed for additive manufacturing and assembled to carry the rotation servo and cube magnet beneath the stationary sample. X and Y servo horns/links provide horizontal stage motion. The Arduino controls positions and pulse-width commands. At operating neutral settings, the rotating servo command is 1500 microseconds; higher command values were used for steady rotation tests. Mechanical alignment, magnet-to-dish spacing, securing the cube, and maintaining a level dish are essential for reproducibility.

![Figure 3. Hardware/printed-part montage from the project development record.](xy_actual_parts_montage.png)


**Specimen fabrication versus stage fabrication.** The magnetic sheet was supplied to the class. Following Hu et al., magneto-elastic composites use magnetic particles embedded in a soft matrix and a programmed magnetization profile. Exact fabrication conditions and magnetic remanence of this supplied specimen were not independently measured; the report does not claim the student fabricated the magnetic strip.


---


# 3. Physical model and numerical solver

## Reduced-order magnetoelastic formulation

The strip length L=3.7 mm is divided into N=12 inextensible segments of length ds=L/N. Node positions satisfy r[i+1]-r[i]=ds[cos(theta[i]), sin(theta[i])]. With rectangular cross section, I=wt^3/12 and bending energy is U_b=(EI/(2ds)) sum (theta[i+1]-theta[i])^2. The programmed reference magnetization angle is beta(s)=2*pi*s/L+beta0. The magnetic potential is U_m=-M*w*t*ds sum{u(theta[i]+beta[i]) dot B(r_mid[i])}, where u is a unit vector. The modeled equilibrium minimizes U_b+U_m.

## Magnetic field and boundary approximations

A point-dipole field B(R)=mu0/(4*pi*|R|^3) [3(m dot Rhat)Rhat-m] approximates the finite N52 cube. The approximate magnet-center vertical separation is 41.02 mm; its tolerance, field magnitude, orientation, and x-y alignment are not directly calibrated. The model assumes planar quasi-static response. It cannot predict actuation-rate dependence without additional dissipation or inertial physics.

## Numerical solution and baseline verification

The SciPy-based optimizer searches equilibrium shapes while enforcing link length kinematically. A baseline modeling study compared fixed versus freely translating horizontal positions and mesh resolutions, with no guarantee of a global minimum. The adopted 428-state rolling/curling sequence, reconstructed over a nominal 90 to 450 degree rotation, produces a conditional COM X displacement of +4.172 mm. This is a model-generated candidate path with prescribed contact modes, **not** a force-certified rolling solution.

![Figure 4. Comparison of prescribed horizontal position and optimized static equilibrium; the offset is not a rolling-distance prediction.](v03_translation_comparison.png)


Earlier expanded-search numerical study: the freely translating static equilibrium gave x=+1.513 mm and a total energy reduction of approximately 0.319% relative to a fixed x=0 reference. This comparison quantifies the influence of relaxing an artificial position constraint; it is **not** experimental prediction accuracy.


---


# 4. Verification, sensitivity and refinement

## Numerical and physical checks

The project audited line-segment length preservation, geometric crossings, floor clearance, proximity of nonlocal strip sections, and solver success. In the v0.22 full-cycle audit, no centerline intersections were reported, but some nominal-thickness clearances remained marginal. A post-fit Coulomb-cone screening with assumed coefficient mu=0.35 did not constitute a coupled contact-force solution. These diagnostics screen obvious problems but cannot certify full-strip physical motion.

![Figure 5. Static-equilibrium mesh study; reported close agreement between 24 and 32 links was specific to that case.](v03_mesh_convergence.png)


## Graduate-level refinement: what was actually quantified

Two justified numerical extensions were implemented: (a) allowing a static horizontal equilibrium position rather than forcing x=0, and (b) adding obstacle nonpenetration/support-candidate constraints to the rolling-study geometry. The first changed the static minimum energy by about 3.52e-9 J (0.319% of the magnitude of the fixed-position value); the second allowed a 305-increment obstacle-contact sequence from 164.75 to 180 degrees without geometric penetration at sampled poses. Neither result measures improvement in prediction **accuracy** against ground truth.

For the static mesh refinement study, the N=24 vs N=32 shape RMS difference was 0.001538 mm (1.54 micrometers) and relative energy difference about 0.043% in the reported benchmark; other mesh cases differed more. A sound experimental refinement evaluation would fit specimen stiffness/magnetization and compare baseline-versus-refined errors on held-out videos using identical phase, scale, and camera reference.

**Unmet ME 696 criterion:** Although refinement was implemented and its effect on numerical energy/contact feasibility was quantified, improvement in experimentally observed prediction accuracy has not been measured. This remains a distinct requirement rather than a completed result.


---


# 5. Experimental procedure and actuation trials

## Three actuation conditions

Experiments used the same approximate 5 V configuration and nominal neutral X/Y commands while varying continuous-rotation servo pulse width. Speed was estimated by manually timing five magnet revolutions; this is a command-to-average-speed calibration, not phase-locked sensing. Three portrait videos were recorded at approximately 120 frames per second, one for each condition. The video recording durations are not the same as calibrated revolution periods.

Condition | SPIN command | Five turns | Estimated RPM | Period/turn

C01 | 1625 microseconds | 50.00 s | 6.000 | 10.00 s

C02 | 1650 microseconds | 35.00 s | 8.571 | 7.00 s

C03 | 1700 microseconds | 20.35 s | 14.742 | 4.07 s



## Preliminary video-derived displacement screening

Condition | Approx. projected feature displacement | Interpretive limitation

C01 | 20.818 mm | High camera-motion uncertainty; likely inflated

C02 | 2.467 mm | Uncertified projected feature motion

C03 | 5.354 mm | Uncertified projected feature motion



The above numbers were extracted from manually selected dark-strip features and dish-based pixel calibration. The camera was moving/oblique, the sample plane and calibration landmarks were not coplanar, and the actual magnet phase was not recorded. They are neither signed COM X displacements nor verified one-cycle rolling distances. Their variation cannot be attributed causally to servo RPM, and a percentage error against the +4.172 mm predicted COM X travel is not meaningful.

## Reproducible procedure

Position the dish/strip above the N52 cube, set X=Y=1500 microseconds, set neutral rotation, record initial appearance and alignment, command one of the SPIN values, record both magnet rotation and sample behavior, and log the video filename and camera position. For a valid comparison, mount a fixed side-view camera, calibrate mm per pixel in the robot plane, include stationary fiducials, mark magnet pole/phase, measure COM/centerline at paired phases, and repeat each condition.

**Observed versus predicted.** The physical trials show robot deformation and motion under actuation; the model supplies geometric equilibrium predictions. A matched quantitative error table is intentionally not fabricated. The project three-condition validation requirement remains **partial**.


---


# 6. Obstacle-contact investigation (h = 10t)

The required simulated obstacle height is h >= 10t. With nominal t=0.185 mm, the chosen step is h=1.850 mm, x=2.00 to 2.35 mm (width 0.35 mm). An initial baseline screening found 196 of 428 sampled rolling configurations intersecting this hypothetical obstacle; thus, overlaying the obstacle on flat-ground motion is not an obstacle-traversal simulation.

## Obstacle-aware solver sequence

Versions v0.3-v0.6 introduced sampled nonpenetration constraints, fixed/support-candidate equilibria, and adaptive angular continuation. Candidate support modes included floor, wall, and top, although the accepted continuous branch in the final 164.75-180 degree interval remained prescribed floor support, typically node 3 after first contact. No contact-complementarity law or positive normal reaction was certified.

![Figure 6. Geometry audit of the obstacle-contact sequence. This is a constrained-pose study, not a successful traversal.](me696_actual_v07_geometry_motion.png)


Metric from v0.7 | Result

Accepted configurations | 306 including start seed (305 increments)

First zero-gap sampled pose | Approximately 164.90 degrees

COM X change | +0.2192 mm

COM Z change | +0.0707 mm

Maximum estimated upper surface | 1.85087 mm (0.00087 mm above nominal step)

Final rear margin past x=2.35 mm | -1.7973 mm

Entire strip clears far edge | No



The strip touches the wall/step in the sampled model but never moves its entire length beyond the far edge. The approximately 0.9 micrometer apparent over-height is below the confidence warranted by a circular thickness proxy and sampled contact discretization. Full traversal is **not demonstrated**, and no physically feasible obstacle-crossing sequence is claimed.


---


# 7. Website, simulation, comparison and limitations

## Browser-based demonstration

The project includes a local HTML/CSS/JavaScript website in 05_Website/site with five required sections: Design, Fabrication, Modeling &amp; Simulation, Experiments, and Comparison. Its interactive interface replays the saved 428-state baseline model and a separate 306-state obstacle-contact study, with playback, angle scrubbing, stepping, camera/view controls, reset, and appropriately labeled model limitations. Site availability on a public URL has **not** been verified for this report; local testing uses http://localhost:8000. Add the final deployed website URL here before submission: **[PUBLIC WEBSITE URL REQUIRED]**.

## Predictive-model qualification

The website visualizes precomputed numerical outputs. Its controls do not re-solve magnetoelastic equilibria when the user changes magnetization amplitude or material properties. As a result, the current browser implementation is an interactive replay rather than the fully parameter-editable predictive simulator required by the project description. Simulated motion should remain explicitly separated from camera-recorded physical behavior.

## Main sources of mismatch

Model uncertainty comes from assumed literature material constants, unknown specimen magnetization phase, a finite-cube-to-dipole approximation, an uncalibrated 41.02 mm gap, idealized 2D motion, and prescribed contact mode/slide mechanics. Measurement uncertainty comes from moving/oblique phone footage, uncertain sample-plane metric calibration, lack of rotor phase registration, feature selection, and no repeated quantified measurement distributions.

## Concrete improvement plan

A defensible next iteration would (1) calibrate the magnet field and pole phase, (2) image the centerline from a fixed orthogonal camera with same-plane fiducials, (3) identify specimen stiffness and remanent magnetization, (4) fit one test and validate on withheld conditions, and (5) add complementarity-based normal contact and friction with verified inter-step nonpenetration. This is expected to address major modeling deficiencies, but no unmeasured accuracy improvement is asserted.

**Results in context.** The nominal baseline predicts COM travel of +4.172 mm over its idealized sequence. Experimental projected feature movements of 20.818, 2.467, and 5.354 mm are not the same quantity and cannot be reported as model errors. The obstacle replay establishes geometric contact, not a successful crossing.


---


# 8. Reproducibility, AI verification and conclusions

## Reproduction and project records

The project tree is organized into 02_Modeling (model scripts and versioned results), 03_Experimental_Validation (condition videos, calibration, preliminary screening, figures and reports), 04_Obstacle_Traversal (v0.1-v0.7 scripts, accepted-pose geometry and motion audit), and 05_Website/site (static viewer and data). The Arduino source records servo command logic. CAD/STL parts include stage carriage, plate and servo supports. Source models use Python, NumPy, SciPy and Matplotlib; the web preview uses Python standard-library http.server.

Suggested reproducibility check: run the frozen baseline model audits, reproduce the baseline geometry CSV, compare the 428-state sequence against saved results, run v0.7 geometry analysis on v07_node_geometry.csv, verify its 306 states and numeric summary, start the website locally and test both replay modes. Package all STL/CAD source revisions, actual firmware, video files, and the final public website URL; these files are not all embedded in this PDF.

## Generative AI assistance and independent verification

Generative AI assisted with model formulation/code, Arduino command scaffolding, plotting and CSV scripts, numerical diagnostics, obstacle solver iterations, website JavaScript, and draft documentation. Independent verification included rerunning scripts locally, reproducing baseline audit values, checking optimizer success and contact gaps, testing behavior with real uploaded geometry, and rejecting physically unsupported claims. Examples of corrections: camera-motion artifacts initially appeared as robot travel; the measured tracking values were downgraded to preliminary. Several apparent numerical obstacle solutions were rejected because they contained discontinuous pose jumps, penetration, or no complete body crossing. The current report was AI-assisted and requires final student review before submission.

## Conclusions

The work demonstrates a built and operable magnetic-actuation platform, command-level speed calibration, a reproducible reduced-order planar equilibrium model, and an interactive website visualizing model shapes and limits. The 1.850 mm step study quantifies a nontraversing contact branch: +0.219 mm COM X and +0.071 mm COM Z, with rear clearance -1.797 mm. Its main lesson is that geometric proximity and local equilibrium do not establish force-consistent crawling or step traversal.

**Outstanding for full rubric compliance:** matched quantitative errors under three conditions, a complete simulated obstacle crossing, a quantified improvement in measured prediction accuracy after graduate-level refinement, and confirmation of a publicly accessible predictive web simulator. These have been reported transparently rather than fabricated.

## References

[1] Hu, W., Lum, G. Z., Mastrangeli, M., and Sitti, M. “Small-scale soft-bodied robot with multimodal locomotion.” *Nature* (2018). doi:10.1038/nature25443. [2] Wang, T. *ME 491/696: Miniature Mobile Bio-inspired Soft Robotics - Final Project Description*, Fall 2026, v1.0. [3] Project-generated numerical and experimental records: modeling v0.21-v0.24, experimental screening and obstacle geometry v0.7 (December 2026).
