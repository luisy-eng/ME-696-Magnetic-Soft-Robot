# ME 696 — Magnetic Soft Robot

**Author:** Luis Hernandez  
**Institution:** University of Hawaiʻi at Mānoa  
**Semester:** Fall 2026  
**Project:** Individual graduate engineering project

## Live Website

https://me696-magnetic-soft-robot.onrender.com

## Project Overview

Design, fabrication, magnetoelastic modeling, experimental
analysis, and interactive simulation of a miniature
magnetically actuated soft robot.

## Repository Structure

| Directory | Description |
|---|---|
| 01_System | Hardware, CAD, firmware and assembly |
| 02_Modeling | Magnetoelastic and locomotion models |
| 03_Experimental_Validation | Experimental analysis |
| 04_Obstacle_Traversal | Dynamic solver and simulator |
| 05_Website | Project website |
| 06_Final_Presentation | Presentation materials |
| 07_Final_Report | Technical documentation |
| 08_Final_Submission_Tools | Submission generation |

## Local Installation

Python 3.11 is recommended.

    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements.txt

## Launch Website

    ME696_ENABLE_LIVE=1 python3 -m web3d.server

Open http://127.0.0.1:8765

## Interactive Simulation

The simulator calculates planar magnetoelastic dynamics
and provides a rotatable three-dimensional visualization.

The public deployment supports interactive playback of
reference trajectories. Local execution additionally
supports custom numerical calculations.

## Obstacle Traversal

The reference dynamic simulation demonstrates sampled
collision-free crossing of a 1.85 mm obstacle, equivalent
to ten times the robot thickness, followed by far-side
ground contact and near-zero final center-of-mass velocity.

Three numerical resolutions demonstrate crossing success.

## Scientific Limitations

The model retains uncalibrated contact and damping
parameters, high bending strains, imperfect self-contact,
and incomplete quantitative numerical convergence.

The ideal uniform-field switching sequence has not been
physically demonstrated using the supplied permanent magnet.

Raw experimental videos are preserved separately in the
original research workspace and are not included here.

## Academic Transparency

AI assistance was used in software development,
numerical analysis, troubleshooting and documentation.
Simulation results are distinguished from physical
experimental observations.
