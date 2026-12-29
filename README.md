# Furuta Pendulum — Hybrid Control, HIL & Real-Time 3D Digital Twin

**Faculty of Engineering — Ain Shams University | Mechatronics Engineering Department**  
**Courses:** MCT411 (Hybrid Control Systems) / MCT413s (Control Systems Design 2) / MCT414 (Modern Control) — Fall 2026

## Team Members
| Name | Student ID | Role |
|---|---|---|
| Roger Yasser | 2200488 | Team Lead, Hybrid Control (LQR / Stateflow) & HIL Bring-Up |
| Fady Ramy Adel | 2200811 | Theoretical Modelling, CAD / Simscape Validation & Stability |
| Bola Sameh Dawood | 2200492 | Mechanical Fabrication, Wiring, Motor ID & Hardware Safety |
| Mohamed Haitham Mohamed | 2200738 | PID / Pole Placement, Real-Time Dashboard & 3D Digital Twin |

---

## Demo Video & Release Downloads
* **Demo Video (03:39 MP4) & Full Release:** [GitHub Release v1.0](https://github.com/Roggeeerrrr/furuta-pendulum-hybrid-control/releases/tag/v1.0)
* **Direct Video Download:** [Furuta_Pendulum_Demo_Video.mp4](https://github.com/Roggeeerrrr/furuta-pendulum-hybrid-control/releases/download/v1.0/Furuta_Pendulum_Demo_Video.mp4)
* **Technical Report:** [`06_Report_and_Figures/Furuta_Pendulum_Technical_Report.pdf`](06_Report_and_Figures/Furuta_Pendulum_Technical_Report.pdf)

---

## Folder Structure
* `01_Modeling_and_ID/` — SolidWorks CAD parameters (`furuta_params.m`), nonlinear Euler–Lagrange ODE (`furuta_ode.m`), Phase 1 open-loop validation (`phase1_validation.m`), and experimental unloaded/arm-loaded GA25-370 motor step-response identification (`motor_id_unloaded.m`, `motor_id_arm.m`, raw `.txt` logs, and `.mat` parameters).
* `02_Controller_Design/` — Upright linearization (`furuta_linearize_upright.m`), Dual-Loop PD/PID (`furuta_design_pid.m`), Pole Placement (`furuta_design_pp.m`), LQR (`furuta_design_lqr.m`), Phase 2 benchmark & stability margins (`phase2_rubric_completion.m`, `RUN_PHASE1_AND_PHASE2.m`).
* `03_Simulink_Models/` — Final Hardware-in-the-Loop Arduino Mega 2560 model (`furuta_hw_final.slx`), final Simscape hybrid simulation model (`furuta_sim_final.slx`), Phase 1 & 2 Simscape models (`furuta_simscape.slx`, `furuta_closedloop_simscape.slx`), parameter archive (`furuta_hw_params.mat`), and dated version backups (`Backups/`).
* `04_Dashboard_and_Digital_Twin/` — Unified single-window MATLAB Real-Time Dashboard & Embedded 3D Digital Twin (`FurutaDashboardApp.m`), programmatic model builder (`build_furuta_final_models.m`), report figure generator (`generate_report_figures.m`), and standalone 3D twin replay (`test_3d_twin.m`).
* `05_CAD_STL/` — 3D SolidWorks `.STL` bodies (`Base_stl.STL`, `arm_stl.STL`, `pendulum_stl.STL`) referenced by Simscape Multibody.
* `06_Report_and_Figures/` — Final Technical Report (`.pdf` and `.docx`), all 300-DPI report figures, and TA Oral Defense Guide.
* `07_Demo_Video/` — Project demonstration video (`Furuta_Pendulum_Demo_Video.mp4`).

---

## Quick Start (MATLAB R2024b)
1. **Run Phase 1 & Phase 2 Modeling, Stability & 3-Way Simscape Benchmark:**
   ```matlab
   addpath(genpath(pwd));
   run('02_Controller_Design\RUN_PHASE1_AND_PHASE2.m');
   ```
2. **Launch the Unified Real-Time Dashboard & Embedded 3D Digital Twin:**
   ```matlab
   addpath(genpath(pwd));
   app = FurutaDashboardApp;
   ```
   * Choose **Simscape Simulation (`furuta_sim_final`)** and click **▶ START** for real-time paced simulation.
   * Choose **Real Hardware HIL (`furuta_hw_final`)**, click **▶ START**, then click **Monitor & Tune** on the Simulink **HARDWARE** tab for live Arduino Mega 2560 synchronization.
