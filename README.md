# 🚗 Automotive Wiper System Control — MBD Project

A Model-Based Development (MBD) project implementing an **automotive wiper system controller** using MATLAB/Simulink and Stateflow. Built as part of the Udemy course **"Model Based Development (MBD) Using Simulink & Stateflow"**.

---

## 📁 Repository Structure

```
.
├── wiper_project.slx     # Simulink model — wiper control logic with Switch-Case subsystems
├── wiper_state.slx       # Stateflow model — state-machine-based wiper controller with test harnesses
└── README.md
```

---

## 🧠 Project Overview

The project models a complete automotive wiper control system that takes driver inputs and sensor feedback and drives a wiper motor at the correct speed. It was implemented in **two complementary approaches** to demonstrate different MBD paradigms:

| File | Approach | Key Technique |
|------|----------|---------------|
| `wiper_project.slx` | Dataflow / Subsystem-based | Switch-Case + Function-Call Subsystem |
| `wiper_state.slx` | State-machine-based | Stateflow Chart + Simulink Test Harnesses |

---

## ⚙️ System Inputs & Outputs

### Inputs
| Signal | Data Type | Range | Description |
|--------|-----------|-------|-------------|
| `WiperMode` | `uint8` | 0–3 | Driver-selected wiper mode (Off / Auto / Low / High) |
| `RainSnsError` | `boolean` | 0–1 | Rain sensor fault flag |
| `WiperSpdRq` | `uint8` | 0–7 | Requested wiper speed (used in Auto mode) |

### Outputs
| Signal | Data Type | Description |
|--------|-----------|-------------|
| `Motor_PWM` / `MotorPWM` | `double` | Duty cycle command to the wiper motor (0.0 – 1.0) |
| `WiperActv` / `ActivMode` | `boolean` | Wiper active flag |

---

## 📂 Model 1 — `wiper_project.slx` (Simulink Switch-Case Approach)

### Architecture

The top-level model uses a **Function-Call Generator** (sample time = 1 ms) to trigger a **Function-Call Subsystem** that houses all control logic.

```
Signal Builder (test vectors)
    ├── WiperMode   ──┐
    ├── RainSnsError ─┤──► Function-Call Subsystem ──► Motor_PWM
    └── WiperSpdRq  ──┘                              └──► WiperActv
```

### Control Logic (Function-Call Subsystem)

A **Switch-Case block** dispatches on `WiperMode` to four action subsystems:

| Case | Mode | Action Subsystem | Behavior |
|------|------|-----------------|----------|
| `0` | Off | Switch Case Action Subsystem | `Motor_PWM = 0`, wiper inactive |
| `1` | Auto | Switch Case Action Subsystem 3 | PWM computed via 1-D lookup table + low-pass filter |
| `2` | Low Speed | Switch Case Action Subsystem 1 | Fixed `Motor_PWM = 0.4` |
| `3` | High Speed | Switch Case Action Subsystem 2 | Fixed `Motor_PWM = 0.7` |

**Auto Mode detail (Subsystem 3):**
- Uses a **1-D Lookup Table** (`table_x_data` / `table_y_data`) to map `WiperSpdRq` to a target PWM value.
- Applies a **first-order IIR low-pass filter** (α = 0.02 / β = 0.98) using a Unit Delay for smooth motor ramp-up/ramp-down.
- A **Switch block** gates the new target through the rain sensor error flag — if `RainSnsError = 1`, the target is forced to 0 (safe fallback).

**Wiper Active flag:** derived by comparing the merged `Motor_PWM` output against 0 using a *Compare To Constant* block (`> 0`).

### Simulation & Verification
- A **Signal Builder** block provides predefined test scenarios covering all four modes and sensor fault injection.
- A **Scope** block monitors all five key signals simultaneously: `WiperMode`, `RainSnsError`, `WiperSpdRq`, `Motor_PWM`, and `WiperActv`.

---

## 📂 Model 2 — `wiper_state.slx` (Stateflow State-Machine Approach)

### Architecture

The same control problem is solved using a **Stateflow Chart** embedded inside a Function-Call Subsystem. The chart implements a clean hierarchical state machine.

```
Inputs: WipMod, RnSnsEr, WipPWM
         │
         ▼
  Function-Call Subsystem
         │
         ▼
    [Stateflow Chart]
         │
         ├──► ActivMode (boolean)
         └──► MotorPWM  (double)
```

### Stateflow Chart — States & Transitions

The chart has **four OR states** and one **connective junction**:

```
            ┌─────────────────────────────────────────────────────┐
            │                  Stateflow Chart                    │
            │                                                     │
  ──►  Off_mode ◄──[WipMode==0 || (WipMode==1 && RnSnsEr==1)]── ●Junction
       entry:              │                                      │
       MotorPWM=0          │ [WipMode~=0]                         │
       ActivMode=0         ▼                                      │
                      ◄──Junction──►                              │
                     /       │      \                             │
          [WipMode==2]  [WipMode==1]  [WipMode==3]               │
                ▼            ▼              ▼                     │
          LowSp_mode      Auto          HighSp_mode              │
          entry:          entry:        entry:                   │
          MotorPWM=0.4    MotorPWM=     MotorPWM=0.7            │
          ActivMode=1     TablePWM()    ActivMode=1              │
                          ActivMode=1                            │
            └───────────────────────────────────────────────────┘
```

| State | `MotorPWM` | `ActivMode` |
|-------|-----------|-------------|
| `Off_mode` | `0` | `false` |
| `LowSp_mode` | `0.4` | `true` |
| `HighSp_mode` | `0.7` | `true` |
| `Auto` | `TablePWM(WipPWM)` (lookup) | `true` |

**Key transition conditions:**
- `Off → Active`: `[WipMode ~= 0]`
- `Active → Off`: `[WipMode == 0]` or `[WipMode == 1 && RnSnsEr == 1]` (auto mode with sensor fault)
- Between active states: driven by the current `WipMode` value at the connective junction

**`TablePWM` Simulink Function:** A Stateflow-embedded Simulink function that maps the `WipPWM` speed request (uint8, 0–7) to a PWM duty cycle via a lookup table. Used exclusively in Auto mode.

### Simulink Test Harnesses

Two **Simulink Test** harnesses are included for verification:

| Harness | Created | Purpose |
|---------|---------|---------|
| `wiper_state_Harness1` | 2026-06-06 | Baseline functional test — all four wiper modes |
| `wiper_state_Harness2` | 2026-06-06 | Extended test — rain sensor error handling & edge cases |

Both harnesses use **Test Sequence** blocks as stimulus sources and **Test Assessment** blocks for automated pass/fail checking, following the Simulink Test workflow.

---

## 🛠️ Tools & Requirements

| Tool | Version |
|------|---------|
| MATLAB | R2024a (saved on win64) |
| Simulink | R2024a |
| Stateflow | R2024a (for `wiper_state.slx`) |
| Simulink Test | R2024a (for test harnesses) |

---

## 🚀 How to Run

1. Open MATLAB R2024a (or later).
2. Open either `.slx` file in Simulink.
3. For `wiper_project.slx`: Press **Run** — the Signal Builder will drive the simulation and results appear on the Scope.
4. For `wiper_state.slx`:
   - Open the model and press **Run** for a basic simulation.
   - To run the test harnesses, go to **Apps → Simulink Test**, open the Test Manager, and run `wiper_state_Harness1` or `wiper_state_Harness2`.

---

## 📖 Course Reference

**Course:** Model Based Development (MBD) Using Simulink & Stateflow
**Platform:** Udemy
**Project:** Automotive Wiper System Control

---

## 👤 Author

**Hamza**
Mechatronics & Robotics Engineer
*MBD | Simulink | Stateflow | Automotive Control Systems*
