# V2V Collision Alert System

**Simulation-Based Cooperative Collision Warning Using Vehicle-to-Vehicle Communication**

A Python-based project using **SUMO and TraCI** to design and evaluate a cooperative collision-warning system. The project investigates whether exchanging vehicle telemetry through simulated V2V communication can improve collision-risk detection compared with relying exclusively on locally available information.

<p align="center">
  <img src="results/s3_seed42.png" alt="S3 simulation results" width="85%">
</p>

## Table of Contents

- [Overview](#overview)
- [Objectives](#objectives)
- [System Architecture](#system-architecture)
- [Detection Methodology](#detection-methodology)
- [Simulation Scenarios](#simulation-scenarios)
- [Evaluation Methodology](#evaluation-methodology)
- [Experimental Results](#experimental-results)
- [Visual Results](#visual-results)
- [Technologies](#technologies)
- [Repository Structure](#repository-structure)
- [Installation](#installation)
- [Execution](#execution)
- [Reproducibility](#reproducibility)
- [Limitations](#limitations)
- [Future Improvements](#future-improvements)
- [License](#license)
- [Disclaimer](#disclaimer)

---

## Overview

Conventional collision-warning systems generally rely on information obtained from the vehicle's local perception system. However, local perception may not always provide sufficient information about vehicles that are hidden, obstructed, or outside the sensor's effective range.

Vehicle-to-Vehicle (V2V) communication provides a cooperative alternative: vehicles exchange telemetry such as position, speed, and acceleration to share information about traffic conditions beyond the locally observable environment.

This project implements a simulated V2V collision-warning system and compares two information channels:

- **Channel A – Local Sensing:** A simulated radar-like sensor that estimates the state of a vehicle ahead using locally available information.
- **Channel B – V2V Communication:** A simulated communication channel through which vehicles exchange telemetry messages.

Both channels use the same risk-detection engine, allowing the evaluation to focus on the contribution of the available information rather than differences between detection algorithms.

The system is evaluated using multiple SUMO traffic scenarios, repeated simulation runs, and communication robustness experiments.

> **Project scope:** Academic simulation and experimental evaluation. No physical V2V radio hardware or real-vehicle deployment is involved.

## Objectives

- Model vehicle interactions and braking situations using SUMO.
- Implement a TTC-based collision-risk detection engine.
- Simulate local vehicle perception and cooperative V2V telemetry exchange.
- Compare local sensing and V2V-based detection under equivalent conditions.
- Investigate the impact of communication delay and packet loss.
- Evaluate warning timing, precision, recall, and false alerts.
- Perform multi-seed experiments and statistical comparisons.
- Analyze the trade-off between early warnings and false-positive alerts.

## System Architecture

The project follows a simulation, communication, detection, and evaluation workflow.

```text
                  SUMO Traffic Simulation
                           |
                           v
                  Vehicle Telemetry Data
                           |
              +------------+------------+
              |                         |
              v                         v
       CHANNEL A                  CHANNEL B
       Local Sensing              V2V Communication
              |                         |
       Sensor Range              Message Generation
       and Noise                 and Transmission
              |                         |
              |                  Delay / Packet Loss /
              |                  Measurement Noise
              |                         |
              v                         v
       Estimated Vehicle         Received Vehicle
       State                     State
              |                         |
              +------------+------------+
                           |
                           v
                    Risk Detection
                           |
                           v
                    TTC + EEBL
                           |
                           v
                 Experimental Evaluation
                           |
              +------------+------------+
              |                         |
              v                         v
          CSV Results              Statistical Analysis
                                   and Visualization
```

### Main Components

| Component | Responsibility |
|---|---|
| SUMO | Microscopic traffic simulation |
| TraCI | Python interface for controlling SUMO |
| Local sensor model | Simulates limited-range vehicle perception |
| V2V channel | Simulates telemetry exchange |
| Risk engine | Classifies collision risk |
| EEBL rule | Uses emergency-braking information |
| Evaluation scripts | Calculate metrics and compare channels |
| Configuration | Defines simulation and detection parameters |

## Detection Methodology

### 1. Time-to-Collision (TTC)

Time-to-Collision estimates the time remaining before two vehicles collide, assuming their relative motion continues under the model's assumptions.

A conventional TTC expression for a closing situation is:

\[
TTC = \frac{d}{v_f-v_l}
\]

Where:

- \(d\): distance between vehicles.
- \(v_f\): follower vehicle speed.
- \(v_l\): leading vehicle speed.

The project also uses predictive TTC calculations that account for the leading vehicle's acceleration.

### 2. Risk Classification

The risk engine classifies estimated collision risk into three levels:

| Level | Description |
|---|---|
| Normal | No warning condition |
| Vigilance | Increased collision risk |
| Alert | Critical risk condition |

The thresholds are configurable. A consecutive-step requirement helps reduce unstable changes between risk levels.

### 3. Emergency Electronic Brake Light (EEBL)

The EEBL rule uses information about the leading vehicle's deceleration to identify emergency braking situations.

It complements TTC-based detection by allowing the system to react to braking information before TTC alone indicates sufficiently high risk.

The deceleration threshold and relevant detection range are configurable and evaluated experimentally.

### 4. Identical Detection Engine

Both information channels use the same risk engine:

- Channel A estimates the leading vehicle's state using local sensing.
- Channel B estimates the leading vehicle's state using received V2V messages.

This provides a consistent basis for comparing the contribution of cooperative information.

## Simulation Scenarios

The main evaluation includes four scenarios, each executed with 30 random seeds.

| Scenario | Description | Main Purpose |
|---|---|---|
| S1 | Normal traffic with moderate braking | Evaluate false alerts in non-critical situations |
| S2 | Rapid approach toward a slower vehicle | Evaluate a situation where local TTC detection is already useful |
| S3 | Braking scenario with the leading vehicle visible | Compare local and cooperative information |
| S3b | Braking scenario with the leading vehicle hidden from local observation | Evaluate the benefit of V2V information |

### Communication Robustness Experiments

Two additional experiments investigate communication imperfections.

**S4 – Communication Delay**

Evaluates the effect of increasing V2V message delay, from 0 to 500 ms.

**S5 – Packet Loss**

Evaluates the effect of missing V2V messages, with packet-loss rates up to 30%.

Measurement noise is also considered in the communication-channel model.

## Evaluation Methodology

### Ground Truth

The ground-truth definition is independent of the TTC detector.

A critical episode is identified using the project's specified conditions:

- A vehicle collision.
- Vehicle deceleration greater than 6 m/s².
- DRAC greater than approximately 3.35 m/s².

An alert is considered a true positive when it occurs within the defined 10-second matching window before a critical episode starts, or during the episode.

### Performance Metrics

| Metric | Purpose |
|---|---|
| Precision | Proportion of alerts corresponding to critical episodes |
| Recall | Proportion of critical episodes detected |
| False alerts | Alerts not matched to critical episodes |
| Anticipation delay | Warning timing relative to the start of a critical episode |
| Driver-reaction margin | Time between the warning and the simulated driver's reaction |
| Confidence intervals | Quantify uncertainty in estimated results |
| Wilcoxon signed-rank test | Compare paired results across random seeds |

### Statistical Evaluation

The main scenarios use 30 random seeds each.

Channel A and Channel B are evaluated using paired seeds.

The evaluation includes:

- Mean performance values.
- 95% confidence intervals.
- Paired Wilcoxon signed-rank tests.
- Boxplots of warning anticipation.
- Detection-threshold sensitivity analysis.
- EEBL threshold sweeps.
- Communication delay and packet-loss robustness analysis.

## Experimental Results

### Collision Counts

The 30-seed scenario executions produced the following collision counts:

| Scenario | Simulation Runs | Recorded Collisions |
|---|---:|---:|
| S1 | 30 | 0 |
| S2 | 30 | 4 |
| S3 | 30 | 10 |
| S3b | 30 | 3 |
| **Total** | **120** | **17** |

These counts describe the tested simulation configurations. They are not estimates of real-world collision probabilities.

### Main Findings

#### S1 – Normal Traffic

TTC-only detection produced fewer false alerts than TTC combined with EEBL at the baseline threshold.

The baseline evaluation recorded:

- TTC-only: 5 false alerts for Channel A and 5 for Channel B.
- TTC + EEBL: 11 false alerts for Channel A and 12 for Channel B.

This illustrates the trade-off between detecting emergency braking early and generating unnecessary warnings.

#### S2 – Rapid Approach

The V2V channel did not provide a statistically significant warning-time advantage over local sensing.

Channel B produced a warning approximately 0.08 seconds later than Channel A, with a Wilcoxon p-value of 0.125.

This demonstrates that V2V information does not necessarily improve every traffic situation.

#### S3 – Visible Leading Vehicle

With TTC + EEBL, Channel B produced an alert approximately 0.16 seconds earlier than Channel A.

The difference was statistically significant (p = 0.0007), but the practical improvement was relatively small because the leading vehicle was already visible to the local sensor.

#### S3b – Hidden Leading Vehicle

The largest benefit was observed in the hidden-vehicle scenario.

With TTC + EEBL:

| Metric | Channel A | Channel B |
|---|---:|---:|
| Driver-reaction margin | +0.92 s | +2.60 s |

The V2V channel provided approximately **1.68 seconds of earlier warning** compared with the local-sensing channel.

This result demonstrates the potential value of cooperative telemetry when the leading vehicle cannot be observed locally.

**Interpretation:** The critical episode starts when the leading vehicle begins braking. Therefore, anticipation measured relative to episode start can be negative even when the warning occurs before the follower's simulated driver reacts. The driver-reaction margin is also reported to describe the warning-time difference.

### EEBL Threshold Analysis

The threshold sweep illustrates the trade-off between false alerts and warning behavior.

For Channel B in the tested S1 and S3b configurations:

| EEBL Threshold | S1 False Alerts | S3b Driver-Reaction Margin |
|---|---:|---:|
| 3.0 m/s² | 17 | +2.60 s |
| 4.0 m/s² | 12 | +2.60 s |
| 5.0 m/s² | 5 | +2.60 s |

The result at 5.0 m/s² must be interpreted in the context of the tested S1 braking range, which did not exceed 4.8 m/s². The remaining false alerts correspond to the TTC-only baseline.

### Communication Robustness

**S4 – Delay**

Increasing communication delay reduces the benefit of V2V information.

In the S3b configuration, Channel B remained ahead of Channel A across the tested delay range. In S3, where the leading vehicle was already visible, the V2V advantage disappeared at higher delay.

**S5 – Packet Loss**

In the S3b configuration, 30% packet loss reduced the driver-reaction margin by approximately 0.05 seconds, from +2.60 s to +2.55 s.

All 42 critical episodes in the tested robustness evaluation were detected.

These observations apply only to the tested scenarios and communication model.

## Visual Results

The repository contains the following experimental plots.

### 1. S3 Simulation Analysis

Illustrates the evolution of TTC and vehicle distance during the S3 braking scenario.

![S3 simulation results](results/s3_seed42.png)

### 2. Multi-Seed Evaluation

Shows the distribution of warning anticipation across simulation runs.

![Multi-seed evaluation](results/s7_boxplots.png)

### 3. EEBL Threshold Sweep

Illustrates the effect of changing the EEBL deceleration threshold.

![EEBL threshold analysis](results/s8_eebl_sweep.png)

### 4. Communication Robustness

Summarizes the communication robustness experiments.

![Communication robustness](results/s8_robustness.png)

## Technologies

| Technology | Role |
|---|---|
| Python | Simulation orchestration, detection, and evaluation |
| SUMO 1.28.0 | Microscopic traffic simulation |
| TraCI | SUMO-Python interaction |
| NumPy | Numerical calculations |
| Pandas | Experimental data processing |
| Matplotlib | Result visualization |
| SciPy | Statistical analysis |
| PyYAML | Configuration management |

## Repository Structure

```text
v2v-collision-alert/
│
├── config/
│   └── default.yaml
│
├── scenarios/
│   ├── s3/
│   ├── s3b/
│   ├── s7/
│   └── smoke/
│
├── src/
│   ├── analyze_s3.py
│   ├── channels.py
│   ├── eval_lib.py
│   ├── evaluate_all.py
│   ├── evaluate_robustness.py
│   ├── evaluate_s3.py
│   ├── evaluate_s3b.py
│   ├── risk_engine.py
│   ├── run_demo.py
│   ├── run_s3.py
│   ├── run_s3b.py
│   └── run_scenarios.py
│
├── results/
│   ├── s3_seed42.csv
│   ├── s3_seed42.png
│   ├── s3b_seed42.csv
│   ├── s7_boxplots.png
│   ├── s7_summary.csv
│   ├── s7_sweep.csv
│   ├── s8_eebl_sweep.png
│   ├── s8_robustness.csv
│   └── s8_robustness.png
│
├── requirements.txt
├── .gitignore
├── LICENSE
└── README.md
```

Some generated intermediate files and raw multi-seed traces are excluded from version control because they can be regenerated.

## Installation

### Prerequisites

- Python 3
- SUMO 1.28.0 or a compatible installation
- SUMO command-line tools available through the system PATH
- Git

### 1. Clone the Repository

```bash
git clone https://github.com/d0ok/v2v-collision-alert.git
cd v2v-collision-alert
```

### 2. Create a Virtual Environment

**Windows PowerShell:**

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

### 3. Install Dependencies

```powershell
python -m pip install --upgrade pip
pip install -r requirements.txt
```

### 4. Verify SUMO Installation

```powershell
sumo --version
sumo-gui --version
```

If these commands are not recognized, configure the SUMO installation so its executable directory is available through the system PATH.

## Execution

Run commands from the repository root with the virtual environment activated.

### Run S3

```powershell
python .\src\run_s3.py
python .\src\analyze_s3.py
```

### Run S3b

```powershell
python .\src\run_s3b.py
```

### Run the Main Scenario Evaluation

```powershell
python .\src\run_scenarios.py
python .\src\evaluate_all.py
```

### Run Communication Robustness Evaluation

```powershell
python .\src\evaluate_robustness.py
```

### Launch the Graphical Demo

```powershell
python .\src\run_demo.py
```

The demo uses SUMO-GUI to visualize the configured traffic scenario.

For exact parameters and supported options, consult the scripts and `config/default.yaml`.

## Reproducibility

The project uses configurable simulation parameters and random seeds to support repeatable experiments.

The evaluation workflow separates traffic simulation from communication-channel replay.

Because the warning system does not modify vehicle driving behavior, simulation telemetry can be generated once and replayed through different channel configurations.

This enables multiple communication conditions to be evaluated without rerunning the traffic simulation for every delay, noise, or packet-loss configuration.

For reproducible comparisons:

1. Use the same scenario configuration.
2. Preserve the random-seed settings.
3. Use paired seeds for Channel A and Channel B.
4. Keep detection thresholds consistent when comparing channels.
5. Record the communication parameters used in each experiment.

## Limitations

- The system is evaluated entirely in a simulated traffic environment.
- V2V communication is modeled in software; no physical communication hardware is used.
- Local sensing is represented by a simplified sensor model.
- Communication behavior depends on the assumptions and parameters configured in the simulation.
- Results depend on the selected traffic scenarios, random seeds, and detection thresholds.
- Statistical significance does not automatically imply a practically meaningful improvement.
- The results do not establish real-world collision-prevention effectiveness.

## Future Improvements

Potential extensions include:

- Additional traffic scenarios and vehicle configurations.
- More detailed V2V communication-channel models.
- Further investigation of telemetry integrity and message validation.
- Evaluation under additional noise and communication conditions.
- Expanded visualization of vehicle states and warning events.
- Validation against more realistic traffic and communication models.

## License

This project is licensed under the **MIT License**. See the [LICENSE](LICENSE) file for the complete license text.

You are free to use, modify, and distribute this software under the terms of the license.

## Disclaimer

This project is developed for academic and experimental purposes.

It demonstrates and evaluates cooperative V2V collision-warning concepts through traffic simulation. It is not a certified automotive safety system and must not be used as a substitute for real vehicle safety mechanisms.