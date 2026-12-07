# Adaptive PID MuJoCo Benchmark

Reproducible evaluation of fixed and bounded adaptive PID control for a three-degree-of-freedom robotic manipulator, with explicit control of payload uncertainty, external disturbances, actuator gearing, gravity compensation, and fixed-gain equivalence.

![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white) ![MuJoCo](https://img.shields.io/badge/MuJoCo-4.0.1-2374ab) ![Study](https://img.shields.io/badge/Simulations-1320-15803d) ![Research](https://img.shields.io/badge/Research-reproducible-555555)

> Repository status: the revised experiment, automated tests, complete simulation-level data, calibration runs, Kp-cap and heuristic-parameter sensitivity results, representative traces, and generated figures are available in `results_revision/`.

## Research question

When a manipulator experiences payload mismatch or external disturbances, does bounded PID gain adaptation improve tracking beyond (i) a conservative fixed PID and (ii) a fixed PID initialized with the terminal gains reached by the adaptive controller?

The benchmark uses paired seed-level comparisons. It distinguishes improvement over a conservative baseline from an improvement attributable specifically to online adaptation.

## Experimental design

- Robot: spatial 3-DoF yaw–pitch–pitch arm in MuJoCo.
- Simulation: 16 s per run, timestep 0.005 s (3,200 integration steps).
- Main factorial study: 5 controllers × 5 scenarios × 20 paired seeds = 500 runs.
- F2 calibration: 20 independent adaptive-payload runs using seeds 10000–10019.
- Kp-cap sensitivity: 4 upper bounds (1.5×, 2.0×, 2.5×, 3.0×) × 2 scenarios × 20 seeds = 160 runs.
- Heuristic-parameter sensitivity: 8 parameters × 2 alternative levels × 2 stress scenarios × 20 paired seeds = 640 runs. Each alternative is compared with the corresponding A1 run from the main factorial study.
- Total: 1,320 simulations and 4,224,000 integration steps.
- Actuation: joint torque limits [6, 6, 3] N·m; desired joint torque is converted to motor control units using gears [20, 20, 10].
- Nominal end-effector mass: 0.10 kg; uncertain-payload condition: 0.40 kg. The controller's gravity model remains calibrated to 0.10 kg.
- Primary metric: joint-space RMSE over all three joints and all 3,200 time steps.
- Uncertainty: 95% paired bootstrap confidence intervals over 20 independent seed-level comparisons (10,000 resamples).

### Integral limits

The original single integral-state clamp of ±0.35 rad·s was insufficient to counter the additional gravitational moment caused by the 0.30 kg payload increase. The revised per-joint limits are:

`[0.35, 3.2373, 2.7748] rad·s`

The J2 and J3 limits are derived from the MuJoCo gravity-bias difference at the horizontal configuration, divided by the corresponding Ki, with a 10% margin. The resulting payload-induced torque differences are approximately 1.7658 N·m and 0.8829 N·m.

### Adaptive-rule parameter sensitivity

The adaptation rule is explicitly parameterized so that its heuristic design choices can be tested independently. The one-factor-at-a-time sweep changes each parameter to a lower and a higher value while holding the remaining settings at their baseline values. Each alternative is evaluated in the payload-mismatch and combined-stress scenarios with the same 20 seeds as the main A1 runs, allowing paired seed-level comparisons.

Parameter provenance: the baseline values are engineering heuristics established in the benchmark's initial controller implementation, not values derived from a Lyapunov design, a cited adaptive-control law, parameter identification, or optimization against the evaluation seeds. The 0.015 rad threshold is an operational error deadband; the 0.012 Kp coefficient gives a bounded proportional update (at most 3.6% per event because the normalized error factor is clipped at 3); the 5% criterion avoids updates when the error is already declining materially; eight sign reversals in 100 samples is a heuristic oscillation flag; and the 1.5% Kd increment is a small damping adjustment. The 2.5× Kp and 2× Kd caps constrain gain growth. The lower and higher sensitivity levels bracket these defaults for local screening; they are not claimed to be optimal.

| Parameter | Baseline | Lower | Higher |
| --- | ---: | ---: | ---: |
| Error threshold (rad) | 0.015 | 0.012 | 0.018 |
| Kp update coefficient | 0.012 | 0.009 | 0.015 |
| Minimum error decline criterion | 5% | 3% | 7% |
| Error zero-crossing threshold | 8 | 6 | 10 |
| Kd update increment | 1.5% | 1.0% | 2.0% |
| Kd upper-bound multiplier | 2.0× | 1.5× | 2.5× |
| Adaptation interval (steps) | 50 | 25 | 100 |
| Error-window length (steps) | 50 | 25 | 100 |

The existing Kp upper-bound sweep remains separate (1.5×, 2.0×, 2.5×, and 3.0×). Raw outputs are stored in sensitivity_heuristics.csv and the paired bootstrap summary in sensitivity_heuristics_summary.csv. This is a one-factor-at-a-time screening analysis; it does not estimate interactions among heuristic parameters or establish a globally optimal setting.

Observed paired effects relative to the default A1 configuration (positive values indicate lower RMSE):

- The adaptation interval was the most influential temporal setting. Reducing it to 25 steps improved RMSE by 5.16% (95% CI 5.05–5.27%) under payload mismatch and 7.02% (6.76–7.27%) in the combined scenario. Increasing it to 100 steps worsened RMSE by 13.40% (13.21–13.60%) and 14.55% (14.15–14.94%), respectively.
- Increasing the error-window length to 100 samples worsened RMSE by 12.00% under payload mismatch and 10.30% in the combined scenario. A 25-sample window had a small effect: 0.11% improvement under payload mismatch (its CI includes zero) and 1.64% in the combined scenario.
- Reducing the Kp update coefficient to 0.009 worsened RMSE by 4.79% and 5.26%; increasing it to 0.015 improved RMSE by 0.85% and 2.40%.
- A 3% minimum-decline criterion worsened RMSE by 7.47% and 6.15%, whereas 7% improved it by 0.40% and 1.96%. The error threshold had smaller effects (approximately +0.35/+0.51% at 0.012 rad and −0.98/−0.98% at 0.018 rad).
- Changes to the zero-crossing threshold, Kd increment, and Kd cap produced negligible RMSE changes in these two scenarios. No torque saturation occurred in the heuristic-parameter sensitivity runs.

These results show that performance depends strongly on the temporal update settings and proportional-gain increment. They do not establish a universally optimal setting because the sweep is one-factor-at-a-time and limited to two stress scenarios.

### Controllers

| ID | Controller | Gravity compensation | PID gains |
| --- | --- | --- | --- |
| F0 | Fixed PID | None | Initial gains |
| F1 | Fixed PID | Nominal model | Initial gains |
| A0 | Adaptive PID | None | Bounded updates |
| A1 | Adaptive PID | Nominal model | Bounded updates |
| F2 | Fixed PID | Nominal model | Median terminal gains of A1 |

F2 uses Kp = [12, 35, 20], Ki = [0.60, 0.60, 0.35], and Kd = [2.0, 2.3, 1.2]. These values are the component-wise medians of A1 terminal gains from 20 independent payload-calibration runs. F2 then keeps these gains fixed in the evaluation scenarios (seeds 0–19).

### Evaluation scenarios

| Scenario | Reference speed | End-effector mass | External torque pulses | Sensor noise |
| --- | ---: | ---: | :---: | :---: |
| Nominal | 1.0× | 0.10 kg | No | No |
| Fast | 2.5× | 0.10 kg | No | No |
| Payload mismatch | 1.0× | 0.40 kg | No | No |
| Disturbances | 1.0× | 0.10 kg | Yes | No |
| Combined stress | 2.5× | 0.40 kg | Yes | Yes |

The disturbance experiment applies torque pulses (−1.4 N·m on joint 2 during 5–7 s and +0.75 N·m on joint 3 during 9–11 s), with controlled seed-level variation up to ±9%. The combined scenario also includes position noise (standard deviation 0.003 rad) and velocity noise (standard deviation 0.03 rad/s).

## Measured results

The values below come from the revised MuJoCo 4.0.1 experiment in `results_revision/`.

| Scenario | F1 RMSE (rad) | A1 RMSE (rad) | F2 RMSE (rad) | A1 improvement vs F1 |
| --- | ---: | ---: | ---: | ---: |
| Nominal | 0.00742 | 0.00742 | 0.00562 | 0.00% |
| Fast | 0.00757 | 0.00757 | 0.00574 | 0.00% |
| Payload mismatch | 0.07026 | 0.04712 | 0.03498 | 32.94% |
| Disturbances | 0.02722 | 0.02475 | 0.01229 | 9.09% |
| Combined stress | 0.07424 | 0.04983 | 0.03649 | 32.88% |

F2 reduced RMSE relative to F1 by 24.18% (nominal), 24.08% (fast), 50.22% (payload mismatch), 54.86% (disturbances), and 50.85% (combined stress). F2 also achieved lower RMSE than A1 in all five scenarios.

The revised results therefore show that A1 improves over the conservative F1 baseline under persistent error, but the improvement is not uniquely attributable to online adaptation: a fixed controller using A1's terminal gains performs better. The fixed high-gain baseline incurs a small saturation fraction (1.22% under payload mismatch and 1.26% under combined stress); F1 and A1 have 0% saturation in those scenarios. No run exceeded 99% of a joint range.

### Kp-cap sensitivity

| Scenario | 1.5× Kp | 2.0× Kp | 2.5× Kp | 3.0× Kp |
| --- | ---: | ---: | ---: | ---: |
| Payload mismatch | 0.05550 | 0.04962 | 0.04712 | 0.04612 |
| Combined stress | 0.05811 | 0.05203 | 0.04983 | 0.04932 |

Values are mean joint RMSE in radians. The monotonic decrease shows that the upper Kp bound materially affects the reported performance; the original 2.5× value is a heuristic design bound, not a theoretically optimal value.

## Figures

### Joint-space tracking accuracy

![Joint RMSE by controller and scenario](results_revision/figures/joint_rmse_comparison.png)

### Paired adaptive improvement over F1

![Paired adaptive improvement and 95% confidence intervals](results_revision/figures/improvement_ci.png)

### Representative combined-stress trajectory

![Three-joint tracking in the combined scenario](results_revision/figures/tracking_combined.png)

### Kp-cap sensitivity

![Kp-cap sensitivity in payload and combined scenarios](results_revision/figures/kp_cap_sensitivity.png)

### Control effort

![Torque RMS by controller and scenario](results_revision/figures/effort_comparison.png)

All generated figures and time-series traces are available in `results_revision/figures/` and `results_revision/trace_*.csv`.

## Reproducibility

Clone the repository and reproduce the revised study:

```bash
git clone https://github.com/vitor-souza-ime/adaptive-pid-mujoco-benchmark.git
cd adaptive-pid-mujoco-benchmark
python -m pip install -r requirements.txt
python -m pytest tests -q
python study.py --seeds 20 --duration 16 --calibration-seeds 20 --sensitivity-seeds 20 --output results_revision
```

The MuJoCo dependency is pinned to 4.0.1. The script writes raw trials, calibration data, paired bootstrap comparisons, supplementary metrics, sensitivity outputs, traces, figures, and a configuration record.
After a successful run on the revision branch, GitHub Actions publishes the complete results_revision/ dataset to that branch so the manuscript tables can be traced to the committed CSV outputs.

### Repository layout

```text
adaptive-pid-mujoco-benchmark/
├── README.md
├── model.py
├── study.py
├── requirements.txt
├── tests/
│   └── test_study.py
├── results/                 # Original 400-run dataset; historical baseline
└── results_revision/        # Revised 1,320-run experiment; current manuscript data
    ├── config.json
    ├── trials.csv
    ├── calibration_runs.csv
    ├── paired_bootstrap.csv
    ├── supplementary_metrics.csv
    ├── sensitivity_kp_cap.csv
    ├── sensitivity_summary.csv
    ├── sensitivity_heuristics.csv
    ├── sensitivity_heuristics_summary.csv
    ├── trace_*.csv
    └── figures/
```

The original `results/` folder is retained for provenance and should not be confused with the revised results used in the current manuscript.

## Control implementation and model correction

- Initial gains for F0, F1, A0, and A1: Kp = [12, 14, 8], Ki = [0.60, 0.60, 0.35], Kd = [2.0, 2.3, 1.2].
- The adaptive rule uses consecutive 50-step error-RMSE windows and bounded gain updates. Its thresholds and increments are engineering heuristics, not a formal stability law.
- Motor input and actual joint torque are distinct quantities: **motor control = desired joint torque / actuator gear**.
- The original `pidmujoco` repository is a public software demonstration, not a journal article. Its controller assigned values called `torques` directly to `data.ctrl` despite actuator gears [20, 20, 10], so the resulting joint torques were scaled by those gear ratios. Its hand-coded gravity terms were also simplified and did not fully represent the downstream center-of-mass moments. Consequently, torque values and tracking indicators generated by that original script are affected by these implementation inconsistencies and must not be treated as validated quantitative evidence. None of those outputs is reused as a quantitative result in the revised study.
- The revised implementation converts desired joint torques into motor-control units and computes nominal gravity compensation from MuJoCo's `qfrc_bias`.

## Validation and limitations

Automated checks cover the payload-derived integral limits, forward kinematics against MuJoCo, motor-gear/joint-torque conversion, fixed-equivalent-gain behavior, Kp/Kd bounds, configurable adaptation thresholds and windows, and deterministic paired execution.

This is a simulation-only empirical study. The adaptation rule is heuristic; the experiments do not prove Lyapunov stability, real-world robustness, or superiority over advanced adaptive controllers that were not implemented as comparators. The one-factor-at-a-time sensitivity sweep quantifies local effects of the selected heuristic parameters over the tested ranges; parameter interactions and uncertainty in model structure remain outside this design. Confidence intervals reflect between-seed variation (initial conditions, sensor noise, and pulse-amplitude variation), not uncertainty in controller parameters or model structure.

## Research context and attribution

- Original robot experiment: [vitor-souza-ime/pidmujoco](https://github.com/vitor-souza-ime/pidmujoco), source commit `055319e251a11f1042b974f8a897a6300fa2ed1d`.
- Current revised benchmark: [vitor-souza-ime/adaptive-pid-mujoco-benchmark](https://github.com/vitor-souza-ime/adaptive-pid-mujoco-benchmark).
- Todorov, Erez & Tassa (2012). *MuJoCo: A physics engine for model-based control*. [DOI](https://doi.org/10.1109/IROS.2012.6386109).
- Lee et al. (2020). *An Adaptive PID Control for Robot Manipulators Under Substantial Payload Variations*. [DOI](https://doi.org/10.1109/ACCESS.2020.3014348).
- Qiao et al. (2022). *Adaptive PID control of robotic manipulators without equality/inequality constraints on control gains*. [DOI](https://doi.org/10.1002/rnc.5849).

### Related manuscript

*Comparative Evaluation of Fixed and Adaptive PID Control in a Robot Manipulator Under Payload Mismatch and Disturbances* — manuscript prepared for journal submission; **not yet published**.

---

Maintained by [Vitor Amadeu Souza](https://github.com/vitor-souza-ime).
