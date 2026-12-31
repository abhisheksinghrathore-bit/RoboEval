# RoboEval

A reproducible Python benchmark for evaluating AI-authored pick-and-place controllers. A simulated SCARA arm must lift a 40 mm cube, carry it over a barrier and release it within 12 mm of a target. Each controller sees the same seeded scenes and noise sequence.

![Two controller traces for seed zero](results/reduced/pair-0.gif)

**Stress seed 0.** The direct controller misses the cube and strikes the barrier with the empty gripper. The reference completes the task. Orange marks the cube, coral the barrier and green the target. The replay draws recorded joint and object states at 24 samples per simulated second. Fingers are schematic.

## Run locally

Python 3.12, no dependencies for the default benchmark or tests. Run from the repository root.

```sh
python -m unittest -v
python roboeval.py --trials 100
python ablation.py
python -m pip install -r requirements.txt
python visuals.py --seed 0
python visuals.py --seed 27
```

The trial count applies per controller per condition. Use `--out experiment` for a separate run. The visualizer reads the default results directory. The optional Docker workflow is `docker build -t roboeval .` then `docker run --rm roboeval`. It prints the report. Mount a writable directory at /app/results to retain CSVs.

## Results and interpretation

![Outcomes in the reduced simulator](results/reduced/outcomes.png)

All three policies passed 100/100 nominal runs. Results below use the same 100 randomized scenes per policy. Times are simulated cycle times for successful runs.

| Policy | Pass | Barrier hits | Mean tracking RMSE | Cycle |
|---|---:|---:|---:|---:|
| Direct | 16 | 59 | 35.68 mm | 4.27 s |
| Clearance | 49 | 0 | 29.28 mm | 4.57 s |
| Reference | 98 | 0 | 19.24 mm | 4.82 s |

The reference trades 0.55 seconds per successful cycle for higher reliability compared with direct. Multiple settings differ, so this comparison alone cannot identify the effect of a single change.

**Controlled experiment.** Keeping the reference trajectory, jaw force and servo gains fixed, changing the position estimate from one sample to the mean of nine raised passes from 56 to 98. It recovered 43 failures but lost one success. On seed 27 the averaged estimate led to a 13.954 mm final error. On seed 59 the reference failed to lift. The simulator charges no time for extra readings and assumes independent noise. Repeat with correlated noise and observation latency before relying on this strategy.

[Trial data](results/reduced/trials.csv) · [Failure review](results/reduced/report.md) · [Paired experiment](results/reduced/ablation.csv)

## Model and scoring

- Two rotary links (320 and 290 mm) and a vertical slide use closed-form inverse kinematics, one elbow branch and a fixed tool orientation. Cartesian segments use quintic time scaling. Joint tracking uses a critically damped second-order servo integrated at 240 Hz. The controller follows eight phases without grasp recovery.
- Nominal trials vary sensor noise only (1 mm standard deviation). Stress trials uniformly vary starting x from 290–430 mm, y from −230 to −140 mm, mass from 70–250 g, friction coefficient from 0.18–0.80, barrier height from 25–150 mm and XY Gaussian noise standard deviation from 2–18 mm. Barrier height is known.
- The reduced model checks closure at 200 ms with XYZ tolerances of 15, 10 and 6 mm. It holds a fixed relative offset while twice the per-finger force times friction supports the vertical load including acceleration. On loss of grip the cube falls vertically under gravity. Barrier checks use conservative tool and cube envelopes. The arm links are above the wall.
- A lift requires cube center height ≥65 mm during lift. A drop means falling below 40 mm after lift during lift or carry. Primary failure priority is barrier contact, missed lift, drop, then final 3D center error above 12 mm. A collision ends the trial even if grasping already failed. Inspect the separate lift flag. Final distance for aborted trials is measured at termination.
- Tracking RMSE measures Euclidean tool deviation from the commanded trajectory over executed steps. Early termination changes the comparison window. Final error in the report includes only passes and off-target placements. CSV units are SI except columns ending in _mm. Bandwidth is in inverse seconds.

## Evaluate another solution

Add a function in [policies.py](policies.py) and register it in POLICIES. It receives nine noisy XY readings and the wall height, and returns the measurement count, transport height, per-jaw force, servo bandwidth and carry duration. Select the sample count before inspecting readings for a fair sensing comparison. Use trusted code only. The plotted summary is designed for three controllers.

These are AI-authored, hand-specified parameter policies using a common trajectory generator. There is no trained policy, live model call or claim of measuring a model leaderboard.

## Experimental PyBullet adapter

In a separate Python 3.11 Linux environment, run:

```sh
python -m pip install numpy==1.26.4 pybullet==3.2.7
python -m unittest test_roboeval.Tests.test_contact
python roboeval.py --engine bullet --trials 5
```

The optional adapter drives a two-finger gripper along the simulated tool path and uses rigid-body contacts for the cube, fingers, floor and wall. It does not simulate full arm dynamics. Verify the nominal contact test before interpreting results. PyBullet was unavailable during the recorded run. No published numbers here use that adapter. Docker and hosted CI have not been run.

## Limits and hardware validation plan

The reduced model omits torque limits, rotation, lateral slip, camera calibration, compliance and joint coupling. It can overestimate grasp success. The scores apply only to these synthetic cases. For a future sim-to-real study, first measure pose bias, observation latency and gripper force on hardware. Calibrate on separate scenes, freeze the model, and compare held-out paired outcomes and placement errors across simulation and hardware. No physical robot trials or sim-to-real transfer are claimed.
