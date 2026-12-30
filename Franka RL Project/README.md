# Franka Panda moving-target tracking

Needs MATLAB R2026b, Robotics System Toolbox, Reinforcement Learning Toolbox and
Deep Learning Toolbox. From this folder:

```matlab
setupProject
main                 % visualisation and home/start forward kinematics
validateProject      % tests and saved validation evidence
trainTD3             % validate, then train ONLY TD3 for 300,000 steps
trainDDPG            % validate, then train ONLY DDPG for 300,000 steps
plotLearningCurves   % run after BOTH agents exist; reward curves and stability CSV
evaluateComparison   % frozen TD3, frozen DDPG and planned IK on the 30 course cases
runMotionPlanner(1)  % plan, replay and plot one stored moving-target case
```

## Motion planning demo

Run from this folder with MATLAB. Select any saved case from 1 to 30.

```matlab
setupProject
[metrics, plan, trace] = runMotionPlanner(1);
disp(metrics)
figure
plot(plan.time, plan.q(:,1:7))  % optional joint angles in radians
```

[runMotionPlanner](scripts/runMotionPlanner.m) reads the saved case from seed
731482619. Pass `false` as the second argument to suppress its figure.
The [planner](src/planPandaMotion.m) computes the full path before playback.
It blends the starting hand position into the known moving target with a
quintic polynomial over 8, 16, 32 or 64 steps. Each reference is converted to
joint increments with the same damped IK calculation as the reactive controller.
If the direct approaches fail, the planner tries positive and negative joint
velocity preferences to change posture while following the hand reference.

The first feasible candidate must respect joint angles, step bounds, final-window
accuracy and the simulator's self-collision checks at all sampled poses. If the
search fails, playback does not start. The finite search can miss feasible paths.
Checks cover discrete simulation poses only. The model has no external obstacles.
The planner assumes a known constant velocity and stops on joint-state drift.

`plan.q` contains 401 configurations including the starting pose. `plan.actions`
contains 400 rows of seven increments. `metrics.PlanningSeconds` measures the
search and `metrics.ExecutionSeconds` measures simulation playback. Their sum
is `metrics.WallSeconds`. The demo and full comparison both call
[`runPlannedIK`](src/runPlannedIK.m). Only the full comparison writes files.

## Retrain DDPG on another laptop

Open the Franka RL Project folder in MATLAB R2026b and run:

```matlab
setupProject
[agent, stats, runDir] = trainDDPG();
```

DDPG uses fixed actor and critic learning rates of `3e-6` and `1e-4`.
The shared trainer and agent builder apply these even when passed `teamConfig()`
directly. An explicit conflicting actor rate in `trainDDPG` or `calibrateDDPG`
stops the call. TD3 keeps its own settings.

Check for `DDPG verified: actor 3e-06, critic 0.0001` followed by the intended
output folder before leaving the laptop. MATLAB may format the numbers differently.
The validation tests also run a short DDPG example in a temporary folder.
If the full run lacks this message, check `which trainDDPG -all`,
`which trainTrackingAgent -all` and `which makeAgent -all` for outdated copies.

Each call starts from scratch and prints its output directory under
`results/current/ddpg_runs/<timestamp>`. Keep this entire folder when transferring
the run. The published agents and previous runs stay in place.

- `ddpg_progress.csv` records every training episode. The budget is 300,000 training steps.
- `checkpoints/` keeps snapshots at episode boundaries crossing each 5,000-step mark.
- `ddpg_tuning.csv` logs 10 fixed full-task cases every 10,000 steps with exploration
  off and seed 6029. This adds runtime. Tuning steps do not count toward training.
- `ddpg_best.mat` holds the snapshot with most successes, then fewest violations,
  then lowest mean final-window error among completed cases. Exact ties keep the
  earlier snapshot. Check the CSV since even the best may have zero successes.
- `ddpg_agent.mat` is the completed full-budget model. Use it for the formal comparison.

The default comparison and plots read the original results directory. To compare
the new run after tuning is finished, use the returned runDir and the existing TD3:

```matlab
cfg = teamConfig();
copyfile(fullfile(cfg.resultsDir,"td3_agent.mat"), runDir);
cfg.resultsDir = runDir;
plotLearningCurves(cfg)
evaluateComparison(cfg)
```

The [Progress 4 notes](progress%204/README.md) identify the saved comparison and archived runs. Existing final agents are protected. Archive the existing TD3 run before starting another full TD3 run.
See the [results index](results/README.md) for the saved validation, pilots and earlier runs.

The [Progress 2 submission report](progress%202/Progress_2_Franka_Panda_Submission.pdf) includes the
reset and constraint checks, action-sequence plots and random-policy baseline.
The random policy completed all 30 episodes without joint-limit or self-collision
violations (100% completion). None stayed within 2 cm on every sample of the
final five seconds (0% tracking success).
To regenerate all Progress 2 evidence CSVs, run `setupProject`,
`runEnvironmentValidation`, and `runRandomPolicyBaseline(false)` in that order.
Run `runEnvironmentValidation` after `setupProject` to check 20 resets, action
clipping, and termination on joint-limit and self-collision violations on their own.
Run `runHandConstructedSequences` after `setupProject` to display the reward and
termination plots for the hold, self-collision, and joint-limit checks in MATLAB.
Run `runRandomPolicyBaseline` after `setupProject` to run the 30 random-policy
cases. It saves `random_policy_cases.csv` and `random_policy_summary.csv` in
`progress 2` beside the MATLAB script. It displays the results graph and the
Panda's start and finish poses for case 1. The graph is also saved as
`docs/progress-2/evidence/random_policy_baseline.png`.
For a quick robot demo, run `runRandomPolicyBaseline(true, DemoOnly=true)`.
It tests case 1 and shows the Panda's starting and ending poses with hand and target markers.
Run `python docs/progress-2/build_report.py` with Matplotlib and ReportLab installed
to rebuild the plots and PDF from those CSVs.

The v3 setup has passed learning pilots, all three TD3 curriculum stages, and fresh
maximum-speed validation for both methods. See `docs/CALIBRATION_REPORT.md` for
settings, rejected experiments, evidence and limits. Pilot models remain under
`results/diagnostics`; full runs start fresh and save separately to `results/current`.

`trainTD3` and `trainDDPG` are independent: run either first, and run the other
later. Each saves its own agent and curriculum CSV. Both use the shared settings
in `teamConfig.m`. `trainComparison` remains an optional command to train both
sequentially and then plot them. Single-agent commands return `[agent, trainingStats]`
when outputs are requested and do not require the other agent to exist.

## Settings and formulation

`teamConfig.m` copies the starter/PDF settings: dt=0.05 s, 400 steps (20 s),
seven joint increments bounded by 0.01 rad, workspace x=[0.30,0.65], y=[-0.30,0.30],
z=[0.15,0.60] m, 2 cm position tolerance, target speed <=0.01 m/s. Targets follow a
straight line at constant velocity. Success requires all 400 valid steps, no constraint
violation, and every tracking error in the final 100 steps (five seconds) <=2 cm.
Orientation/dwell requirements do not apply to moving-target tracking. Measurements
use `panda_hand`. Both fingers stay at 0.04 m; simulation is kinematic.

Figure 1 displays the collision-free starter ready pose; Figure 2 displays a
validated sampled task start. Both are checked for collision and joint limits
before display. The imported model's default home pose self-collides, so its
forward-kinematics results and colliding pairs are printed only in the Command
Window for the required home-FK reference. It is not displayed or used as a reset.

The 24 observations are joint angles (7), target position (3), target velocity (3),
target-minus-hand position (3), previous joint increment (7), and remaining episode
fraction (1). Previous action makes the smoothness reward observable; remaining time
represents the finite horizon. Historical 16-input agents are incompatible.

Reward version `bounded-progress-short-horizon-v3`: let `c=(50*error)/(1+50*error)`.
Reward is `-c - 0.01*sum(((action-previousAction)/0.01).^2)` plus
`20*(previousCost-0.95*c)` and a 0.01 penalty near a joint limit (within 0.1 rad).
A joint-limit or self-collision violation yields -250 and terminates as a failure.
Tracking cost stays below 1 and normalized action-change cost is at most 0.28.
At discount 0.95, a conservative bound on the magnitude of the entire future valid
cost is 45.8, below the 250 failure penalty. This removes the earlier incentive to
terminate rather than accumulate unbounded negative tracking rewards. The smooth
bounded tracking cost remains monotonic in error. Both methods use this same reward.
Unsafe proposals are rejected and recorded applied increments are zero. Clipping
enforces the increment bound; it does not solve the task for the RL agent.

Reset samples collision-free poses near the starter ready pose, targets offset 1-2 cm,
and path endpoints inside the workspace. Convexity of the box keeps the whole straight
segment inside it. This validates a local region but does not prove every path has
a feasible joint trajectory; failures must be retained. Collision exclusions cover
connected/overlapping model meshes; other body pairs are checked at every step.
`createTrackingEnvironment` uses `rlFunctionEnv`, passing the task-state object and
diagnostics through `LoggedSignals` in its step/reset callbacks.

## Methods and progressive training

Both methods use training seed 2029, identical task/reward, two 128-unit ReLU hidden
layers per actor/critic, and exactly 300,000 cumulative steps including failed steps.
Validation uses seed 6029. In [teamConfig.m](teamConfig.m), `cfg.evalSeed` (918273645)
selects the original course cases and `cfg.holdoutSeed` (731482619) selects the
independent cases generated after the controllers were frozen.
No IK or planning runs in either RL learning loop.

TD3 and DDPG are off-policy deterministic actor-critic methods for continuous actions.
Both fit bootstrapped critic targets from replay and update their actors using
deterministic policy gradients through the critic. DDPG has one critic and updates
the actor at every update. TD3 uses twin critics, the minimum target Q, target-policy
smoothing, actor updates every 10 critic updates and target updates every two updates.
Both learn every environment step with one mini-batch per update after 3000 warm-up
steps, using batch size 256. TD3 uses actor/critic rates 1e-5 and 3e-4.
DDPG enforces 3e-6 and 1e-4 via ddpgTrainingConfig. Both use
gradient clipping at 1. Both explore with Gaussian
noise: standard deviation 0.001 rad, floor 0.0002 rad, decay 1e-5. TD3 target noise is
0.001 rad clipped to +/-0.002 rad. These algorithmic differences permit investigating
overestimation and learning stability; any observed advantage needs completed runs.

Training uses one computational thread to match the calibration execution mode;
the previous MATLAB thread limit is restored when the training function exits.
The active count is recorded with the hardware metadata. The discount factor 0.95
was selected on calibration cases to learn near-term tracking corrections without
the large critic estimation lag observed with the earlier 0.99 configuration.
All starter-fixed simulation values and the formal 300,000-step budget are unchanged.

Network version `tolerance-scaled-zero-outputs-v3` scales observations using fixed physical
ranges in both actors and critics. Critics also divide joint actions by 0.01 so tiny
radian inputs are not overwhelmed by larger observation values. Relative position is
scaled by the 2 cm task tolerance. Actor and critic output weights and biases start
at zero, preventing a randomly initialized policy from applying a
persistent large joint drift before learning. Hidden layers remain randomly initialized,
with two 128-unit ReLU layers; no controller or IK is embedded in the actor.

Training progress now prints `steps current/300000 (percent)`, followed by episode
number, episode length out of 400, curriculum stage, reward, mean error, termination
reason and success. The old `Episode: n/300000` output is disabled. A supported custom
stop callback reports progress and stops on the same exact step budget. Per-episode
diagnostics are saved to `td3_progress.csv` or `ddpg_progress.csv`. Improved total
reward from shorter failed episodes must not be presented as improved tracking.

One rolling `<algorithm>_checkpoint.mat` is saved about every 5,000 steps, at
episode boundaries, separately from the completed `<algorithm>_agent.mat`.
Checkpoints retain the policy, configuration, step count, RNG state and curriculum
history for diagnosis; they are not completed-budget models for final evaluation.
The final budget check reads the last cumulative step count from MATLAB's
per-episode statistics history. A multi-episode save/load test covers this path.

Curriculum stages: stationary targets, <=0.003 m/s, then <=0.01 m/s. Promotion requires
at least 30,000 and 60,000 stage steps respectively, and >=80% successes in the last
20 training episodes. Promotion occurs on reset. Per-method logs record stage, speed,
start step, seed and promotion success rate; other settings stay fixed. Stage durations
can differ because stability is measured independently. A run never reaching the full
task is flagged as a curriculum/training failure. Budget-truncated episodes never
count as successes. Training time, hardware, curriculum and episode statistics are saved.

## Evaluation and reporting

By default, `evaluateComparison` uses the 30 course cases. The call
`evaluateComparison(teamConfig(), true)` selects the 30 holdout cases in a separate
folder. Use `validateHoldoutComparison(false,true)` to verify the planned IK comparison.
The no-argument validator still checks the original report.
See [Progress 4](progress%204/README.md) for replication instructions. Both evaluations
use frozen actors without exploration or learning, and IK on the same cases.
Only the [IK branch](src/runPlannedIK.m) calls the [motion planner](src/planPandaMotion.m).
It computes damped least-squares updates
using our [Panda forward kinematics and position Jacobian](src/pandaHandKinematics.m).
Orientation is unrestricted. Joint increments are capped at 0.01 rad and all controllers
use the same constraint checks and episode scoring. The Progress 4 PDF reports planned
IK on seed 731482619 and keeps the historical course run with the built-in solver
in Section 7 and Appendices D–F. New comparisons
go in the respective `planned_ik` subfolders for the two standard case sets.
Use `evaluateCustomIK()` for the separate reactive IK baseline without planning.

Every trial, including failures, stays in the per-case table and success denominator.
Partial final windows cannot count as success. Unavailable final-window errors are NaN;
summaries give valid sample counts rather than treating missing values as zero.
Whole-episode errors cover valid observed steps, whose count is retained. Results include
final position, mean/max tracking and final-window errors, joint/collision violations,
mean/max absolute increment, and sum of squared successive action differences (including
the first change from zero). Simulated duration is attempted steps*0.05 s, separately
from training and episode wall-clock times. Summaries retain means, sample standard
deviations and valid counts. Full traces, hardware, seeds, and statistics are saved.
Both RL methods and IK remain in the output; the better RL method is ranked by success,
then final-window error for the requested RL-versus-IK comparison.

Retain learning curves and discuss their variability, failures, accuracy, smoothness,
constraints and timing in the final report. One seed-matched run per method does not
establish across-seed robustness. Never use final cases for tuning. Historical agents
and results in `results/historical` are provenance only and cannot be pooled with new runs.
See `docs/REQUIREMENTS.md` for traceability and outstanding empirical work.
