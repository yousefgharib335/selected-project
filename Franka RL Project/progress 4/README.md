# Progress 4 · Controller comparison

[Progress 4 submission report](Progress_4_Franka_Panda_Submission.pdf)

[MATLAB R2022 demo repository](https://github.com/yousefgharib335/ta-2022) ·
See Appendix H (printed page 21) for the three demo commands and compatibility
notes. The TA demos use ten tuning cases, separate from the 30-case comparison.

## Side-by-side replay

Appendix G (printed page 20) shows the three controllers at 10 seconds in case 15.
Click Figure 6 in the PDF to open the complete recording on GitHub.

[Watch case 15 (MP4)](Franka_comparison_case_15.mp4) or open the
[MATLAB demo](../scripts/showThreeRobots.m). From the Franka RL Project folder:

```matlab
setupProject
showThreeRobots(15)             % view the same case for all three controllers
showThreeRobots(15,true)        % also record all 400 frames
showThreeRobots(15,true,false)  % record with the window hidden
```

Choose any saved case from 1 to 30. Case 15 has the fastest target (9.74 mm/s).
The red ring marks the target, the dotted line shows its remaining path and the
numbers show the distance from each hand to the target. The three panels share
one simulation clock. The function reconstructs the joint poses from the saved
applied actions and checks all hand positions against the recorded errors.
It reads the planned IK comparison MAT file without running training or evaluation.
Live playback can skip samples on slower computers. Recording includes every
sample at 20 fps and writes a 20-second MP4 here. A new timestamped filename
preserves an existing recording. Rendering can take longer than playback.

## Planned IK comparison

The [three-controller evaluator](../scripts/evaluateComparison.m) runs the two
frozen actors without planning. For IK, [runPlannedIK](../src/runPlannedIK.m)
first plans all 400 increments, then executes them through the common simulator.
Each controller receives the same saved starting pose, target and velocity.
Seed 731482619 was held out during RL training and tuning. The cases were already
known when the planner was written. The updated report covers this replay on
pages 8–11 and in Appendices A–C. Page 5 explains the planner and the IK solver.

| Controller | Success | Mean error, 20 s (mm) | Mean error, last 5 s (mm) | Action variation (10⁻³ rad²) | Mean total time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| TD3 | 30/30 | 0.09205 | 0.07663 | 0.47223 | 5.91 |
| DDPG | 30/30 | 0.11250 | 0.07407 | 0.80741 | 6.58 |
| Planned IK | 30/30 | 0.12782 | 0.00007577 | 0.04364 | 9.17 |

All 90 simulations completed 400 steps with no joint-limit violations or self-collisions.
All 30 plans were feasible. Planned IK had the least variation in joint commands and
the lowest final-window error. TD3 had the lowest error over the entire episode,
which includes the approach. IK took 4.14 s to plan and 5.04 s to execute on average
(individually rounded). Timing is specific to this MATLAB R2026b run on an Intel i5-1240P.

![Tracking, command variation and runtime](evidence/holdout_731482619/planned_ik/controller_comparison.png)

[Summary](evidence/holdout_731482619/planned_ik/comparison_summary.csv) · [All trials](evidence/holdout_731482619/planned_ik/comparison_cases.csv) · [Plans, traces and hardware](evidence/holdout_731482619/planned_ik/comparison.mat)

In MATLAB, run `setupProject` then `validateHoldoutComparison(false,true)` to
check the recorded commands, errors, timing and case inputs. Use
`runMotionPlanner(1)` to replay one case with plots. To repeat all three
controllers in a separate project copy, move only the `planned_ik` output
directory out of that copy and run `evaluateComparison(teamConfig(),true)`.
The evaluator protects completed planned holdout results from overwriting.

The CSV label `IK` in this directory means planned IK. `WallSeconds` adds
`PlanningSeconds` and `ExecutionSeconds`. Both RL policies have zero planning
time. An infeasible plan counts as a failed case with zero motion.

## Reactive IK controller

After `setupProject`, run `results = evaluateCustomIK();` to replay the 60 stored
cases with the [custom controller](../src/ikController.m). The two sets were already
known when this controller was written. [Per-case measurements](evidence/custom_ik_cases.csv)
are separate from the original comparisons. Distances in the CSV are in metres.

| Replayed seed | Successes | Joint limits | Self-collisions | Mean error over final 5 s (mm) |
| --- | ---: | ---: | ---: | ---: |
| 731482619 | 30/30 | 0 | 0 | 0.00007577 |
| 918273645 | 30/30 | 0 | 0 | 0.00007630 |

Each case ran for 400 steps. These values describe simulated position error.
Timing from this separate replay should not be compared directly with earlier runs.

The [kinematics function](../src/pandaHandKinematics.m) builds the seven joint frames
from the Panda geometry. Each column of the position Jacobian is the joint axis
crossed with the vector from the joint origin to the hand. At each step we predict
the next target, compute the position error e, and solve
`(J*J' + lambda^2*eye(3))*y = e` with lambda = 0.001. We scale the update `J'*y`
uniformly if needed and clip each joint to ±0.01 rad. The simulation still uses
MATLAB's robot model for independent position measurement and collision checks.

## Original report and built-in solver results

Both tables below describe the original MATLAB solver. The earlier PDF is available
at commit `89790fc`. The current evaluator uses planned IK.

### Independent check on 30 new cases

[teamConfig.m](../teamConfig.m) defines `cfg.holdoutSeed = 731482619`. We selected this seed after freezing the policies, before evaluating the new cases. The original run used the same value directly in the evaluator. The saved MAT files record the active seed in `evalSeed`. All three controllers used the same 30 new joint configurations, starting targets and velocities. The [MATLAB verification](../scripts/validateHoldoutComparison.m) reproduced all cases and checked the 90 traces. No new case matched a course case or either tuning sequence.

| Controller | Successes | Joint limits | Self-collisions | Mean error over final 5 s (mm) | Mean episode wall time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| TD3 | 30/30 | 0 | 0 | 0.07663 | 4.53 |
| DDPG | 30/30 | 0 | 0 | 0.07407 | 6.43 |
| Inverse kinematics | 30/30 | 0 | 0 | 0.00001482 | 8.49 |

This archived run used a different CPU from the course run. The main report now uses the planned IK replay on the same 30 case inputs.

[Summary](evidence/holdout_731482619/comparison_summary.csv) · [90 trials](evidence/holdout_731482619/comparison_cases.csv) · [Case inputs](evidence/holdout_731482619/evaluation_cases.mat) · [Traces and hardware](evidence/holdout_731482619/comparison.mat) · [Paired results](evidence/holdout_731482619/paired_cases.png)

From the MATLAB project folder, run `setupProject` and `validateHoldoutComparison` to verify the original saved evidence.

## Original course cases

Earlier results were known before a DDPG learning-rate change. These cases provide the original comparison and are reported separately from the new check.

The [published comparison](../results/current/comparison_summary.csv) uses 30 shared moving-target cases with `cfg.evalSeed = 918273645` from the same configuration file. Each controller completed 400 steps in every case. The [per-case results](../results/current/comparison_cases.csv) include the constraint checks and final-window errors.

| Controller | Successes | Joint limits | Self-collisions | Mean error over final 5 s (mm) |
| --- | ---: | ---: | ---: | ---: |
| TD3 | 30/30 | 0 | 0 | 0.07569 |
| DDPG | 30/30 | 0 | 0 | 0.07410 |
| Inverse kinematics | 30/30 | 0 | 0 | 0.00001658 |

## DDPG run

The [final agent](../results/current/ddpg_agent.mat) comes from `resume5200_20261229_082628_370`. Training resumed at 5,200 steps. The [full log](../results/current/ddpg_progress.csv) covers 752 episodes and 300,000 steps including the 294,800-step resumed segment. The actor and critic rates were `3e-6` and `1e-4`. [Stage 3](../results/current/ddpg_curriculum.csv) started at step 90,345.

The [tuning scores](evidence/ddpg_tuning.csv) use ten separate cases. The [best checkpoint](evidence/ddpg_best.mat) matches the [final checkpoint](../results/current/ddpg_checkpoint.mat). The [checkpoint history](evidence/checkpoints/) includes 59 saved models and 30 tuning tables. The [learning curves](evidence/learning_curves.png) and [stability statistics](evidence/learning_stability.csv) cover both complete training histories.

The [December 26 backup](../results/historical/ddpg_3e6_20261226/) contains the previous 0/30 comparison. The [December 27 run](../results/historical/ddpg_20261227_160003/) ended at stage 2. The local archived draft describes an earlier experiment.
