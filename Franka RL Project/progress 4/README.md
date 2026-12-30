# Progress 4 · Controller comparison

[Progress 4 submission report](Progress_4_Franka_Panda_Submission.pdf)

## Custom IK controller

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

The PDF and both tables below describe the original MATLAB solver. To reproduce
that version use commit `89790fc`. The current evaluator uses the custom solver.

### Independent check on 30 new cases

[teamConfig.m](../teamConfig.m) defines `cfg.holdoutSeed = 731482619`. We selected this seed after freezing the policies, before evaluating the new cases. The original run used the same value directly in the evaluator. The saved MAT files record the active seed in `evalSeed`. All three controllers used the same 30 new joint configurations, starting targets and velocities. The [MATLAB verification](../scripts/validateHoldoutComparison.m) reproduced all cases and checked the 90 traces. No new case matched a course case or either tuning sequence.

| Controller | Successes | Joint limits | Self-collisions | Mean error over final 5 s (mm) | Mean episode wall time (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| TD3 | 30/30 | 0 | 0 | 0.07663 | 4.53 |
| DDPG | 30/30 | 0 | 0 | 0.07407 | 6.43 |
| Inverse kinematics | 30/30 | 0 | 0 | 0.00001482 | 8.49 |

See pages 8–10 and 14–16 of the report. Timing was measured on a different CPU from the course run. The order of the controllers by elapsed time changed between machines.

[Summary](evidence/holdout_731482619/comparison_summary.csv) · [90 trials](evidence/holdout_731482619/comparison_cases.csv) · [Case inputs](evidence/holdout_731482619/evaluation_cases.mat) · [Traces and hardware](evidence/holdout_731482619/comparison.mat) · [Paired results](evidence/holdout_731482619/paired_cases.png)

From the MATLAB project folder, run `setupProject` and `validateHoldoutComparison` to verify the original saved evidence. For a fresh three-controller comparison with custom IK, use `evaluateComparison(teamConfig(), true)` for the holdout or `evaluateComparison` for the course cases. These write to `custom_ik` under each evidence directory and protect the original results. A completed custom holdout cannot be overwritten.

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
