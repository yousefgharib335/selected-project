# Progress 4 · Controller comparison

[Progress 4 submission report](Progress_4_Franka_Panda_Submission.pdf)

The [published comparison](../results/current/comparison_summary.csv) uses 30 shared moving-target cases with seed 918273645. Each controller completed 400 steps in every case. The [per-case results](../results/current/comparison_cases.csv) include the constraint checks and final-window errors.

| Controller | Successes | Joint limits | Self-collisions | Mean error over final 5 s (mm) |
| --- | ---: | ---: | ---: | ---: |
| TD3 | 30/30 | 0 | 0 | 0.07569 |
| DDPG | 30/30 | 0 | 0 | 0.07410 |
| Inverse kinematics | 30/30 | 0 | 0 | 0.00001658 |

## DDPG run

The [final agent](../results/current/ddpg_agent.mat) comes from `resume5200_20261229_082628_370`. Training resumed at 5,200 steps. The [full log](../results/current/ddpg_progress.csv) covers 752 episodes and 300,000 steps including the 294,800-step resumed segment. The actor and critic rates were `3e-6` and `1e-4`. [Stage 3](../results/current/ddpg_curriculum.csv) started at step 90,345.

The [tuning scores](evidence/ddpg_tuning.csv) use ten separate cases. The [best checkpoint](evidence/ddpg_best.mat) matches the [final checkpoint](../results/current/ddpg_checkpoint.mat). The [checkpoint history](evidence/checkpoints/) includes 59 saved models and 30 tuning tables. The [learning curves](evidence/learning_curves.png) and [stability statistics](evidence/learning_stability.csv) cover both complete training histories.

The [December 26 backup](../results/historical/ddpg_3e6_20261226/) contains the previous 0/30 comparison. The [December 27 run](../results/historical/ddpg_20261227_160003/) ended at stage 2. The local archived draft describes an earlier experiment.
