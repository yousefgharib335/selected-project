# Progress 4 · Controller comparison

The final report is pending. The table summarizes the [saved 30-case comparison](../results/current/comparison_summary.csv). The [case records](../results/current/comparison_cases.csv) include every failure.

| Controller | Successes | Joint-limit violations | Self-collisions |
| --- | ---: | ---: | ---: |
| TD3 | 30/30 | 0 | 0 |
| DDPG | 0/30 | 30 | 0 |
| Inverse kinematics | 30/30 | 0 | 0 |

## Which run produced these numbers?

- [Current DDPG training log](../results/current/ddpg_progress.csv) records 1,011 episodes and 300,000 steps. This agent reached stage 3. The comparison above uses this agent.
- [December 27 DDPG run](../results/historical/ddpg_20261227_160003/) records 1,235 episodes and 300,000 steps. It stopped at stage 2 with the older learning rates. Its folder contains no 30-case evaluation.
- The local folder `archive/resumed-ddpg` contains a draft, plot, session transcript and source snapshots for an earlier resumed run. Use the active [comparison script](../scripts/evaluateComparison.m) and [IK controller](../src/ikController.m) for new work.

## Next run

Follow the [training guide](../README.md#retrain-ddpg-on-another-laptop). Check for actor rate `3e-6` and critic rate `1e-4`. Keep the full timestamped run directory, including tuning scores and checkpoints. Use the tuning cases for model selection and keep the 30 comparison cases separate.
