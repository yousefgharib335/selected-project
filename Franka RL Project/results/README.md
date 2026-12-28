# Results

| Location | What to use it for |
| --- | --- |
| [current](current/) | Saved 300,000-step TD3 and DDPG agents, checkpoints, training logs, validation and the [30-case comparison](current/comparison_summary.csv). |
| `current/ddpg_runs/<timestamp>/` | New independent DDPG runs. MATLAB creates each folder locally when training starts. |
| [validation](validation/) | Earlier test records, robot checks, code analysis and smoke tests. |
| [diagnostics](diagnostics/) | Pilot policies, frozen-policy checks and training diagnostics. See [calibration notes](../docs/CALIBRATION_REPORT.md). |
| [historical](historical/README.md) | Previous experiments kept separately from the comparison. |

New untracked files under `current` stay local. The local comparison plots are `learning_curves.png` and `learning_curves.fig`, with statistics in `learning_stability.csv`. See [Progress 4](../progress%204/README.md) for the exact run used in the comparison.
