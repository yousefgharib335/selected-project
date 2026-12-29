# Results

| Location | What to use it for |
| --- | --- |
| [current](current/) | Saved 300,000-step TD3 and DDPG agents, checkpoints, training logs, validation and the [30-case comparison](current/comparison_summary.csv). |
| `current/ddpg_runs/<timestamp>/` | New independent DDPG runs. MATLAB creates each folder locally when training starts. |
| [validation](validation/) | Earlier test records, robot checks, code analysis and smoke tests. |
| [diagnostics](diagnostics/) | Pilot policies, frozen-policy checks and training diagnostics. See [calibration notes](../docs/CALIBRATION_REPORT.md). |
| [historical](historical/README.md) | Previous experiments kept separately from the comparison. |

New untracked outputs in `current` stay local. The [Progress 4 evidence](../progress%204/evidence/) publishes the additional checkpoints, tuning records and learning curves. See the [run notes](../progress%204/README.md) for the full comparison.
