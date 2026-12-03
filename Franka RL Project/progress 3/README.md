# Progress 3

- [Submission report](Progress_3_Franka_Panda_Submission.pdf)
- [Learning curves for all three stages](td3_learning_curves.png) and [MATLAB plotting function](plotProgress3TD3LearningCurves.m)
- [Frozen-policy results for the ten tuning cases](td3_tuning_cases.csv) and [MATLAB evaluation function](evaluateProgress3TD3.m)
- [Simulated Panda demo with the trained TD3 agent](runTD3RobotDemo.m)
- [Formal training evidence](evidence/training-run) with the curriculum, episode history and implementation test results
- [Training failure review](evidence/training-diagnostics/TD3_30000_STEP_REVIEW.md) and [calibration report](evidence/training-diagnostics/CALIBRATION_REPORT.md), with supporting logs and pilot results in the same folder

## Reproduce in MATLAB

From the `Franka RL Project` directory:

```matlab
addpath("progress 3")
plotProgress3TD3LearningCurves
evaluateProgress3TD3
runTD3RobotDemo(1)
```

The plotting function uses the packaged training CSVs. The evaluation function
uses the completed `td3_agent.mat` in `progress 3/local-run` or `results/current`
and writes the per-case CSV and local MATLAB traces. The `local-run` folder
holds machine-local copies of the model, checkpoint and evaluation traces and
is ignored by Git.

The robot demo runs one of the ten tuning cases with the frozen agent and
shows the Panda's start and finish poses, target position and tracking error.
