# Trained TD3 policy for MATLAB R2022

`td3_policy_r2022.mat` contains the frozen actor from the completed
300,000-step TD3 run. It is a MATLAB Version 7 MAT-file containing numeric
weights, observation scaling, and reference inputs and outputs. It can be used
for inference. The original TD3 training checkpoint is a separate artifact.

## Run the Panda demo

Open the parent `Franka RL Project` folder in MATLAB and run:

```matlab
addpath('mohanna')
runTD3Demo2022(1)
```

Use case numbers 1 through 10. The simulated Panda demo uses the parent
project and requires Robotics System Toolbox and Reinforcement Learning
Toolbox. For the actor alone, load the MAT-file and call
`td3Action2022(data.policy, observation)` in base MATLAB with a 24-by-1
observation in the project's original order and units. The output is a
7-by-1 vector of joint increments in radians.

The export script requires a release that can load the original trained
agent. On MATLAB R2026b, the portable actor matched 128 reference inputs
within 3e-9 rad and passed all ten tuning cases. MATLAB R2022a and R2022b
were not installed on the verification machine.
The demo uses a legacy collision-checking path on releases before R2023b,
where explicit skipped body pairs cannot be passed to `checkCollision`.
