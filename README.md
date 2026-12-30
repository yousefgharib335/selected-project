# Franka Panda moving-target tracking

MCT464 · Selected Topics in Robotics and Artificial Intelligence · Fall 2026

## Find a submission

| Milestone | Report or working material |
| --- | --- |
| 1 · Robot setup and RL formulation | [Submission PDF](Franka%20RL%20Project/progress%201/Progress_1_Franka_Panda_Final_Progress2.pdf) |
| 2 · Environment and random baseline | [Submission PDF](Franka%20RL%20Project/progress%202/Progress_2_Franka_Panda_Submission.pdf) · [Validation and demo scripts](Franka%20RL%20Project/progress%202/) |
| 3 · TD3 training | [Submission PDF](Franka%20RL%20Project/progress%203/Progress_3_Franka_Panda.pdf) · [Demo, model and evidence](Franka%20RL%20Project/progress%203/README.md) |
| 4 · DDPG, TD3 and inverse kinematics | [Submission PDF](Franka%20RL%20Project/progress%204/Progress_4_Franka_Panda_Submission.pdf) · [Comparison and run notes](Franka%20RL%20Project/progress%204/README.md) |

[Course description](Franka%20RL%20Project/docs/course/RL%20Franka%20Panda%20Project%20Description.pdf) · [Milestone requirements](Franka%20RL%20Project/docs/course/Progress.pdf)

## Run the simulation

Open `Franka RL Project` in MATLAB R2026b with Robotics System Toolbox, Reinforcement Learning Toolbox and Deep Learning Toolbox. Run the following commands to display the robot.

```matlab
setupProject
main
```

Use `setupProject` to load the active paths. Adding every subfolder can put archived functions on the MATLAB path.

| Folder inside Franka RL Project | Purpose |
| --- | --- |
| [training](Franka%20RL%20Project/training/) | Start a new TD3 or DDPG run |
| [src](Franka%20RL%20Project/src/) | Environment, agents, controllers and shared training code |
| [scripts](Franka%20RL%20Project/scripts/) | Validation, pilots, evaluation and plotting |
| [robot](Franka%20RL%20Project/robot/) and [tests](Franka%20RL%20Project/tests/) | Forward kinematics and automated checks |
| [results](Franka%20RL%20Project/results/README.md) | Saved policies, evaluation tables, diagnostics and archived runs |
| [docs](Franka%20RL%20Project/docs/) | Course files, starter reference, calibration and supporting evidence |

Read the [MATLAB guide](Franka%20RL%20Project/README.md) before starting a full run. The separate [MATLAB 2022 package](https://github.com/yousefgharib335/ta-2022) is maintained independently.
