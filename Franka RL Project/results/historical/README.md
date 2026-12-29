# Historical results

Use [current](../current/) for the saved formal comparison.

- [December 26 backup](ddpg_3e6_20261226/) preserves the full previous set of 18 files, including the 0/30 DDPG comparison and its learning curves.

- [DDPG · December 27, 2026](ddpg_20261227_160003/) was imported from `DDPG_New_20261227_160003`. The [curriculum](ddpg_20261227_160003/ddpg_curriculum.csv) ends at stage 2. The [training log](ddpg_20261227_160003/ddpg_progress.csv) ends at 300,000 steps. Actor and critic rates were `1e-5` and `3e-4`.
- The local folder `ddpg_actor_1e5` holds an earlier resumed DDPG run and its own comparison files.
- The older TD3 folders use 16 observations. The current environment requires 24. Keep these models separate from current evaluation.
