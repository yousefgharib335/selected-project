function cfg = ddpgTrainingConfig(cfg)
% Production DDPG settings only. Keep TD3 and calibration experiments independent.
cfg.actorLearnRate = 3e-6;
cfg.criticLearnRate = 1e-4;
cfg.tuningIntervalSteps = 10000;
cfg.tuningCases = 10;
end
