function cfg = ddpgTrainingConfig(cfg)
% Always replace shared or stale rates, including for pilots and direct calls.
cfg.actorLearnRate = 3e-6;
cfg.criticLearnRate = 1e-4;
if ~isfield(cfg, "tuningIntervalSteps"), cfg.tuningIntervalSteps = 10000; end
if ~isfield(cfg, "tuningCases"), cfg.tuningCases = 10; end
end
