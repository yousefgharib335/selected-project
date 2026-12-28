function [agent, trainingStats, runDir] = trainDDPG(actorLearnRate)
% Fresh full-budget run. Keep previous runs and published comparisons intact.
cfg = ddpgTrainingConfig(teamConfig());
if nargin > 0
    validateattributes(actorLearnRate, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
    assert(actorLearnRate == cfg.actorLearnRate, "Franka:FixedDDPGRate", ...
        "DDPG actor rate is fixed at %.2g. Run trainDDPG() without arguments.", cfg.actorLearnRate);
end
runDir = fullfile(cfg.resultsDir, "ddpg_runs", string(datetime("now",Format="yyyyMMdd_HHmmss_SSS")));
assert(~isfolder(runDir), "Run folder already exists.");
cfg.resultsDir = runDir;
fprintf("DDPG output: %s\nActor %.2g, critic %.2g\n", runDir, cfg.actorLearnRate, cfg.criticLearnRate);
validateProject(cfg);
[agent, trainingStats] = trainTrackingAgent("DDPG", cfg);
end
