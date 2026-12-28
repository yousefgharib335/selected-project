function summary = calibrateDDPG(name, actorLearnRate, steps)
% Train a fresh DDPG pilot and evaluate its frozen policy on tuning cases.
arguments
    name (1,1) string {mustBeNonzeroLengthText}
    actorLearnRate (1,1) double {mustBeFinite, mustBePositive}
    steps (1,1) double {mustBeInteger, mustBePositive} = 12000
end
assert(~isempty(regexp(name, '^[A-Za-z0-9_-]+$', 'once')), ...
    "Use letters, numbers, underscores, or hyphens for the run name.");
cfg = ddpgTrainingConfig(teamConfig());
assert(actorLearnRate == cfg.actorLearnRate, "Franka:FixedDDPGRate", ...
    "DDPG actor rate is fixed at %.2g. Use this rate for calibration.", cfg.actorLearnRate);
cfg.budgetSteps = steps;
cfg.resultsDir = fullfile(cfg.projectRoot, "results", "diagnostics", "ddpg_" + name);
assert(~isfolder(cfg.resultsDir), "Calibration already exists: %s", cfg.resultsDir);
[agent, ~] = trainTrackingAgent("DDPG", cfg);
[~, summary] = validateCalibrationPolicy(agent, cfg, cfg.resultsDir);
end
