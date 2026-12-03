function [cfg, model, policy, cases] = prepareProgress3TD3(outputDir)
% Load the frozen actor and generate the ten reproducible tuning cases.
addpath(fileparts(outputDir));
setupProject();
cfg = teamConfig();
localRun = fullfile(outputDir, "local-run");
agentFile = fullfile(localRun, "td3_agent.mat");
if ~isfile(agentFile)
    agentFile = fullfile(cfg.resultsDir, "td3_agent.mat");
end
assert(isfile(agentFile), "Place the completed TD3 agent in %s or %s.", localRun, cfg.resultsDir);
saved = load(agentFile, "agent", "algorithm", "cfg", "actualEnvironmentSteps", ...
    "actualAgentSteps", "reachedFullTask");
assert(saved.algorithm == "TD3" && saved.actualEnvironmentSteps == cfg.budgetSteps && ...
    saved.actualAgentSteps == cfg.budgetSteps && saved.reachedFullTask, ...
    "Expected the completed full-curriculum TD3 agent.");
fields = ["dt", "maxSteps", "finalWindowSteps", "maxIncrement", "box", "posTol", ...
    "maxTargetSpeed", "trainSeed", "validationSeed", "rewardVersion", ...
    "networkVersion", "relativePositionNormalization"];
for field = fields
    assert(isequal(saved.cfg.(field), cfg.(field)), ...
        "Saved agent configuration differs for %s.", field);
end

oldRng = rng;
restoreRng = onCleanup(@() rng(oldRng));
[~, model] = createTrackingEnvironment(cfg);
actor = getActor(saved.agent);
policy = @(observation, ~) actorAction(actor, observation);
numCases = 10;
cases = repmat(struct("q", [], "targetStart", [], "targetVelocity", []), numCases, 1);
rng(cfg.validationSeed, "twister");
for k = 1:numCases
    reset(model);
    cases(k) = struct("q", model.q, "targetStart", model.targetStart, ...
        "targetVelocity", model.targetVelocity);
end
end

function action = actorAction(actor, observation)
result = getAction(actor, {observation});
action = result{1}(:);
end
