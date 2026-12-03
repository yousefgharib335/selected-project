function caseTable = evaluateProgress3TD3()
% Score the completed TD3 actor on ten seeded cases at the full task setting.
outputDir = fileparts(mfilename("fullpath"));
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
numCases = 10;
cases = repmat(struct("q", [], "targetStart", [], "targetVelocity", []), numCases, 1);
rng(cfg.validationSeed, "twister");
for k = 1:numCases
    reset(model);
    cases(k) = struct("q", model.q, "targetStart", model.targetStart, ...
        "targetVelocity", model.targetVelocity);
end

rows = cell(numCases, 1);
traces = cell(numCases, 1);
for k = 1:numCases
    [row, traces{k}] = runControllerEpisode(model, cases(k), @(obs, ~) actorAction(actor, obs));
    row.Case = k;
    row.TuningSeed = cfg.validationSeed;
    row.TargetSpeed_Mps = norm(cases(k).targetVelocity);
    rows{k} = row;
end
caseTable = movevars(struct2table(vertcat(rows{:})), ...
    ["Case", "TuningSeed", "TargetSpeed_Mps"], "Before", "Status");
writetable(caseTable, fullfile(outputDir, "td3_tuning_cases.csv"));
if ~isfolder(localRun), mkdir(localRun); end
save(fullfile(localRun, "td3_progress3_evaluation.mat"), "cases", "caseTable", "traces", "cfg");
fprintf("TD3 tuning cases: %d/%d successes, %d joint-limit and %d collision violations.\n", ...
    sum(caseTable.Success), numCases, sum(caseTable.JointLimitViolation), ...
    sum(caseTable.CollisionViolation));
end

function action = actorAction(actor, observation)
result = getAction(actor, {observation});
action = result{1}(:);
end
