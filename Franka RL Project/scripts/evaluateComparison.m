function [caseTable, summaryTable] = evaluateComparison(cfg, useHoldout)
% Run only after training/tuning is frozen. Never use these cases for tuning.
if nargin == 0 || isempty(cfg), cfg = teamConfig(); end
if nargin < 2, useHoldout = false; end
models = cell(1, 2);
for k = 1:2
    names = ["td3", "ddpg"];
    path = fullfile(cfg.resultsDir, names(k) + "_agent.mat");
    assert(isfile(path), "Train both algorithms before final evaluation: %s", path);
    models{k} = load(path);
    trainingHistoryForRun(models{k}, cfg, names(k));
    fields = ["dt", "maxSteps", "maxIncrement", "box", "posTol", ...
        "maxTargetSpeed", "trainSeed", "evalSeed", "budgetSteps", ...
        "trackingRewardScale", "progressRewardWeight", "discountFactor", ...
        "failurePenalty", "rewardVersion", "networkVersion", "relativePositionNormalization"];
    for field = fields
        assert(isfield(models{k}.cfg, field) && isequal(models{k}.cfg.(field), cfg.(field)), ...
            "Saved training configuration differs: %s", field);
    end
end
% Validate both agents against their original configuration before switching cases.
if useHoldout
    original = load(fullfile(cfg.resultsDir, "evaluation_cases.mat"), "cases");
    seed = cfg.holdoutSeed;
    validateattributes(seed, {'numeric'}, {'scalar','integer','>=',0,'<=',2^32-1});
    assert(~ismember(seed,[cfg.trainSeed cfg.validationSeed cfg.evalSeed]), ...
        "Holdout seed must differ from training, tuning and course seeds.");
    assert(cfg.numEvalCases == 30 && numel(original.cases) == 30);
    cfg.evalSeed = seed;
    cfg.resultsDir = fullfile(cfg.projectRoot, "progress 4", "evidence", "holdout_" + string(seed));
    if ~isfolder(cfg.resultsDir), mkdir(cfg.resultsDir); end
end
% Keep the published baseline and its case files intact. Reuse the exact
% inputs, writing fresh controller comparisons under a separate directory.
outputDir = cfg.resultsDir;
if useHoldout || string(outputDir) == string(fullfile(cfg.projectRoot, "results", "current")) ...
        || isfile(fullfile(outputDir, "comparison.mat"))
    outputDir = fullfile(outputDir, "planned_ik");
    if ~isfolder(outputDir), mkdir(outputDir); end
end
if useHoldout
    assert(~isfile(fullfile(outputDir,"comparison.mat")), ...
        "Planned IK holdout already recorded. Use a separate copy to reproduce it.");
end
[~, model] = createTrackingEnvironment(cfg);
caseFile = fullfile(cfg.resultsDir, "evaluation_cases.mat");
if isfile(caseFile)
    saved = load(caseFile, "cases", "caseConfig");
    % A transferred run may have different absolute paths on this computer.
    saved.caseConfig.projectRoot = cfg.projectRoot;
    saved.caseConfig.resultsDir = cfg.resultsDir;
    % Older case files store only the active seed in evalSeed. Always
    % compare that seed, even when the new metadata field is absent.
    if ~useHoldout || ~isfield(saved.caseConfig, "holdoutSeed")
        saved.caseConfig.holdoutSeed = cfg.holdoutSeed;
    end
    assert(isequaln(saved.caseConfig, cfg), "Evaluation case configuration differs.");
    cases = saved.cases;
else
    previousRng = rng;
    restore = onCleanup(@() rng(previousRng));
    rng(cfg.evalSeed, "twister");
    cases = repmat(struct("q", [], "targetStart", [], "targetVelocity", []), cfg.numEvalCases, 1);
    for k = 1:cfg.numEvalCases
        reset(model);
        cases(k) = struct("q", model.q, "targetStart", model.targetStart, ...
            "targetVelocity", model.targetVelocity);
    end
    caseConfig = cfg;
    save(caseFile, "cases", "caseConfig");
    clear restore;
end
if useHoldout
    assert(numel(cases) == 30);
    for k = 1:numel(cases)
        other = [original.cases(:); reshape(cases(1:k-1),[],1)];
        assert(~any(arrayfun(@(c) isequaln(c,cases(k)),other)), "Duplicate case.");
    end
    fprintf("Verified 30 distinct holdout cases, seed %d. No overlap with original cases.\n",seed);
end
rows = cell(3 * cfg.numEvalCases, 1);
traces = cell(3, cfg.numEvalCases);
controllers = ["TD3", "DDPG", "IK"];
for controllerIndex = 1:3
    if controllerIndex <= 2
        frozen = getActor(models{controllerIndex}.agent);
        policy = @(obs, ~) actorAction(frozen, obs);
        trainingSeconds = models{controllerIndex}.trainingWallSeconds;
    else
        trainingSeconds = 0;
    end
    for caseIndex = 1:cfg.numEvalCases
        if controllerIndex == 3
            [row, traces{controllerIndex, caseIndex}] = runPlannedIK(model, cases(caseIndex));
        else
            [row, traces{controllerIndex, caseIndex}] = ...
                runControllerEpisode(model, cases(caseIndex), policy);
            row.PlanningSeconds = 0;
            row.ExecutionSeconds = row.WallSeconds;
        end
        row.Controller = controllers(controllerIndex);
        row.Case = caseIndex;
        row.TrainingWallSeconds = trainingSeconds;
        row.ReachedFullCurriculum = controllerIndex == 3;
        if controllerIndex <= 2
            row.ReachedFullCurriculum = models{controllerIndex}.reachedFullTask;
        end
        rows{(controllerIndex - 1) * cfg.numEvalCases + caseIndex} = row;
        if useHoldout
            fprintf("%s case %d of %d complete (%.2f s)\n",row.Controller,caseIndex,cfg.numEvalCases,row.WallSeconds);
        end
    end
end
caseTable = struct2table(vertcat(rows{:}));
summaryRows = cell(3, 1);
numericFields = ["PlanningSeconds", "ExecutionSeconds", "Steps", "SimulatedSeconds", "WallSeconds", "EpisodeReward", ...
    "FinalWindowMeanError_M", "FinalWindowMaxError_M", "FinalPositionError_M", ...
    "MeanTrackingError_M", "MaxTrackingError_M", "MeanJointIncrement_Rad", ...
    "MaxJointIncrement_Rad", "SumSquaredActionDifferences"];
for index = 1:numel(controllers)
    name = controllers(index);
    subset = caseTable(caseTable.Controller == name, :);
    row = struct("Controller", name, "NumCases", height(subset), ...
        "SuccessRate", mean(subset.Success), ...
        "PlanningFailures", sum(subset.Status == "no-feasible-plan"), ...
        "JointLimitViolations", sum(subset.JointLimitViolation), ...
        "CollisionViolations", sum(subset.CollisionViolation), ...
        "CompleteFinalWindows", sum(subset.FinalWindowComplete), ...
        "TrainingWallSeconds", subset.TrainingWallSeconds(1));
    for field = numericFields
        row.("Mean_"+field) = mean(subset.(field), "omitnan");
        row.("Std_"+field) = std(subset.(field), "omitnan");
        row.("ValidCount_"+field) = sum(isfinite(subset.(field)));
    end
    summaryRows{index} = row;
end
summaryTable = struct2table(vertcat(summaryRows{:}));
% Rank the RL agents by success, then completed-window error. IK is kept beside both.
ranking = summaryTable(1:2, :);
ranking = sortrows(ranking, ["SuccessRate", "Mean_FinalWindowMeanError_M"], ["descend", "ascend"]);
betterRL = ranking.Controller(1);
hardware = hardwareInfo();
ikMethod = "Full-horizon quintic motion planning with Panda differential IK, damped least squares, lambda=0.001";
writetable(caseTable, fullfile(outputDir, "comparison_cases.csv"));
writetable(summaryTable, fullfile(outputDir, "comparison_summary.csv"));
save(fullfile(outputDir, "comparison.mat"), "caseTable", "summaryTable", ...
    "traces", "cases", "cfg", "hardware", "betterRL", "ikMethod");
fprintf("Comparison saved in %s\n", outputDir);
disp(summaryTable(:, ["Controller", "SuccessRate", "Mean_FinalWindowMeanError_M", ...
    "JointLimitViolations", "CollisionViolations"]));
fprintf("Better RL agent by success then tracking accuracy: %s\n", betterRL);
end

function action = actorAction(actor, obs)
result = getAction(actor, {obs});
action = result{1}(:);
end
