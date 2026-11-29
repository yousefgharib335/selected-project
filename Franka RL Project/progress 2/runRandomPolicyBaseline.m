function [baseline, summary] = runRandomPolicyBaseline()
% Run the 30 Progress 2 random-policy cases and save their returns.
cfg = teamConfig();
output = fullfile(cfg.projectRoot, "docs", "progress-2", "evidence");
if ~isfolder(output), mkdir(output); end
originalRng = rng;
restoreRng = onCleanup(@() rng(originalRng)); %#ok<NASGU>
[env, model] = createTrackingEnvironment(cfg);

caseSeed = cfg.validationSeed + 1;
actionSeed = cfg.validationSeed + 2;
rng(caseSeed, "twister");
cases = repmat(struct("q", [], "targetStart", [], "targetVelocity", []), 30, 1);
for k = 1:numel(cases)
    reset(env);
    cases(k) = struct("q", model.q, "targetStart", model.targetStart, ...
        "targetVelocity", model.targetVelocity);
end
stream = RandStream("mt19937ar", "Seed", actionSeed);
randomPolicy = @(~, ~) cfg.maxIncrement * (2 * rand(stream, 7, 1) - 1);
rows = cell(numel(cases), 1);
for k = 1:numel(cases)
    metrics = runControllerEpisode(model, cases(k), randomPolicy);
    rows{k} = struct("Case", k, "TargetSpeedMps", norm(cases(k).targetVelocity), ...
        "Steps", metrics.Steps, "EpisodeReturn", metrics.EpisodeReward, ...
        "Success", metrics.Success, "Status", metrics.Status, ...
        "FinalWindowMaxErrorM", metrics.FinalWindowMaxError_M);
end
baseline = struct2table(vertcat(rows{:}));
writetable(baseline, fullfile(output, "random_policy_cases.csv"));
summary = table(height(baseline), nnz(baseline.Success), mean(baseline.Success), ...
    mean(baseline.EpisodeReturn), std(baseline.EpisodeReturn), ...
    min(baseline.EpisodeReturn), max(baseline.EpisodeReturn), ...
    cfg.validationSeed, caseSeed, actionSeed, VariableNames=["Cases","Successes", ...
    "SuccessRate","MeanReturn","StdReturn","MinReturn","MaxReturn","ResetSeed","CaseSeed","ActionSeed"]);
writetable(summary, fullfile(output, "random_policy_summary.csv"));
disp(summary);
end
