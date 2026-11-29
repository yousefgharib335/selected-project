function [baseline, summary] = runRandomPolicyBaseline(showPlot)
% Run the 30 Progress 2 random-policy cases and save CSVs and a graph.
arguments
    showPlot (1,1) logical = true
end

cfg = teamConfig();
csvFolder = fileparts(mfilename("fullpath"));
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
writetable(baseline, fullfile(csvFolder, "random_policy_cases.csv"));
summary = table(height(baseline), nnz(baseline.Success), mean(baseline.Success), ...
    mean(baseline.EpisodeReturn), std(baseline.EpisodeReturn), ...
    min(baseline.EpisodeReturn), max(baseline.EpisodeReturn), ...
    cfg.validationSeed, caseSeed, actionSeed, VariableNames=["Cases","Successes", ...
    "SuccessRate","MeanReturn","StdReturn","MinReturn","MaxReturn","ResetSeed","CaseSeed","ActionSeed"]);
writetable(summary, fullfile(csvFolder, "random_policy_summary.csv"));
disp(summary);

fig = figure("Name", "Progress 2 random-policy baseline", "Color", "white", ...
    "Visible", "off", "Position", [100 100 960 620]);
layout = tiledlayout(fig, 2, 1, TileSpacing="compact", Padding="compact");
ink = [0.09 0.17 0.23];
title(layout, sprintf("Random-policy baseline: %d of %d cases succeeded", ...
    summary.Successes, summary.Cases), Color=ink);

returnAxes = nexttile(layout);
bar(returnAxes, baseline.Case, baseline.EpisodeReturn, ...
    FaceColor=[0.09 0.42 0.44], EdgeColor="none");
yline(returnAxes, summary.MeanReturn, "--", sprintf("Mean %.2f", summary.MeanReturn), ...
    Color=[0.67 0.27 0.22], LabelHorizontalAlignment="left");
ylabel(returnAxes, "Episode return", Color=ink);
grid(returnAxes, "on");

errorAxes = nexttile(layout);
plot(errorAxes, baseline.Case, 100 * baseline.FinalWindowMaxErrorM, "o-", ...
    Color=[0.09 0.42 0.44], MarkerFaceColor=[0.09 0.42 0.44]);
yline(errorAxes, 100 * cfg.posTol, "--", sprintf("%.0f cm tolerance", 100 * cfg.posTol), ...
    Color=[0.67 0.27 0.22], LabelHorizontalAlignment="left");
ylabel(errorAxes, "Final-window max error (cm)", Color=ink);
xlabel(errorAxes, "Case", Color=ink);
grid(errorAxes, "on");
if any(isnan(baseline.FinalWindowMaxErrorM))
    subtitle(errorAxes, "Cases without a complete final window have no error marker.", Color=ink);
end
set([returnAxes errorAxes], "Color", "white", "XColor", ink, "YColor", ink, ...
    "GridColor", [0.5 0.58 0.62], "GridAlpha", 0.25);
linkaxes([returnAxes errorAxes], "x");
xlim(errorAxes, [0.5 height(baseline) + 0.5]);
xticks(returnAxes, []);
xticks(errorAxes, [1 5:5:height(baseline)]);
exportgraphics(fig, fullfile(output, "random_policy_baseline.png"), Resolution=180);
if showPlot
    fig.Visible = "on";
else
    close(fig);
end
end
