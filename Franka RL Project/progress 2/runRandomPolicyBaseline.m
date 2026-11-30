function [baseline, summary] = runRandomPolicyBaseline(showPlot, options)
% Run all 30 cases, save the results, and display the graph and case 1 poses.
% Use DemoOnly=true to test the first seeded case and show its robot poses.
arguments
    showPlot (1,1) logical = true
    options.DemoOnly (1,1) logical = false
end

cfg = teamConfig();
csvFolder = fileparts(mfilename("fullpath"));
output = fullfile(cfg.projectRoot, "docs", "progress-2", "evidence");
originalRng = rng;
restoreRng = onCleanup(@() rng(originalRng)); %#ok<NASGU>
[env, model] = createTrackingEnvironment(cfg);

caseSeed = cfg.validationSeed + 1;
actionSeed = cfg.validationSeed + 2;
rng(caseSeed, "twister");
numCases = 30;
if options.DemoOnly
    numCases = 1;
end
cases = repmat(struct("q", [], "targetStart", [], "targetVelocity", []), numCases, 1);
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
    if showPlot && k == 1
        firstCase = struct("initial", cases(k), "finalQ", model.q, ...
            "finalTarget", model.targetPosition, "metrics", metrics);
    end
    rows{k} = struct("Case", k, "TargetSpeedMps", norm(cases(k).targetVelocity), ...
        "Steps", metrics.Steps, "EpisodeReturn", metrics.EpisodeReward, ...
        "Success", metrics.Success, "Status", metrics.Status, ...
        "FinalWindowMaxErrorM", metrics.FinalWindowMaxError_M);
end
baseline = struct2table(vertcat(rows{:}));
summary = table(height(baseline), nnz(baseline.Success), mean(baseline.Success), ...
    mean(baseline.EpisodeReturn), std(baseline.EpisodeReturn), ...
    min(baseline.EpisodeReturn), max(baseline.EpisodeReturn), ...
    cfg.validationSeed, caseSeed, actionSeed, VariableNames=["Cases","Successes", ...
    "SuccessRate","MeanReturn","StdReturn","MinReturn","MaxReturn","ResetSeed","CaseSeed","ActionSeed"]);
if options.DemoOnly
    disp(baseline);
    if showPlot
        showDemoPoses(model, firstCase, cfg.posTol);
    end
    return;
end

if ~isfolder(output), mkdir(output); end
writetable(baseline, fullfile(csvFolder, "random_policy_cases.csv"));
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
    showDemoPoses(model, firstCase, cfg.posTol);
else
    close(fig);
end
end

function showDemoPoses(model, firstCase, tolerance)
metrics = firstCase.metrics;
fig = figure("Name", "Random policy on the Panda", "Color", "white", ...
    "Visible", "off", "Position", [100 100 1120 540]);
ink = [0.09 0.17 0.23];
annotation(fig, "textbox", [0.05 0.88 0.90 0.09], ...
    String=sprintf("Random policy | Case 1 | %d steps | Return %.2f", ...
    metrics.Steps, metrics.EpisodeReward), HorizontalAlignment="center", ...
    EdgeColor="none", Color=ink, FontSize=15, FontWeight="bold");
startAxes = axes(fig, Position=[0.06 0.18 0.40 0.63]);
finishAxes = axes(fig, Position=[0.54 0.18 0.40 0.63]);
showPose(startAxes, model, firstCase.initial.q, firstCase.initial.targetStart, "Start");
showPose(finishAxes, model, firstCase.finalQ, firstCase.finalTarget, "Finish");
outcome = strrep(metrics.Status, "-", " ");
if metrics.FinalWindowComplete
    outcome = sprintf("Final 5 s max error: %.2f cm | Tolerance: %.0f cm", ...
        100 * metrics.FinalWindowMaxError_M, 100 * tolerance);
end
annotation(fig, "textbox", [0.05 0.03 0.90 0.06], ...
    String=sprintf("Success: %d | %s", metrics.Success, outcome), ...
    HorizontalAlignment="center", EdgeColor="none", Color=ink);
fig.Visible = "on";
drawnow;
end

function showPose(ax, model, q, target, label)
show(model.Robot, q, Parent=ax, Frames="off");
hold(ax, "on");
hand = tform2trvec(getTransform(model.Robot, q, model.EndEffectorName));
ink = [0.09 0.17 0.23];
plot3(ax, [hand(1), target(1)], [hand(2), target(2)], [hand(3), target(3)], ...
    "--", Color=ink, LineWidth=1.4, HandleVisibility="off");
handMarker = plot3(ax, hand(1), hand(2), hand(3), "o", MarkerSize=9, ...
    MarkerFaceColor=[0.12 0.49 0.85], MarkerEdgeColor=ink);
targetMarker = plot3(ax, target(1), target(2), target(3), "o", MarkerSize=6, ...
    MarkerFaceColor=[0.83 0.23 0.17], MarkerEdgeColor=ink);
title(ax, sprintf("%s | Hand-to-target error %.2f cm", ...
    label, 100 * norm(hand(:) - target(:))), Color=ink);
legend(ax, [handMarker, targetMarker], ["Panda hand", "Target"], ...
    Location="southoutside", Orientation="horizontal", Color="white", TextColor=ink);
axis(ax, "equal");
xlim(ax, [-0.25 0.8]);
ylim(ax, [-0.55 0.55]);
zlim(ax, [0 0.9]);
view(ax, 135, 25);
set(ax, Color="white", XColor=ink, YColor=ink, ZColor=ink, SortMethod="childorder");
grid(ax, "on");
end
