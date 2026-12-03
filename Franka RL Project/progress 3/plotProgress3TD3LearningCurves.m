function outputFile = plotProgress3TD3LearningCurves(outputFile)
% Plot TD3 return, tracking error, and success for each curriculum stage.
folder = fileparts(mfilename("fullpath"));
if nargin == 0
    outputFile = fullfile(folder, "td3_learning_curves.png");
end
runFolder = fullfile(fileparts(folder), "results", "current");
progressFile = fullfile(runFolder, "td3_progress.csv");
curriculumFile = fullfile(runFolder, "td3_curriculum.csv");
assert(isfile(progressFile) && isfile(curriculumFile), ...
    "Place td3_progress.csv and td3_curriculum.csv in %s.", runFolder);
progress = readtable(progressFile);
curriculum = readtable(curriculumFile);
assert(isequal(curriculum.stage, (1:3).'), "Expected three TD3 curriculum stages.");

stageNames = ["Stationary", "Slow tracking", "Full-speed tracking"];
metricLabels = ["Episode return", "Mean error (mm)", "Success (%)"];
stageColors = [0.09 0.41 0.51; 0.30 0.33 0.55; 0.60 0.38 0.18];
fig = figure("Theme", "light", "Color", "white", "Visible", "off", ...
    "Position", [100 100 1100 770]);
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig, 3, 3, "TileSpacing", "compact", "Padding", "compact");

for stage = 1:3
    episodes = progress(progress.CurriculumStage == stage, :);
    assert(~isempty(episodes), "The training log has no episodes for stage %d.", stage);
    steps = episodes.GlobalSteps / 1000;
    metrics = [episodes.Reward, 1000 * episodes.MeanTrackingError_M, 100 * episodes.Success];
    color = stageColors(stage, :);
    for metric = 1:3
        ax = nexttile(layout, (metric - 1) * 3 + stage);
        hold(ax, "on");
        values = metrics(:, metric);
        if metric < 3
            plot(ax, steps, values, "Color", 0.25 * color + 0.75, "LineWidth", 0.75);
        else
            ylim(ax, [-4 104]);
            yticks(ax, [0 50 100]);
            xlabel(ax, "Total environment steps (thousands)");
        end
        plot(ax, steps, movmean(values, [19 0]), "Color", color, "LineWidth", 1.5);
        xlim(ax, [curriculum.startStep(stage) / 1000, steps(end)]);
        grid(ax, "on");
        ax.XGrid = "off";
        if metric == 1
            title(ax, {sprintf("%d. %s", stage, stageNames(stage)), ...
                sprintf("%g mm/s speed cap", 1000 * curriculum.maxTargetSpeed(stage))});
        end
        if stage == 1
            ylabel(ax, metricLabels(metric));
        end
    end
end

exportgraphics(layout, outputFile, "Resolution", 210, "BackgroundColor", "white");
fprintf("Saved TD3 learning curves to %s.\n", outputFile);
end
