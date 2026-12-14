function [metrics, fig] = runTD3Demo2022(caseNumber, showFigure)
% Run the portable frozen actor on a seeded Panda tracking case.
if nargin < 1, caseNumber = 1; end
if nargin < 2, showFigure = true; end
validateattributes(caseNumber, {'numeric'}, {'scalar', 'integer', '>=', 1, '<=', 10});
folder = fileparts(mfilename('fullpath'));
addpath(fileparts(folder));
setupProject();
cfg = teamConfig();
saved = load(fullfile(folder, 'td3_policy_r2022.mat'));
actions = td3Action2022(saved.policy, saved.sampleObservations);
assert(max(abs(actions(:) - saved.expectedActions(:))) < 1e-7, ...
    'The portable actor failed its reference-action check.');

oldRng = rng;
restoreRng = onCleanup(@() rng(oldRng));
[~, model] = createTrackingEnvironment(cfg);
rng(cfg.validationSeed, 'twister');
for k = 1:caseNumber
    reset(model);
end
taskCase = struct('q', model.q, 'targetStart', model.targetStart, ...
    'targetVelocity', model.targetVelocity);
[metrics, trace] = runControllerEpisode(model, taskCase, ...
    @(obs, ~) td3Action2022(saved.policy, obs));
fprintf('Case %d: %s, success %d, %d steps, final-window max %.3f mm.\n', ...
    caseNumber, metrics.Status, metrics.Success, metrics.Steps, 1000 * metrics.FinalWindowMaxError_M);

fig = [];
if ~showFigure, return; end
fig = figure('Name', 'Portable TD3 on the simulated Franka Panda', 'Color', 'white');
layout = tiledlayout(fig, 2, 2, 'Padding', 'compact');
showPose(nexttile(layout), model, taskCase.q, taskCase.targetStart, 'Start');
showPose(nexttile(layout), model, model.q, model.targetPosition, 'Finish');
ax = nexttile(layout, [1 2]);
plot(ax, (1:metrics.Steps) * cfg.dt, 1000 * trace.trackingErrors, 'LineWidth', 1.5);
xline(ax, (cfg.maxSteps - cfg.finalWindowSteps) * cfg.dt, ':', 'Final 5 s');
yline(ax, 1000 * cfg.posTol, '--', '20 mm tolerance');
xlabel(ax, 'Simulated time (s)');
ylabel(ax, 'Tracking error (mm)');
grid(ax, 'on');
end

function showPose(ax, model, q, target, label)
show(model.Robot, q, 'Parent', ax, 'Frames', 'off');
hold(ax, 'on');
plot3(ax, target(1), target(2), target(3), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
title(ax, label);
view(ax, 135, 25);
end
