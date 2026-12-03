function [metrics, fig] = runTD3RobotDemo(caseNumber)
% Run the trained TD3 actor on a seeded Panda simulation and show the result.
arguments
    caseNumber (1,1) double {mustBeInteger, mustBeInRange(caseNumber, 1, 10)} = 1
end

folder = fileparts(mfilename("fullpath"));
[cfg, model, policy, cases] = prepareProgress3TD3(folder);
taskCase = cases(caseNumber);
[metrics, trace] = runControllerEpisode(model, taskCase, policy);

fig = figure("Name", "Trained TD3 on the simulated Franka Panda", ...
    "Theme", "light", "Color", "white", "Position", [100 100 1100 740]);
annotation(fig, "textbox", [0.05 0.93 0.90 0.05], ...
    "String", sprintf("Trained TD3 | Tuning case %d | Target speed %.2f mm/s", ...
    caseNumber, 1000 * norm(taskCase.targetVelocity)), ...
    "EdgeColor", "none", "HorizontalAlignment", "center", "FontSize", 14);
startAxes = axes(fig, "Position", [0.06 0.52 0.40 0.34]);
finishAxes = axes(fig, "Position", [0.54 0.52 0.40 0.34]);
showPose(startAxes, model, taskCase.q, taskCase.targetStart, "Start");
showPose(finishAxes, model, model.q, model.targetPosition, "Finish");

ax = axes(fig, "Position", [0.08 0.09 0.86 0.32]);
time = (1:metrics.Steps) * cfg.dt;
plot(ax, time, 1000 * trace.trackingErrors, "Color", [0.09 0.41 0.51], "LineWidth", 1.5);
yline(ax, 1000 * cfg.posTol, "--", "20 mm tolerance");
xline(ax, (cfg.maxSteps - cfg.finalWindowSteps) * cfg.dt, ":", "Final 5 s");
xlim(ax, [0 cfg.maxSteps * cfg.dt]);
xlabel(ax, "Simulated time (s)");
ylabel(ax, "Tracking error (mm)");
grid(ax, "on");
outcome = "Failed";
if metrics.Success
    outcome = "Passed";
end
title(ax, sprintf("%s | Steps %d/%d | Joint-limit violations %d | Self-collisions %d", ...
    outcome, metrics.Steps, cfg.maxSteps, metrics.JointLimitViolation, metrics.CollisionViolation));
drawnow;
fprintf("TD3 case %d: %s (%s), %d steps, final-window max error %.3f mm.\n", ...
    caseNumber, outcome, metrics.Status, metrics.Steps, 1000 * metrics.FinalWindowMaxError_M);
end

function showPose(ax, model, q, target, label)
show(model.Robot, q, "Parent", ax, "Frames", "off");
hold(ax, "on");
hand = tform2trvec(getTransform(model.Robot, q, model.EndEffectorName));
handMarker = plot3(ax, hand(1), hand(2), hand(3), "o", ...
    "MarkerSize", 9, "MarkerFaceColor", [0.12 0.49 0.85], "MarkerEdgeColor", "black");
targetMarker = plot3(ax, target(1), target(2), target(3), "x", ...
    "MarkerSize", 12, "Color", [0.80 0.22 0.17], "LineWidth", 1.8);
title(ax, sprintf("%s | Hand-to-target error %.3f mm", label, 1000 * norm(hand(:) - target(:))));
legend(ax, [handMarker, targetMarker], ["Panda hand", "Target"], "Location", "northeast");
axis(ax, "equal");
xlim(ax, [-0.25 0.8]);
ylim(ax, [-0.55 0.55]);
zlim(ax, [0 0.9]);
view(ax, 135, 25);
ax.SortMethod = "childorder";
grid(ax, "on");
end
