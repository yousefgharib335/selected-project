function [holdTrace, collisionTrace, collisionRequestRad, jointLimitTrace] = ...
    runHandConstructedSequences(env, model, cfg)
% Run the Progress 2 action checks. With no inputs, plot the results.
standalone = nargin == 0;
if standalone
    cfg = teamConfig();
    originalRng = rng;
    restoreRng = onCleanup(@() rng(originalRng)); %#ok<NASGU>
    rng(cfg.validationSeed, "twister");
    [env, model] = createTrackingEnvironment(cfg);
end

% A positive command for joint 1 would cross its upper position limit.
reset(env);
model.q(1) = model.jointUpperLimit(1) - cfg.maxIncrement / 2;
qBefore = model.q;
request = zeros(7, 1);
request(1) = 2 * cfg.maxIncrement;
jointLimitTrace = runSequence(env, model, request);
assert(jointLimitTrace.Done(1) && jointLimitTrace.Reward(1) == -cfg.failurePenalty && ...
    jointLimitTrace.Status(1) == "joint-limit-violation" && ...
    jointLimitTrace.MaxAppliedRad(1) == 0 && isequal(qBefore, model.q));

% Stationary target within tolerance, followed by a separate collision challenge.
model.maxTargetSpeed = 0;
reset(env);
holdTrace = runSequence(env, model, zeros(7, cfg.maxSteps));
assert(height(holdTrace) == cfg.maxSteps && holdTrace.Done(end) && ...
    ~any(holdTrace.Done(1:end-1)) && holdTrace.Success(end) && ...
    all(holdTrace.TrackingErrorM <= cfg.posTol) && all(abs(holdTrace.Reward) < 1e-10));

reset(env);
ready = [0 -0.785 0 -2.356 0 1.571 0.785 0.04 0.04];
home = [0 0 0 -pi/2 0 0 0 0.04 0.04];
model.q = ready;
model.targetStart = tform2trvec(getTransform(model.Robot, ready, model.EndEffectorName)).';
model.targetPosition = model.targetStart;
model.previousTrackingError = 0;
increments = repmat((home(1:7) - ready(1:7)).' / 300, 1, 300);
collisionTrace = runSequence(env, model, increments);
assert(collisionTrace.Done(end) && ~any(collisionTrace.Done(1:end-1)) && ...
    collisionTrace.Status(end) == "self-collision" && ...
    collisionTrace.Reward(end) == -cfg.failurePenalty && ...
    collisionTrace.MaxAppliedRad(end) == 0 && ~model.hasSelfCollision(model.q));
collisionRequestRad = max(abs(increments(:, 1)));

if standalone
    fig = figure("Name", "Progress 2 hand-constructed action sequences");
    layout = tiledlayout(fig, 2, 3, TileSpacing="compact", Padding="compact");
    plotTrace(layout, holdTrace, "Hold position", 1);
    plotTrace(layout, collisionTrace, "Self-collision challenge", 2);
    plotTrace(layout, jointLimitTrace, "Joint-limit challenge", 3);
    fprintf("Hold: %s at step %d (success: %d).\n", ...
        holdTrace.Status(end), holdTrace.Step(end), holdTrace.Success(end));
    fprintf("Collision challenge: %s at step %d (reward: %g).\n", ...
        collisionTrace.Status(end), collisionTrace.Step(end), collisionTrace.Reward(end));
    fprintf("Joint-limit challenge: %s at step %d (reward: %g).\n", ...
        jointLimitTrace.Status(end), jointLimitTrace.Step(end), jointLimitTrace.Reward(end));
end
end

function plotTrace(layout, trace, name, column)
rewardAxes = nexttile(layout, column);
plot(rewardAxes, trace.Step, trace.Reward);
hold(rewardAxes, "on");
plot(rewardAxes, trace.Step(end), trace.Reward(end), "ro");
title(rewardAxes, name);
ylabel(rewardAxes, "Reward");
grid(rewardAxes, "on");

doneAxes = nexttile(layout, column + 3);
stairs(doneAxes, trace.Step, double(trace.Done));
hold(doneAxes, "on");
plot(doneAxes, trace.Step(end), double(trace.Done(end)), "ro");
ylim(doneAxes, [-0.1 1.1]);
yticks(doneAxes, [0 1]);
xlabel(doneAxes, "Action step");
ylabel(doneAxes, "Done");
grid(doneAxes, "on");
linkaxes([rewardAxes doneAxes], "x");
if height(trace) == 1
    xlim(doneAxes, [0.5 1.5]);
    xticks(rewardAxes, 1);
    xticks(doneAxes, 1);
end
end

function trace = runSequence(env, model, actions)
n = size(actions, 2);
trace = table((1:n).', nan(n, 1), false(n, 1), false(n, 1), ...
    strings(n, 1), nan(n, 1), nan(n, 1), VariableNames=["Step","Reward", ...
    "Done","Success","Status","TrackingErrorM","MaxAppliedRad"]);
for k = 1:n
    [~, reward, done] = step(env, actions(:, k));
    info = model.lastStepInfo;
    trace.Reward(k) = reward;
    trace.Done(k) = done;
    if isfield(info, "status")
        trace.Status(k) = string(info.status);
    elseif done
        trace.Status(k) = "completed";
    else
        trace.Status(k) = "running";
    end
    trace.MaxAppliedRad(k) = max(abs(info.appliedAction));
    if isfield(info, "trackingError")
        trace.TrackingErrorM(k) = info.trackingError;
        trace.Success(k) = info.success;
    end
    if done
        trace = trace(1:k, :);
        return;
    end
end
end
