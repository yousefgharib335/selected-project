function [resetChecks, checks] = runEnvironmentValidation()
% Validate the 20 seeded resets, action clipping, and constraint termination.
cfg = teamConfig();
output = fullfile(cfg.projectRoot, "docs", "progress-2", "evidence");
if ~isfolder(output), mkdir(output); end
originalRng = rng;
restoreRng = onCleanup(@() rng(originalRng)); %#ok<NASGU>
rng(cfg.validationSeed, "twister");
[env, model] = createTrackingEnvironment(cfg);

resets = cell(20, 1);
for k = 1:numel(resets)
    obs = reset(env);
    hand = tform2trvec(getTransform(model.Robot, model.q, model.EndEffectorName)).';
    targetEnd = model.targetStart + cfg.maxSteps * cfg.dt * model.targetVelocity;
    distance = norm(hand - model.targetStart);
    speed = norm(model.targetVelocity);
    jointValid = model.isJointStateValid(model.q(1:7));
    collisionFree = ~model.hasSelfCollision(model.q);
    workspaceValid = model.isInsideTargetWorkspace(model.targetStart) && ...
        model.isInsideTargetWorkspace(targetEnd);
    assert(jointValid && collisionFree && workspaceValid && ...
        all(isfinite(obs(:))) && numel(obs) == 24 && ...
        distance >= 0.01 - 1e-12 && distance <= 0.02 + 1e-12 && speed <= cfg.maxTargetSpeed);
    resets{k} = struct("Reset", k, "JointLimitsOK", jointValid, ...
        "CollisionFree", collisionFree, "PathInWorkspace", workspaceValid, ...
        "InitialErrorM", distance, "SpeedMps", speed);
    for j = 1:7
        resets{k}.("Q" + j + "Rad") = model.q(j);
    end
    for j = 1:3
        axisName = extractBetween("XYZ", j, j);
        resets{k}.("Start" + axisName + "M") = model.targetStart(j);
        resets{k}.("End" + axisName + "M") = targetEnd(j);
    end
end
resetChecks = struct2table(vertcat(resets{:}));
writetable(resetChecks, fullfile(output, "reset_checks.csv"));

% Exercise the same rlFunctionEnv step adapter used for training.
reset(env);
request = zeros(7, 1);
request(1) = 2 * cfg.maxIncrement;
qBefore = model.q;
[~, ~, done] = step(env, request);
info = model.lastStepInfo;
assert(~done && info.actionClipped && info.appliedAction(1) == cfg.maxIncrement);
assert(abs(model.q(1) - qBefore(1) - cfg.maxIncrement) < 1e-12);
checks = table("action-clipping", request(1), info.appliedAction(1), done, ...
    NaN, "accepted clipped action", VariableNames=["Check","RequestedRad", ...
    "AppliedRad","Done","Reward","Status"]);

[holdTrace, collisionTrace, collisionRequestRad, jointLimitTrace] = ...
    runHandConstructedSequences(env, model, cfg);
checks(end+1, :) = {"joint-limit", request(1), jointLimitTrace.MaxAppliedRad(1), ...
    jointLimitTrace.Done(1), jointLimitTrace.Reward(1), jointLimitTrace.Status(1)};
writetable(holdTrace, fullfile(output, "sequence_hold.csv"));
writetable(collisionTrace, fullfile(output, "sequence_collision.csv"));
checks(end+1, :) = {"self-collision", collisionRequestRad, ...
    collisionTrace.MaxAppliedRad(end), true, collisionTrace.Reward(end), collisionTrace.Status(end)};
writetable(checks, fullfile(output, "constraint_checks.csv"));

fprintf("All %d resets passed joint-limit, self-collision, and workspace checks.\n", height(resetChecks));
disp(checks);
end
