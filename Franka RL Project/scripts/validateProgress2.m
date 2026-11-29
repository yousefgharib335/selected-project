function validateProgress2()
% Reproduce the Progress 2 evidence without training or using final cases.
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
writetable(struct2table(vertcat(resets{:})), fullfile(output, "reset_checks.csv"));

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

reset(env);
model.q(1) = model.jointUpperLimit(1) - cfg.maxIncrement / 2;
qBefore = model.q;
[~, reward, done] = step(env, request);
info = model.lastStepInfo;
assert(done && reward == -cfg.failurePenalty && info.status == "joint-limit-violation" ...
    && isequal(qBefore, model.q) && all(info.appliedAction == 0));
checks(end+1, :) = {"joint-limit", request(1), info.appliedAction(1), done, reward, string(info.status)};

[holdTrace, collisionTrace, collisionRequestRad] = runHandConstructedSequences(env, model, cfg);
writetable(holdTrace, fullfile(output, "sequence_hold.csv"));
writetable(collisionTrace, fullfile(output, "sequence_collision.csv"));
checks(end+1, :) = {"self-collision", collisionRequestRad, ...
    collisionTrace.MaxAppliedRad(end), true, collisionTrace.Reward(end), collisionTrace.Status(end)};
writetable(checks, fullfile(output, "constraint_checks.csv"));

caseSeed = cfg.validationSeed + 1;
actionSeed = cfg.validationSeed + 2;
rng(caseSeed, "twister");
model.maxTargetSpeed = cfg.maxTargetSpeed;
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
disp(checks);
disp(summary);
end
