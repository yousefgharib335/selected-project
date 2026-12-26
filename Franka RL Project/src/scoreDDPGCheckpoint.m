function score = scoreDDPGCheckpoint(file, cfg)
% Evaluate a serialized copy on fixed full-task starts without altering training.
state = rng;
restore = onCleanup(@() rng(state));
assert(cfg.validationSeed ~= cfg.evalSeed, "Tuning must use a separate seed.");
rng(cfg.validationSeed, "twister");
snapshot = load(file, "agent", "actualEnvironmentSteps");
actor = getActor(snapshot.agent);
[~, model] = createTrackingEnvironment(cfg);
rows = cell(cfg.tuningCases, 1);
for k = 1:cfg.tuningCases
    reset(model);
    task = struct("q", model.q, "targetStart", model.targetStart, ...
        "targetVelocity", model.targetVelocity);
    rows{k} = runControllerEpisode(model, task, @policy);
end
metrics = struct2table(vertcat(rows{:}));
steps = snapshot.actualEnvironmentSteps;
writetable(metrics, fullfile(cfg.resultsDir, "checkpoints", compose("cases_%06d.csv", steps)));
wins = sum(metrics.Success);
violations = sum(metrics.JointLimitViolation | metrics.CollisionViolation);
err = mean(metrics.FinalWindowMeanError_M, "omitnan");
if ~isfinite(err), err = Inf; end
score = [wins, -violations, -err];
fprintf("Frozen DDPG at %d steps: %d/%d tuning successes, %d violations\n", ...
    steps, wins, height(metrics), violations);
    function action = policy(obs, ~)
        result = getAction(actor, {obs});
        action = result{1}(:);
    end
end
