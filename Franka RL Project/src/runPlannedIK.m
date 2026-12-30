function [metrics, trace, plan] = runPlannedIK(model, task)
% Plan once per trial, then replay through the common environment and scorer.
start = tic;
try
    plan = planPandaMotion(model,task);
    policy = @followPlan;
catch err
    if ~strcmp(err.identifier,'PandaPlan:NoPath'), rethrow(err); end
    plan = [];
    policy = [];
end
planningSeconds = toc(start);
[metrics,trace] = runControllerEpisode(model,task,policy);
metrics.PlanningSeconds = planningSeconds;
metrics.ExecutionSeconds = metrics.WallSeconds;
metrics.WallSeconds = planningSeconds + metrics.ExecutionSeconds;
trace.plan = plan;
    function action = followPlan(~, current)
        idx = current.stepCount + 1;
        assert(norm(current.q-plan.q(idx,:),inf)<1e-9,'PandaPlan:Drift','Robot left planned path.');
        action = plan.actions(idx,:).';
    end
end
