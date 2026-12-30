classdef TestMotionPlanner < matlab.unittest.TestCase
    methods (TestMethodSetup)
        function addPaths(testCase)
            addpath(fileparts(fileparts(mfilename('fullpath'))));
            setupProject();
            previous = rng;
            testCase.addTeardown(@() rng(previous));
            cfg = teamConfig();
            rng(cfg.validationSeed,'twister');
        end
    end
    methods (Test)
        function respectsLimitsAndReplays(testCase)
            [~, model] = createTrackingEnvironment();
            task = struct('q',model.q,'targetStart',model.targetStart, ...
                'targetVelocity',model.targetVelocity);
            plan = planPandaMotion(model,task);
            testCase.verifyEqual(model.stepCount,0);
            testCase.verifyEqual(model.q,task.q);
            testCase.verifySize(plan.actions,[400 7]);
            testCase.verifyLessThanOrEqual(max(abs(plan.actions),[],'all'),model.maxJointStep);
            testCase.verifyEqual(plan.q(:,8:9),repmat(task.q(8:9),401,1));
            testCase.verifyEqual(plan.reference(1,:),plan.hand(1,:),'AbsTol',1e-12);
            k = plan.approachSteps+1;
            testCase.verifyEqual(plan.reference(k:end,:),plan.target(k:end,:),'AbsTol',1e-12);
            [metrics, trace] = runControllerEpisode(model,task, ...
                @(~,m) plan.actions(m.stepCount+1,:).');
            testCase.verifyTrue(metrics.Success);
            predicted = vecnorm(plan.hand(2:end,:)-plan.target(2:end,:),2,2);
            testCase.verifyEqual(trace.trackingErrors,predicted,'AbsTol',1e-8);
        end
        function rejectsInfeasibleRequestsBeforeExecution(testCase)
            [~, model] = createTrackingEnvironment();
            task = struct('q',model.q,'targetStart',model.targetStart, ...
                'targetVelocity',model.targetVelocity);
            bad = task;
            bad.q(1) = model.jointUpperLimit(1)+1;
            testCase.verifyError(@() planPandaMotion(model,bad),'PandaPlan:InvalidStart');
            bad = task;
            bad.targetVelocity = [0;0;1];
            testCase.verifyError(@() planPandaMotion(model,bad),'PandaPlan:InvalidTarget');
            model.maxJointStep = 1e-12;
            testCase.verifyError(@() planPandaMotion(model,task),'PandaPlan:NoPath');
            testCase.verifyEqual(model.stepCount,0);
            testCase.verifyEqual(model.q,task.q);
            [metrics,trace] = runPlannedIK(model,task);
            testCase.verifyEqual(metrics.Status,"no-feasible-plan");
            testCase.verifyFalse(metrics.Success);
            testCase.verifyEqual(metrics.Steps,0);
            testCase.verifyEmpty(trace.appliedActions);
            testCase.verifyEmpty(trace.plan);
        end
    end
end
