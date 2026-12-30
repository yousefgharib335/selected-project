function [metrics, plan, trace] = runMotionPlanner(caseNumber, showPlot)
% After setupProject, run runMotionPlanner(1) to plan and simulate one case.
if nargin < 1, caseNumber = 1; end
if nargin < 2, showPlot = true; end
cfg = teamConfig();
validateattributes(caseNumber,{'numeric'},{'scalar','integer','positive','<=',cfg.numEvalCases});
state = rng;
restore = onCleanup(@() rng(state));
folder = fullfile(cfg.projectRoot,'progress 4','evidence',"holdout_"+string(cfg.holdoutSeed));
data = load(fullfile(folder,'evaluation_cases.mat'),'cases','caseConfig');
assert(data.caseConfig.evalSeed == cfg.holdoutSeed);
task = data.cases(caseNumber);
[~, model] = createTrackingEnvironment(cfg);
clockStart = tic;
plan = planPandaMotion(model,task);
planningSeconds = toc(clockStart);
% Use the unchanged scoring loop. Refuse playback if the robot drifts off plan.
[metrics,trace] = runControllerEpisode(model,task,@followPlan);
metrics.PlanningSeconds = planningSeconds;
metrics.Case = caseNumber;
metrics.Seed = cfg.holdoutSeed;
fprintf('Case %d | approach %.2f s | candidates tried: %d | planning %.2f s | execution %.2f s\n', ...
    caseNumber,plan.approachSteps*cfg.dt,plan.attempts,planningSeconds,metrics.WallSeconds);
fprintf('Success %d | %d steps | final 5 s maximum error %.6g mm\n', ...
    metrics.Success,metrics.Steps,1000*metrics.FinalWindowMaxError_M);
if showPlot
    figure('Name','Panda motion planner','Color','w');
    tiledlayout(2,2);
    nexttile([2 1]);
    plot3(plan.target(:,1),plan.target(:,2),plan.target(:,3),'--','LineWidth',2);
    hold on
    plot3(plan.hand(:,1),plan.hand(:,2),plan.hand(:,3),'LineWidth',1.3);
    grid on
    axis equal
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    legend('Target','Planned hand','Location','best');
    title(sprintf('Panda tracking, case %d',caseNumber));
    nexttile
    plot(plan.time(2:end),plan.actions);
    yline(cfg.maxIncrement,'r--'); yline(-cfg.maxIncrement,'r--');
    ylabel('Joint step (rad)'); xlabel('Time (s)'); grid on
    title('Seven planned increments');
    nexttile
    plot(plan.time(2:metrics.Steps+1),1000*trace.trackingErrors,'LineWidth',1.5);
    yline(1000*cfg.posTol,'r--','Tolerance');
    xline((cfg.maxSteps-cfg.finalWindowSteps)*cfg.dt,':','Final window');
    ylabel('Error (mm)'); xlabel('Time (s)'); grid on
    title('Measured tracking error');
end
    function action = followPlan(~, current)
        idx = current.stepCount + 1;
        assert(norm(current.q-plan.q(idx,:),inf)<1e-9,'PandaPlan:Drift','Robot left planned path.');
        action = plan.actions(idx,:).';
    end
end
