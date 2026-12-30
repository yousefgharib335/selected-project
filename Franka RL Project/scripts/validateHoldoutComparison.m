function validateHoldoutComparison(exportFigure, plannedIK)
% After setupProject, check the archived holdout without re-running any policies.
% Use (false,true) for planned IK. First argument enables figure export.
if nargin == 0, exportFigure = false; end
if nargin < 2, plannedIK = false; end
state = rng;
restore = onCleanup(@() rng(state));
cfg=teamConfig();
assert(~ismember(cfg.holdoutSeed,[cfg.trainSeed cfg.validationSeed cfg.evalSeed]));
folder=fullfile(cfg.projectRoot,"progress 4","evidence","holdout_" + string(cfg.holdoutSeed));
inputs=folder;
if plannedIK, folder=fullfile(folder,'planned_ik'); end
s=load(fullfile(folder,'comparison.mat'));
disp(s.hardware)
assert(s.cfg.evalSeed==cfg.holdoutSeed && s.cfg.numEvalCases==cfg.numEvalCases)
a=load(fullfile(inputs,'evaluation_cases.mat'));
b=load(fullfile(cfg.resultsDir,'evaluation_cases.mat'));
assert(a.caseConfig.evalSeed==cfg.holdoutSeed && b.caseConfig.evalSeed==cfg.evalSeed)
assert(isequaln(s.cases,a.cases))
d=s.caseTable;
assert(height(d)==90 && all(d.ReachedFullCurriculum))
controllers = ["TD3","DDPG","IK"];
for i=1:3
    for k=1:30
        tr=s.traces{i,k};
        row=d((i-1)*30+k,:);
        assert(row.Case==k && row.Controller==controllers(i));
        e=tr.trackingErrors(:);
        assert(numel(e)==row.Steps)
        if plannedIK
            assert(abs(row.WallSeconds-row.ExecutionSeconds-row.PlanningSeconds)<1e-9)
            if i<3
                assert(row.PlanningSeconds==0 && ~isfield(tr,'plan'))
            elseif row.Status=="no-feasible-plan"
                assert(isempty(tr.plan) && row.Steps==0 && ~row.Success && ~row.FinalWindowComplete)
                assert(isempty(e) && isempty(tr.appliedActions) && isnan(row.MeanTrackingError_M))
                continue
            else
                p=tr.plan;
                assert(row.PlanningSeconds>0 && isequal(p.q(1,:),a.cases(k).q))
                assert(isequal(size(p.actions),[cfg.maxSteps 7]))
                assert(isequal(p.actions,diff(p.q(:,1:7))) && all(abs(p.actions(:))<=cfg.maxIncrement+1e-12))
                assert(isequal(tr.requestedActions,p.actions(1:row.Steps,:)))
                target=a.cases(k).targetStart.' + (0:cfg.maxSteps).'*cfg.dt*a.cases(k).targetVelocity.';
                assert(max(abs(p.target-target),[],'all')<1e-10)
                predicted=vecnorm(p.hand(2:end,:)-target(2:end,:),2,2);
                assert(all(abs(predicted(1:row.ValidMotionSteps)-e(1:row.ValidMotionSteps))<1e-8))
            end
        end
        assert(max(abs(tr.appliedActions(:)))<=cfg.maxIncrement+1e-10)
        assert(abs(sum(diff([zeros(1,7);tr.appliedActions],1,1).^2,'all')-row.SumSquaredActionDifferences)<1e-10)
        assert(abs(row.SimulatedSeconds-row.Steps*cfg.dt)<1e-10)
        assert(abs(mean(e,'omitnan')-row.MeanTrackingError_M)<1e-10)
        if row.FinalWindowComplete
            assert(row.Steps==cfg.maxSteps)
            w=e(end-cfg.finalWindowSteps+1:end);
            assert(abs(mean(w)-row.FinalWindowMeanError_M)<1e-10)
            assert(abs(max(w)-row.FinalWindowMaxError_M)<1e-10)
            assert(row.Success==(max(w)<=cfg.posTol && ~row.JointLimitViolation && ~row.CollisionViolation))
        else
            assert(~row.Success)
        end
    end
end
disp('Checked all 90 saved traces')
if plannedIK
    for i=1:3
        subset=d(d.Controller==controllers(i),:);
        summary=s.summaryTable(i,:);
        assert(summary.Controller==controllers(i) && summary.NumCases==height(subset))
        assert(summary.SuccessRate==mean(subset.Success))
        assert(summary.PlanningFailures==sum(subset.Status=="no-feasible-plan"))
        assert(summary.JointLimitViolations==sum(subset.JointLimitViolation))
        assert(summary.CollisionViolations==sum(subset.CollisionViolation))
        assert(isequaln(summary.Mean_FinalWindowMeanError_M,mean(subset.FinalWindowMeanError_M,'omitnan')))
    end
    disp('Verified planned IK commands, predictions, timings and controller summaries')
end
% Regenerate both tuning sequences and the independent holdout using the project resets.
rng(cfg.validationSeed,'twister');
[~,model]=createTrackingEnvironment(cfg);
allPrior=b.cases;
for experiment=1:3
    if experiment==2, rng(cfg.validationSeed,'twister');end
    if experiment==3, rng(cfg.holdoutSeed,'twister');end
    for k=1:10+20*(experiment==3)
        reset(model);
        c=struct('q',model.q,'targetStart',model.targetStart,'targetVelocity',model.targetVelocity);
        if experiment==3
            assert(isequaln(c,a.cases(k)));
            assert(~any(arrayfun(@(other)isequaln(c,other),allPrior)));
            assert(~model.hasSelfCollision(c.q) && model.isJointStateValid(c.q(1:7)));
            endpoint = c.targetStart + c.targetVelocity * cfg.dt * cfg.maxSteps;
            assert(model.isInsideTargetWorkspace(c.targetStart) && model.isInsideTargetWorkspace(endpoint));
            assert(norm(c.targetVelocity) <= cfg.maxTargetSpeed);
        end
        allPrior(end+1)=c;
    end
end
disp('Reproduced new cases, checked valid starts and no overlap with course or tuning cases')
if ~exportFigure, return; end
if plannedIK
    plotPlannedComparison(s.summaryTable,folder);
    return
end
g=figure('Visible','off','Color','w','Position',[40 40 1060 430]);theme(g,'light');
cleanup = onCleanup(@() close(g));
tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
for j=1:2
    nexttile
    if j==1
        v=1000*d.FinalWindowMeanError_M; t='Final-window mean error (mm)';
    else
        v=1000*d.SumSquaredActionDifferences;t='Action variation (10^{-3} rad^2)';
    end
    x=v(d.Controller=="TD3");y=v(d.Controller=="DDPG");
    m=ceil(1.07*max([x;y],[],'omitnan')*20)/20;
    plot([0,m],[0,m],'--','Color',[.45 .51 .56]);hold on
    scatter(x,y,46,[.02 .47 .49],'filled');axis square;xlim([0 m]);ylim([0 m]);grid on
    xlabel('TD3');ylabel('DDPG');title(t,'Color',[.08 .18 .26]);set(gca,'FontSize',14,'XColor',[.1 .2 .3],'YColor',[.1 .2 .3])
end
exportgraphics(g,fullfile(folder,'paired_cases.png'),'Resolution',200,'BackgroundColor','white')
end

function plotPlannedComparison(summary,folder)
g=figure('Visible','off','Color','w','Position',[40 40 1140 700]);
cleanup=onCleanup(@() close(g));
theme(g,'light');
layout=tiledlayout(g,2,2,'Padding','compact','TileSpacing','compact');
title(layout,'Franka Panda  |  30 shared moving-target cases per controller','FontSize',17);
labels={'TD3','DDPG','Planned IK'};
values={1000*summary.Mean_MeanTrackingError_M, ...
    1000*summary.Mean_FinalWindowMeanError_M, ...
    1000*summary.Mean_SumSquaredActionDifferences, ...
    [summary.Mean_ExecutionSeconds summary.Mean_PlanningSeconds]};
headings={'Mean tracking error over 20 s','Mean tracking error over final 5 s', ...
    'Mean action variation','Mean computer time per trial'};
units={'mm','mm','10^{-3} rad^2','seconds'};
for j=1:4
    ax=nexttile(layout);
    v=values{j};
    b=bar(ax,1:3,v,0.56,'stacked','EdgeColor','none');
    b(1).FaceColor=[0.09 0.32 0.51];
    if j==4
        b(2).FaceColor=[0.96 0.61 0.18];
        legend(ax,{'Execution','Planning'},'Location','northwest','Orientation','horizontal');
    end
    totals=sum(v,2);
    top=max(totals,[],'omitnan');
    if ~isfinite(top) || top<=0, top=1; end
    ylim(ax,[0 top*(1.2+0.25*(j==4))]);
    text(ax,1:3,totals.'+top*0.05,compose('%.4g',totals.'), ...
        'HorizontalAlignment','center','FontSize',11);
    set(ax,'XTick',1:3,'XTickLabel',labels,'FontSize',11,'YGrid','on','Box','off');
    title(ax,headings{j}); ylabel(ax,units{j});
end
exportgraphics(g,fullfile(folder,'controller_comparison.png'),'Resolution',150,'BackgroundColor','white');
end
