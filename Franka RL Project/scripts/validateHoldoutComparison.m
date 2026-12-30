function validateHoldoutComparison(exportFigure)
% After setupProject, check the archived holdout without re-running any policies.
% Passing true also regenerates the figure for the report.
if nargin == 0, exportFigure = false; end
state = rng;
restore = onCleanup(@() rng(state));
cfg=teamConfig();
assert(~ismember(cfg.holdoutSeed,[cfg.trainSeed cfg.validationSeed cfg.evalSeed]));
folder=fullfile(cfg.projectRoot,"progress 4","evidence","holdout_" + string(cfg.holdoutSeed));
s=load(fullfile(folder,'comparison.mat'));
disp(s.hardware)
assert(s.cfg.evalSeed==cfg.holdoutSeed && s.cfg.numEvalCases==cfg.numEvalCases)
a=load(fullfile(folder,'evaluation_cases.mat'));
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
