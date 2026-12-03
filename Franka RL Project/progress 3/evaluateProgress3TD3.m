function caseTable = evaluateProgress3TD3()
% Score the completed TD3 actor on ten seeded cases at the full task setting.
outputDir = fileparts(mfilename("fullpath"));
[cfg, model, policy, cases] = prepareProgress3TD3(outputDir);
numCases = numel(cases);
localRun = fullfile(outputDir, "local-run");

rows = cell(numCases, 1);
traces = cell(numCases, 1);
for k = 1:numCases
    [row, traces{k}] = runControllerEpisode(model, cases(k), policy);
    row.Case = k;
    row.TuningSeed = cfg.validationSeed;
    row.TargetSpeed_Mps = norm(cases(k).targetVelocity);
    rows{k} = row;
end
caseTable = movevars(struct2table(vertcat(rows{:})), ...
    ["Case", "TuningSeed", "TargetSpeed_Mps"], "Before", "Status");
writetable(caseTable, fullfile(outputDir, "td3_tuning_cases.csv"));
if ~isfolder(localRun), mkdir(localRun); end
save(fullfile(localRun, "td3_progress3_evaluation.mat"), "cases", "caseTable", "traces", "cfg");
fprintf("TD3 tuning cases: %d/%d successes, %d joint-limit and %d collision violations.\n", ...
    sum(caseTable.Success), numCases, sum(caseTable.JointLimitViolation), ...
    sum(caseTable.CollisionViolation));
end
