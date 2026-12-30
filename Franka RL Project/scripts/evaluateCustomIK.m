function results = evaluateCustomIK()
% Replay only the new controller on both archived sets. Leave evidence intact.
cfg = teamConfig();
state = rng;
restore = onCleanup(@() rng(state));
rng(cfg.validationSeed, 'twister');
[~, model] = createTrackingEnvironment(cfg);
folders = [string(fullfile(cfg.projectRoot, "progress 4", "evidence", ...
    "holdout_" + string(cfg.holdoutSeed))), string(cfg.resultsDir)];
seeds = [cfg.holdoutSeed cfg.evalSeed];
rows = cell(cfg.numEvalCases, 2);
for i = 1:2
    data = load(fullfile(folders(i), "evaluation_cases.mat"), "cases", "caseConfig");
    assert(data.caseConfig.evalSeed == seeds(i) && numel(data.cases) == cfg.numEvalCases);
    for k = 1:cfg.numEvalCases
        row = runControllerEpisode(model, data.cases(k), @ikController);
        row.Seed = seeds(i);
        row.Case = k;
        rows{k,i} = row;
        fprintf('Seed %d case %d: %s, success %d, final window mean %.7g mm\n', ...
            row.Seed, k, row.Status, row.Success, 1000*row.FinalWindowMeanError_M);
    end
end
results = struct2table(vertcat(rows{:}));
end
