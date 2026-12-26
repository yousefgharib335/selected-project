classdef TestDDPGMonitoring < matlab.unittest.TestCase
    methods (Test)
        function freshRunKeepsBestAndFinal(test)
            fixture = test.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
            cfg = ddpgTrainingConfig(teamConfig());
            cfg.resultsDir = fixture.Folder;
            cfg.maxSteps = 2;
            cfg.finalWindowSteps = 1;
            cfg.budgetSteps = 7;
            cfg.miniBatchSize = 2;
            cfg.warmStartSteps = 2;
            cfg.checkpointIntervalSteps = 2;
            cfg.tuningIntervalSteps = 4;
            cfg.tuningCases = 2;
            [agent, ~] = trainTrackingAgent("DDPG", cfg);
            test.verifyEqual(agent.AgentOptions.ActorOptimizerOptions.LearnRate, 3e-6);
            test.verifyEqual(agent.AgentOptions.CriticOptimizerOptions.LearnRate, 1e-4);
            test.verifyNumElements(dir(fullfile(cfg.resultsDir,"checkpoints","ddpg_*.mat")),4);
            log = readtable(fullfile(cfg.resultsDir,"ddpg_tuning.csv"));
            test.verifyEqual(log.Steps, [4;7]);
            best = load(fullfile(cfg.resultsDir,"ddpg_best.mat"),"actualEnvironmentSteps");
            test.verifyEqual(best.actualEnvironmentSteps, log.Steps(find(log.NewBest,1,"last")));
            final = load(fullfile(cfg.resultsDir,"ddpg_agent.mat"),"actualEnvironmentSteps");
            test.verifyEqual(final.actualEnvironmentSteps,7);
            state = rng;
            score = scoreDDPGCheckpoint(fullfile(cfg.resultsDir,"ddpg_best.mat"),cfg);
            test.verifyEqual(rng, state);
            test.verifyEqual(score(1), max(log.Successes));
        end
    end
end
