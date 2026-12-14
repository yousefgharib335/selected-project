function maxDifference = exportTD3Policy2022()
% Run on a MATLAB release that loads the original trained agent.
folder = fileparts(mfilename('fullpath'));
root = fileparts(folder);
addpath(root);
setupProject();
cfg = teamConfig();
source = fullfile(root, 'progress 3', 'local-run', 'td3_agent.mat');
if ~isfile(source)
    source = fullfile(cfg.resultsDir, 'td3_agent.mat');
end
saved = load(source, 'agent', 'algorithm', 'actualEnvironmentSteps', 'reachedFullTask');
assert(saved.algorithm == "TD3" && saved.actualEnvironmentSteps == 300000 && ...
    saved.reachedFullTask, 'Expected the final 300,000-step TD3 agent.');
actor = getActor(saved.agent);
network = getModel(actor);
layers = network.Layers;
names = string({layers.Name});
normalization = layers(names == "actor_normalize");
policy.inputScale = single(normalization.Scale(:));
policy.inputBias = single(normalization.Bias(:));
output = layers(names == "actor_scale");
policy.actionScale = single(output.Scale);
first = layers(names == "actor_fc1");
second = layers(names == "actor_fc2");
last = layers(names == "actor_output");
policy.weights1 = first.Weights;
policy.bias1 = first.Bias;
policy.weights2 = second.Weights;
policy.bias2 = second.Bias;
policy.weights3 = last.Weights;
policy.bias3 = last.Bias;
policy.trainingSteps = saved.actualEnvironmentSteps;

oldRng = rng;
restoreRng = onCleanup(@() rng(oldRng));
rng(2022, 'twister');
sampleObservations = rand(24, 128, 'single');
sampleObservations(1:7, :) = 4 * sampleObservations(1:7, :) - 2;
sampleObservations(11:23, :) = 0.02 * sampleObservations(11:23, :) - 0.01;
expectedActions = zeros(7, size(sampleObservations, 2), 'single');
for k = 1:size(sampleObservations, 2)
    result = getAction(actor, {double(sampleObservations(:, k))});
    expectedActions(:, k) = result{1}(:);
end
maxDifference = max(abs(td3Action2022(policy, sampleObservations) - expectedActions), [], 'all');
assert(maxDifference < 1e-7, 'The exported actor disagrees with the original.');
save(fullfile(folder, 'td3_policy_r2022.mat'), ...
    'policy', 'sampleObservations', 'expectedActions', '-v7');
fprintf('Maximum difference from the original TD3 actor: %.3g rad.\n', maxDifference);
end
