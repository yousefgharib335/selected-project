function [agent, trainingStats] = trainDDPG(actorLearnRate)
% Train DDPG for the full budget, with an optional actor learning rate.
cfg = teamConfig();
if nargin > 0
    validateattributes(actorLearnRate, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
    cfg.actorLearnRate = actorLearnRate;
end
validateProject();
[agent, trainingStats] = trainTrackingAgent("DDPG", cfg);
end
