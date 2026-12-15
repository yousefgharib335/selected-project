function [agent, trainingStats] = trainDDPG(actorLearnRate)
% Train DDPG using the actor learning rate tested in calibration.
if nargin == 0
    actorLearnRate = 3e-6;
end
validateattributes(actorLearnRate, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
cfg = teamConfig();
cfg.actorLearnRate = actorLearnRate;
validateProject();
[agent, trainingStats] = trainTrackingAgent("DDPG", cfg);
end
