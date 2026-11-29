function validateProgress2()
% Reproduce the Progress 2 evidence without training or using final cases.
runEnvironmentValidation();
runRandomPolicyBaseline(false);
end
