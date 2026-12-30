function increment = pandaIKIncrement(J, displacement, postureStep)
% Damped position IK. A preferred joint step can use the redundant axes.
if nargin < 3, postureStep = zeros(7,1); end
lambda = 0.001;
residual = displacement - J * postureStep;
increment = postureStep + J.' * ((J * J.' + lambda^2 * eye(3)) \ residual);
end
