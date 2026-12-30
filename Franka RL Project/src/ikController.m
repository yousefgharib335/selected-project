function action = ikController(~, model)
% One position-only differential IK update per simulation step.
target = model.targetStart + model.targetVelocity * ((model.stepCount + 1) * model.dt);
[hand, J] = pandaHandKinematics(model.q);
% Damped least squares: regularize the 3-by-3 system near singular poses.
lambda = 0.001;
increment = J.' * ((J * J.' + lambda^2 * eye(3)) \ (target - hand));
% Preserve the direction of the update when one joint reaches its step cap.
limit = model.maxJointStep;
increment = increment / max(1, max(abs(increment)) / limit);
action = min(max(increment, -limit), limit);
end
