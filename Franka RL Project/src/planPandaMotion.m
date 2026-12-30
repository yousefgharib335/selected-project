function plan = planPandaMotion(model, task)
% Plan a complete, time-indexed joint path without stepping the environment.
% One row per simulation sample, including the initial pose at time zero.
q0 = task.q(:).';
if numel(q0) ~= 9 || any(~isfinite(q0)) || ~model.isJointStateValid(q0(1:7)) ...
        || model.hasSelfCollision(q0)
    error('PandaPlan:InvalidStart','The starting Panda configuration is invalid.');
end
n = model.maxEpisodeSteps;
t = (0:n).' * model.dt;
target = task.targetStart(:).' + t * task.targetVelocity(:).';
if any(~isfinite(target),'all') || ~model.isInsideTargetWorkspace(target(1,:).') ...
        || ~model.isInsideTargetWorkspace(target(end,:).') ...
        || norm(task.targetVelocity) > model.maxTargetSpeed + 1e-12
    error('PandaPlan:InvalidTarget','Target path or velocity is outside the task bounds.');
end
[initialHand, initialJ] = pandaHandKinematics(q0);
start = initialHand.';
% Search progressively longer approaches, then try alternate elbow postures.
% Each posture bias is a preferred joint velocity in radians/s.
biases = [zeros(7,1), 0.04*eye(7), -0.04*eye(7)];
durations = unique(min([8 16 32 64], n));
attempt = 0;
for bias = biases
    for duration = durations
        attempt = attempt + 1;
        % Quintic blend starts at rest and matches the target velocity on arrival.
        u = min((0:n).' / duration, 1);
        blend = u.^3 .* (10 - 15*u + 6*u.^2);
        reference = start + blend .* (target - start);
        q = repmat(q0,n+1,1);
        hand = zeros(n+1,3);
        hand(1,:) = start;
        J = initialJ;
        valid = true;
        for k = 1:n
            dq = pandaIKIncrement(J, (reference(k+1,:) - hand(k,:)).', bias*model.dt);
            if any(~isfinite(dq)) || any(abs(dq) > model.maxJointStep)
                valid = false;
                break
            end
            q(k+1,1:7) = q(k,1:7) + dq.';
            if ~model.isJointStateValid(q(k+1,1:7))
                valid = false;
                break
            end
            [p, J] = pandaHandKinematics(q(k+1,:));
            hand(k+1,:) = p.';
        end
        if ~valid, continue; end
        errors = vecnorm(target - hand,2,2);
        if any(errors(end-model.finalWindowSteps+1:end) > model.tolerance), continue; end
        % Use the same discrete collision checks as the simulator.
        for k = 2:n+1
            if model.hasSelfCollision(q(k,:))
                valid = false;
                break
            end
        end
        if ~valid, continue; end
        plan = struct('time',t,'q',q,'actions',diff(q(:,1:7)), ...
            'target',target,'reference',reference,'hand',hand, ...
            'approachSteps',duration,'postureVelocity',bias,'attempts',attempt);
        return
    end
end
error('PandaPlan:NoPath','No feasible trajectory among %d candidates. No motion executed.',attempt);
end
