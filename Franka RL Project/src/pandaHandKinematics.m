function [position, J] = pandaHandKinematics(q)
% Base-frame position and translational Jacobian of the Panda hand.
% Each link translates in its parent frame, twists about x, then rotates
% about the joint's local z axis. Offsets are in metres.
offset = [0       0  0.333;
          0       0  0;
          0  -0.316  0;
          0.0825  0  0;
         -0.0825  0.384  0;
          0       0  0;
          0.088   0  0];
twist = [0 -1 1 1 -1 1 1] * (pi/2);
R = eye(3);
position = zeros(3,1);
origins = zeros(3,7);
axesZ = zeros(3,7);
for i = 1:7
    position = position + R * offset(i,:).';
    ca = cos(twist(i)); sa = sin(twist(i));
    c = cos(q(i)); s = sin(q(i));
    R = R * [1 0 0; 0 ca -sa; 0 sa ca] * [c -s 0; s c 0; 0 0 1];
    origins(:,i) = position;
    axesZ(:,i) = R(:,3);
end
% The final fixed rotation of panda_hand does not shift its origin.
position = position + 0.107 * R(:,3);
J = cross(axesZ, position - origins, 1);
end
