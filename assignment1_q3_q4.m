%% ================= CONNECT TO COPPELIASIM =================
% Create RemoteAPI client so that MATLAB can communicate with CoppeliaSim
client = RemoteAPIClient();
sim = client.getObject('sim');

% Get handle of the hexapod base from the scene tree
base = sim.getObject('/hexapod');

% Make the base static so only the legs move and the body does not fall
sim.setObjectInt32Param(base, sim.shapeintparam_static, 1);

% Start the simulation from MATLAB
sim.startSimulation();
pause(1);

%% ================= GET JOINT HANDLES (LEG 0) =================
% For one leg we extract three joints:
% j1 -> coxa (hip yaw)
% j2 -> femur (hip pitch)
% j3 -> tibia (knee pitch)

j1 = sim.getObject('/hexapod/joint1_[0]');
j2 = sim.getObject('/hexapod/joint1_[0]/link1Respondable_/joint2_');
j3 = sim.getObject('/hexapod/joint1_[0]/link1Respondable_/joint2_/link2Respondable_/joint3_');

% Enable motor mode for all three joints
sim.setObjectInt32Param(j1, sim.jointintparam_motor_enabled, 1);
sim.setObjectInt32Param(j2, sim.jointintparam_motor_enabled, 1);
sim.setObjectInt32Param(j3, sim.jointintparam_motor_enabled, 1);

% Set maximum allowed joint speed
sim.setJointTargetVelocity(j1, 10);
sim.setJointTargetVelocity(j2, 10);
sim.setJointTargetVelocity(j3, 10);

% Set maximum torque (force) that each joint motor can apply
sim.setJointForce(j1, 50);
sim.setJointForce(j2, 50);
sim.setJointForce(j3, 50);

%% ================= LINK LENGTHS (METERS) =================
% Physical dimensions of one leg
L1 = 0.2;   % Coxa length
L2 = 0.4;   % Femur length
L3 = 0.35;  % Tibia length
L = [L1; L2; L3];

%% ================= DESIRED FOOT PATH (CIRCLE) =================
% We define an arbitrary trajectory for the foot in Cartesian space.
% The foot will move in a horizontal circle at constant height.

R = 0.05;          % Radius of circular path
xc = L1 + 0.25;   % Center of circle in x direction
yc = 0;           % Center of circle in y direction
zc = -0.15;       % Constant height (z coordinate)
freq = 0.5;       % Frequency of motion in Hz

dt = 0.005;       % Small time step for smooth control
T  = 10;          % Total simulation time
t  = 0;           % Time initialization

while t < T

    % Desired foot position at current time (task space)
    xd = xc + R*cos(2*pi*freq*t);
    yd = yc + R*sin(2*pi*freq*t);
    zd = zc;

    % Desired foot position vector
    p = [xd; yd; zd];

    % Compute joint angles using analytical inverse kinematics
    % This inverts the forward kinematics equations of the leg
    [theta, ok] = IK_leg(p, L, +1);

    % If the position is reachable, send joint angles to the simulator
    if ok
        sim.setJointTargetPosition(j1, theta(1));
        sim.setJointTargetPosition(j2, theta(2));
        sim.setJointTargetPosition(j3, theta(3));
    end

    pause(dt);
    t = t + dt;
end 

% Stop the simulation after the motion is completed
sim.stopSimulation();

%% ================= FORWARD KINEMATICS =================
% This function implements the analytical forward kinematics of one leg.
% It maps joint angles (theta1, theta2, theta3) to foot position (x, y, z).

function p = FK_leg(theta, L)

theta1 = theta(1);   % Coxa angle (yaw)
theta2 = theta(2);   % Femur angle (pitch)
theta3 = theta(3);   % Tibia angle (pitch)

L1 = L(1); 
L2 = L(2); 
L3 = L(3);

% Precompute trigonometric terms
c1 = cos(theta1); 
s1 = sin(theta1);
c2 = cos(theta2);
c23 = cos(theta2+theta3);
s2 = sin(theta2);
s23 = sin(theta2+theta3);

% Horizontal projection of the leg
r = L1 + L2*c2 + L3*c23;

% Cartesian coordinates of the foot
x = c1 * r;
y = s1 * r;
z = L2*s2 + L3*s23;

p = [x; y; z];
end

%% ================= INVERSE KINEMATICS =================
% This function computes joint angles for a desired foot position.
% It is derived by analytically inverting the forward kinematics
% using planar geometry and the law of cosines.

function [theta, ok] = IK_leg(p, L, elbow)

x = p(1); 
y = p(2); 
z = p(3);

L1 = L(1); 
L2 = L(2); 
L3 = L(3);

% Coxa angle from projection on XY plane
theta1 = atan2(y, x);

% Distance from hip joint to foot in the horizontal plane
r = sqrt(x^2 + y^2);
u = r - L1;

% Distance from femur joint to foot
s = sqrt(u^2 + z^2);

% Law of cosines to compute knee angle
cos_t3 = (s^2 - L2^2 - L3^2)/(2*L2*L3);

% Check reachability
if abs(cos_t3) > 1
    ok = false;
    theta = [0;0;0];
    return;
end

% Tibia angle (elbow-up or elbow-down configuration)
theta3 = atan2(elbow*sqrt(1 - cos_t3^2), cos_t3);

% Femur angle using geometric relations
alpha = atan2(z, u);
beta  = atan2(L3*sin(theta3), L2 + L3*cos(theta3));
theta2 = alpha - beta;

theta = [theta1; theta2; theta3];
ok = true;
end
