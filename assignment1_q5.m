%% ================= CONNECT TO COPPELIASIM =================
% Create RemoteAPI client so that MATLAB can communicate with CoppeliaSim
client = RemoteAPIClient();
sim = client.getObject('sim');

% Get handle of the hexapod base
base = sim.getObject('/hexapod');

% Make the base static so that only the legs move and the body remains fixed
sim.setObjectInt32Param(base, sim.shapeintparam_static, 1);

% Start the simulation from MATLAB
sim.startSimulation();
pause(1);

%% ================= GET JOINT HANDLES (ALL 6 LEGS) =================
% Each leg has three joints:
% j1 -> coxa (hip yaw)
% j2 -> femur (hip pitch)
% j3 -> tibia (knee pitch)

j1 = zeros(6,1);
j2 = zeros(6,1);
j3 = zeros(6,1);

for leg = 0:5
    j1(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']']);
    j2(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']/link1Respondable_/joint2_']);
    j3(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']/link1Respondable_/joint2_/link2Respondable_/joint3_']);
end

%% ================= ENABLE MOTOR MODE =================
% Turn on motor control for all joints so that they can be commanded
for i = 1:6
    sim.setObjectInt32Param(j1(i), sim.jointintparam_motor_enabled, 1);
    sim.setObjectInt32Param(j2(i), sim.jointintparam_motor_enabled, 1);
    sim.setObjectInt32Param(j3(i), sim.jointintparam_motor_enabled, 1);
end

%% ================= PID CONTROLLER GAINS =================
% Same gains are used for all joints and all legs (for simplicity)
Kp = 3;      % Proportional gain
Kd = 0.4;    % Derivative gain
Ki = 0.1;    % Integral gain

% Initialize error memory for each joint of each leg
e_prev1 = zeros(6,1);   % Previous error for joint 1
e_prev2 = zeros(6,1);   % Previous error for joint 2
e_prev3 = zeros(6,1);   % Previous error for joint 3

e_int1  = zeros(6,1);   % Integral of error for joint 1
e_int2  = zeros(6,1);   % Integral of error for joint 2
e_int3  = zeros(6,1);   % Integral of error for joint 3

%% ================= TIME SETTINGS =================
dt = 0.01;   % Control loop time step
t  = 0;      % Initial time
T  = 15;     % Total simulation time

%% ================= MAIN PID CONTROL LOOP =================
while t < T

    for i = 1:6

        % Desired joint trajectories (reference signals)
        theta1_d = 0.4*sin(2*pi*0.4*t);
        theta2_d = 0.6*sin(2*pi*0.4*t + pi/3);
        theta3_d = 0.5*sin(2*pi*0.4*t + pi/2);

        % Current measured joint angles from CoppeliaSim
        theta1 = sim.getJointPosition(j1(i));
        theta2 = sim.getJointPosition(j2(i));
        theta3 = sim.getJointPosition(j3(i));

        % Position errors for each joint
        e1 = theta1_d - theta1;
        e2 = theta2_d - theta2;
        e3 = theta3_d - theta3;

        % Update integral of error
        e_int1(i) = e_int1(i) + e1*dt;
        e_int2(i) = e_int2(i) + e2*dt;
        e_int3(i) = e_int3(i) + e3*dt;

        % Compute derivative of error
        de1 = (e1 - e_prev1(i))/dt;
        de2 = (e2 - e_prev2(i))/dt;
        de3 = (e3 - e_prev3(i))/dt;

        % PID control law for each joint
        u1 = Kp*e1 + Kd*de1 + Ki*e_int1(i);
        u2 = Kp*e2 + Kd*de2 + Ki*e_int2(i);
        u3 = Kp*e3 + Kd*de3 + Ki*e_int3(i);

        % Apply the PID correction by updating the target joint positions
        sim.setJointTargetPosition(j1(i), theta1 + u1);
        sim.setJointTargetPosition(j2(i), theta2 + u2);
        sim.setJointTargetPosition(j3(i), theta3 + u3);

        % Store current errors for next derivative calculation
        e_prev1(i) = e1;
        e_prev2(i) = e2;
        e_prev3(i) = e3;
    end

    pause(dt);
    t = t + dt;
end

%% ================= STOP SIMULATION =================
% Terminate the simulation cleanly from MATLAB
sim.stopSimulation();
    