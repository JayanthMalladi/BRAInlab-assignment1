%% Connect to CoppeliaSim using RemoteAPI, allowing MATLAB to talk to CoppeliaSim
client = RemoteAPIClient();
sim = client.getObject('sim');

%% get the handle of the hexapod object from the scene tree
hexapodBase = sim.getObject('/hexapod');

%% making the base static to only manipulate the legs
sim.setObjectInt32Param(hexapodBase, sim.shapeintparam_static, 1);

%% Start simulation from MATLAB
sim.startSimulation();
pause(1);

%% get all joint handles
j1 = zeros(6,1);  % coxa joint -> hip yaw
j2 = zeros(6,1);  % femur joint -> hip pitch
j3 = zeros(6,1);  % tibia joint -> knee pitch

for leg = 0:5
    j1(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']']);
    j2(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']/link1Respondable_/joint2_']);
    j3(leg+1) = sim.getObject(['/hexapod/joint1_[' num2str(leg) ']/link1Respondable_/joint2_/link2Respondable_/joint3_']);
end

%% enabling motors
for i = 1:6
    sim.setObjectInt32Param(j1(i), sim.jointintparam_motor_enabled, 1);
    sim.setObjectInt32Param(j2(i), sim.jointintparam_motor_enabled, 1);
    sim.setObjectInt32Param(j3(i), sim.jointintparam_motor_enabled, 1);
    %% set maximum allowed joint speed
    sim.setJointTargetVelocity(j1(i), 10);
    sim.setJointTargetVelocity(j2(i), 10);
    sim.setJointTargetVelocity(j3(i), 10);
    
    %%set max torque(force) -> setJointForce was working in this, but was
    %%showing deprecated in otherss
    sim.setJointForce(j1(i), 50);
    sim.setJointForce(j2(i), 50);
    sim.setJointForce(j3(i), 50);
end

%% MATLAB control loop 
dt = 0.005;   % 200 Hz for a smoother time step and simulation
T  = 10;
t  = 0;

while t < T

    for i = 1:6
        % simple sinusoidal motion of the form Asin(omega*t)
        theta1 = 0 * sin(2*pi*0.5*t);
        theta2 = 0 * sin(2*pi*0.5*t + pi/2);
        theta3 = 0.6 * sin(2*pi*0.5*t + pi);
        
        %send joint position to target controllers
        sim.setJointTargetPosition(j1(i), theta1);
        sim.setJointTargetPosition(j2(i), theta2);
        sim.setJointTargetPosition(j3(i), theta3);
    end

    pause(dt);
    t = t + dt;
end

%% stop simulation from MATLAB
sim.stopSimulation();
