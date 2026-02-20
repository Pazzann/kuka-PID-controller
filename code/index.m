% import library
addpath('....\MATLAB\packages\mr')
% if set to on, matlab will crush because of the warnings in the terminal
% produced by JacobianBody function
warning("off","all")
% input zone


% 13-vector [chassis phi, chassis x, chassis y, J1, J2, J3, J4, J5, W1, W2, W3, W4, gripper state]
%InitialYouBotConfig = [ 0 0 0 0 0 0 0 0 0 0 0 0 0]
InitialYouBotConfig = [pi/3,-0.4,-0.4,0,0,-1.0,-1.6,0,0,0,0,0,0];
% 9vector [u1, u2, u3, u4, j1, j2, j3, j4, j5] 
% it doesn't affect anything at this point)
InitialVelocities = [0 0 0 0 0 0 0 0 0];


% SE(3) default config test
%{
Tcubeinitial = [
    1 0 0 1;
    0 1 0 0;
    0 0 1 0.025;
    0 0 0 1];

Tcubefinal = [
    0 1 0 0;
    -1 0 0 -1;
    0 0 1 0.025;
    0 0 0 1];
%}



% initial config of the frame
Tse = [ 0 0 1 0;
        0 1 0 0;
        -1 0 0 0.5;
        0 0 0 1
        ];


Tsb = [cos(InitialYouBotConfig(1)), -sin(InitialYouBotConfig(1)),0,InitialYouBotConfig(2);
       sin(InitialYouBotConfig(1)), cos(InitialYouBotConfig(1)),0,InitialYouBotConfig(3);
       0, 0, 1, 0.0963;
       0, 0, 0, 1
];
% initial test values

%{
Tseabovecube = [
    0 0 1 0.8;
    0 1 0 0;
    -1 0 0 0.3;
    0 0 0 1];


Tsecubepickup = [
    -0.7071 0 0.7071 1;
    0 1 0 0;
    -0.7071 0 -0.7071 0.025;
    0 0 0 1];

Tsecubeputdown = [
    0 1 0 0;
    0.7071 0 -0.7071 -1;
    -0.7071 0 -0.7071 0.025;
    0 0 0 1];


Tseabovecubeputdown = [
    0 1 0 0;
    0 0 -1 -0.8;
    -1 0 0 0.3;
    0 0 0 1];

%}


%new Task replacements

Tcubeinitial = [
    0 1 0 1;
    1 0 0 0.5;
    0 0 1 0.025;
    0 0 0 1];

Tcubefinal = [
    0 1 0 1;
    -1 0 0 -1;
    0 0 1 0.025;
    0 0 0 1];


Tseabovecube = [
    0 -1 0 1;
    0 0 1 0.5;
    -1 0 0 0.3;
    0 0 0 1];



Tsecubepickup = [
    0 -1 0 1;
    -0.7071 0 0.7071 0.5;
    -0.7071 0 -0.7071 0.025;
    0 0 0 1];

Tsecubeputdown = [
    0 1 0 1;
    0.7071 0 -0.7071 -1;
    -0.7071 0 -0.7071 0.025;
    0 0 0 1];


Tseabovecubeputdown = [
    0 1 0 1;
    0 0 -1 -0.8;
    -1 0 0 0.3;
    0 0 0 1];





% constant parameters of the system
Tb0 = [1 0 0 0.1662;
        0 1 0 0;
        0 0 1 0.0026;
        0 0 0 1];

M0e = [1 0 0 0.033;
        0 1 0 0;
        0 0 1 0.6546;
        0 0 0 1];

Blist = [ 0 0 1 0 0.033 0;
        0 -1 0 -0.5076 0 0;
        0 -1 0 -0.3526 0 0;
        0 -1 0 -0.2176 0 0;
        0 0 1 0 0 0]';

pinvlimits = 1e-2;

k = 1;

r= 0.0475;
l = 0.47/2;
w = 0.3/2;
H = (1/r) * [-l-w, 1, -1;
            l+w, 1, 1;
            l+w, 1, -1;
            -l-w, 1, 1];

Hpseud = pinv(H,pinvlimits);

maxV = 4;
dt = 0.01;

%overshoot
%Kp = 2*eye(6,6);
%Ki = 0.1*eye(6,6);

%best
%Kp = 10*eye(6,6);
%Ki = 0.1*eye(6,6);

%new Task
Kp = 5*eye(6,6);
Ki = 0*eye(6,6);


% create instance of a robot
robot = Kuka(InitialYouBotConfig, InitialVelocities, maxV, Hpseud, Blist, Tb0, M0e, Kp, Ki, pinvlimits);

% Path assignment blocks of code

%{
robot = robot.addToPath(Tse, Tseabovecube, 15, dt, k, 0);
robot = robot.addToPath(Tseabovecube, Tsecubepickup, 3,dt,k,0);
robot = robot.addToPath(Tsecubepickup,Tsecubepickup,3,dt,k,1);
robot = robot.addToPath(Tsecubepickup, Tseabovecube, 3, dt,k,1);
robot = robot.addToPath(Tseabovecube, Tseabovecubeputdown, 8,dt,k,1);
robot = robot.addToPath(Tseabovecubeputdown, Tsecubeputdown, 3,dt,k,1);
robot = robot.addToPath(Tsecubeputdown, Tsecubeputdown, 3, dt, k, 0);
robot = robot.addToPath(Tsecubeputdown, Tseabovecubeputdown, 3, dt, k, 0);
robot = robot.addToPath(Tseabovecubeputdown, Tse, 10, dt,k, 0);
%}

% new task needs more time idk why

robot = robot.addToPath(Tse, Tseabovecube, 20, dt, k, 0);
robot = robot.addToPath(Tseabovecube, Tsecubepickup, 10,dt,k,0);
robot = robot.addToPath(Tsecubepickup,Tsecubepickup,1,dt,k,1);
robot = robot.addToPath(Tsecubepickup, Tseabovecube, 10, dt,k,1);
robot = robot.addToPath(Tseabovecube, Tseabovecubeputdown, 30,dt,k,1);
robot = robot.addToPath(Tseabovecubeputdown, Tsecubeputdown, 10,dt,k,1);
robot = robot.addToPath(Tsecubeputdown, Tsecubeputdown, 1, dt, k, 0);
robot = robot.addToPath(Tsecubeputdown, Tseabovecubeputdown, 10, dt, k, 0);
robot = robot.addToPath(Tseabovecubeputdown, Tse, 30, dt,k, 0);

%alt path for the initial task(if someone wants to play with it lmao)
%{
robot = robot.addToPath(Tse, Tsecubepickup, 20, dt, k, 0);
robot = robot.addToPath(Tsecubepickup,Tsecubepickup,3,dt,k,1);
robot = robot.addToPath(Tsecubepickup, Tsecubeputdown, 10, dt,k,1);
robot = robot.addToPath(Tsecubeputdown, Tsecubeputdown, 3, dt, k, 0);
robot = robot.addToPath(Tsecubeputdown, Tseabovecubeputdown, 3, dt, k, 0);
robot = robot.addToPath(Tseabovecubeputdown, Tse, 10, dt,k, 0);
%}


% history of the positions
history = zeros(round(robot.TotalPathTime/dt),13);
robot.ErrorTwistHistory = zeros(round(robot.TotalPathTime/dt),6);



%Actual ineration through the path with feedback control
for i=dt:dt:robot.TotalPathTime-2*dt
    % get velocities from feedback function
    robot = robot.feedforwardControl(i,dt, 1);
    % iterate by dt
    robot = robot.EulerStep(dt);
    %update grip state
    robot.Config(13) = robot.Path(round(i/dt), 13);
    %update history
    history(round(i/dt), :) = robot.Config;
end


% output zone
disp("writing position .csv")
writematrix(history, "output.csv")
disp("writing error .csv")
writematrix(robot.ErrorTwistHistory,"erroroutput.csv")

%plot xerr
disp("creating plot of error")
plot(robot.ErrorTwistHistory(:,1)')
hold on
plot(robot.ErrorTwistHistory(:,2)')
plot(robot.ErrorTwistHistory(:,3)')
plot(robot.ErrorTwistHistory(:,4)')
plot(robot.ErrorTwistHistory(:,5)')
plot(robot.ErrorTwistHistory(:,6)')
hold off
legend('wx', 'wy','wz','vx','vy','vz')
title('Xerr');
