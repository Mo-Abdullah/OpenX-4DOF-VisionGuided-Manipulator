function [s,sd,sdd,q,qdot,tspan,success]=OpenXMovePoint2Point(JointTrajPub,readjointSub,EndPose,Velocity,Acceleration,manipulator,L,n,errortol)
%Generate and execute trapezoidal trajectory from start pose to end pose.
%Applied to OpenManipulatorX hardware
%   Pose defined as [x y z pitch yaw]'
%   Velocity and Acceleration vectors are 2x1 with the first element being
%   linear and the other angular
%   manipulator is the rigidbodytree model of the robot arm
%   JointTrajPub is the publisher to /arm_controller/joint_trajectory
%   readjointSub is the subscriber to /joint_states
%   L are the link lengths and n is the number of points for interpolation
%   errortol is the error tolerance for the final position (orientation
%   error is disregarded since angle error increases when the arm tries to
%   reach points near the end of the workspace)
    setpref('ros2', 'UseSimTime', false);
    limits = [-2.82, 2.82;-1.79, 1.5;-1.8, 1.1;-1.65, 2];
     % Find the joint space start and end
    [QStartReading, ~, ~, ~] = OpenXreadjoints(readjointSub);
    qStart = QStartReading(2:5);
    StartTform = getTransform(manipulator,[qStart;0;0],"end_effector_link");
    StartPos = tform2trvec(StartTform);
    StartQuat = tform2quat(StartTform);
    StartEul = quat2eul(StartQuat,"ZYX");
    StartPose = [StartPos' ; StartEul(2); StartEul(1)];
    % ensure that start and end poses are column vectors
    EndPose = EndPose(:);
    success = 0;
    % calculate end time based on velocity and acceleration
    vconst = Velocity(1); wconst = Velocity(2);
    aconst = Acceleration(1); wdconst = Acceleration(2);
    displacements = abs(EndPose - StartPose);
    T_lin = max(displacements(1:3)/vconst + vconst/aconst);
    T_ang = max(displacements(4:5)/wconst + wconst/wdconst);
    T = max(T_lin, T_ang);
    % generate trajectory
    [s,sd,sdd,tspan] = trapveltraj([StartPose, EndPose],n,"EndTime",T);
    numofpoints = size(s,2);
    %collisionDetected = false;
    % convert to joint angles
    q = zeros(6,numofpoints); qdot = q;
    for i = 1:numofpoints
    q(1:4,i) = OpenXinvKine(s(1:4,i),L,1);
    % clamp to joint limits
    for k = 1:4
        q(k,i)=max(min(q(k,i),limits(k,2)),limits(k,1));
    end
    q(5:6,i) = [0;0]; % set gripper joint angles to zero
    % OpenXInvKine returns NaNs for positions that are out of reach. If any
    % unreachable position or self collision is detected abort trajectory
    % generation
        if any(isnan(q(:,i)))
            break;
    % collision check disabled for now since URDF collision checking is
    % unreliable
        %elseif checkCollision(manipulator, q(:,i))
            %collisionDetected = true;
            %break; 
        end
    % calculate the joint velocities using the jacobian
    Jcurr = manipulator.geometricJacobian(q(:,i),"end_effector_link");
    % reduce jacobian to only xyz and pitch and yawtwist and remove q5dot 
    % since it is not relevant to the motion
    Jreduced = Jcurr([2 3 4 5 6],1:4);
    % DLS Method of calculating velocities to reduce effect of
    % singularities
    lambda = 0.1; % Damping factor
    qdot(1:4,i) = (Jreduced' * Jreduced + lambda^2 * eye(4)) \ (Jreduced' * [sd(4,i); sd(5,i); sd(1:3,i)]);
    qdot(5:6,i) = [0;0];
    end
    % abort trajectory if unreachable or self collision
    if any(isnan(q),"all")
        fprintf("Error | Trajectory Contains Unreachable Points.")
        s = 0; sd = 0; sdd = 0; tspan = 0;
        return;
    end
    % adjust end pose to achievable final pose in case target position lies
    % on the boundary solution
    AchievableTform = getTransform(manipulator,[q(1:4,end);0;0],"end_effector_link");
    AchievablePos = tform2trvec(AchievableTform);
    AchievableQuat = tform2quat(AchievableTform);
    AchievableEul = quat2eul(AchievableQuat,"ZYX");
    AchievablePitch = AchievableEul(2);
    AchievableYaw = AchievableEul(1);
    EndPose = [AchievablePos'; AchievablePitch; AchievableYaw];
 
    % start and end velocities must be zero for gazebo sim
    qdot(:,1) = zeros(6,1);
    qdot(:,end) = zeros(6,1);

     % send to robot arm
    OpenXFollowQtraj(JointTrajPub,q(1:4,:),qdot(1:4,:),tspan);
    % block MATLAB until position is achieved
    MotionComplete = 0;
    % safety timeout
    timeoutLimit = T + 5; 
    startTime = tic;
    while MotionComplete == 0
        if toc(startTime) > timeoutLimit
            warning("Motion Timed Out. Target may be unreachable or Gazebo stalled.");
            break; % Exit the while loop
        end
        [actualq,~,~,~] = OpenXreadjoints(readjointSub);
        Tform = getTransform(manipulator,[actualq(2:5);0;0],'end_effector_link');
        PosError = norm(EndPose(1:3) - Tform(1:3,4));
        if PosError <= errortol
            MotionComplete = 1;
            success = 1;
        end
        pause(0.05)
    end
    return;
end