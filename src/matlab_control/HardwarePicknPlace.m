%% Hardware Pick and Place
%% Gazebo Pick and Place adopting Mohamed's computer vision logic
clc; clear all; close all;
setenv('ROS_DOMAIN_ID','30');
%%
ros2 topic list -t
ros2 node list
%% create publishers and subscribers
setpref('ros2', 'UseSimTime', false);    %do notuse simulation time for ros2 commands
% create MATLAB node
MATLABNode = ros2node("MATLABNode");
% arm controller topics
readjointSub = ros2subscriber(MATLABNode,"/joint_states","sensor_msgs/JointState");
jointrajectoryPub = ros2publisher(MATLABNode,"/arm_controller/joint_trajectory", ...
    "trajectory_msgs/JointTrajectory","Reliability","besteffort");
gripperClient = ros2actionclient(MATLABNode,'/gripper_controller/gripper_cmd','control_msgs/GripperCommand');
waitForServer(gripperClient);
% Camera Topics
%imageSub = ros2subscriber(MATLABNode,'/table_camera/image','sensor_msgs/Image');
%infoSub = ros2subscriber(MATLABNode,'/table_camera/camera_info','sensor_msgs/CameraInfo');
%depimageSub = ros2subscriber(MATLABNode,'/table_camera/depth_image','sensor_msgs/Image');
OpenXHome(jointrajectoryPub,gripperClient);
%% Load manipulator from urdf
l1 = 0.0595; l2 = 0.130; l3 = 0.124; l4 = 0.081; ee_offset = 0.045;
L = [l1 l2 l3 l4 ee_offset];

manipulator = importrobot("open_manipulator_x.urdf","urdf","DataFormat","column");
manipulator.Gravity = [0 0 -9.81];
%% Initialization
stackOrder = ["red","green","yellow","blue"];
% define stack position (z to be incremented)
StackPosition = [0,0.15,0];
% Pitch angle for picking up blocks
PickUpPitch = deg2rad(90);
NoOfStacked  = 0;
PicknPlaceComplete = 0;
% twist parameters
vconst = 0.1; % standard linear velocity
wconst = 1; % standard angular velocity
velocities = [vconst, wconst];
aconst = 0.2; % standard linear acceleration
wdconst = 2; % standard angular acceleration
accelerations = [aconst, wdconst];
zpick = 0.02; % pick up height
zdrop = 0.05; % drop height
zmin = 0.0225; % minimum value for z to avoid floor collision
zhover = 0.15; % hover height
zblock = 0.015;
n = 100; % number of interpolation points for trajectory planning
tol = 0.0025; % postion error tolerance
%% Detect Cubes
[~, BlockXYCam] = readOpenXPoses(2, 1);
t_c = [0.63; 0; 0.075];
t_b = [BlockXYCam.red.x; BlockXYCam.red.y; BlockXYCam.red.z];
R_C_B = [0 0 -1; -1 0 0; 0 1 0];
BlockXYBase = t_c + R_C_B*t_b;

%% Pick and Place loop
%X = vertcat(objects.x);
%Y = vertcat(objects.y);


BlockPositions = BlockXYBase(1:2)';
% target pose defined as [x y z pitch yaw]'
StackPosition(3) = 0;
TargetPose = zeros(5,1);
try
    while PicknPlaceComplete == 0
        fprintf('Returning to Home')
        OpenXHome(jointrajectoryPub,gripperClient);
        if NoOfStacked == 1
            PicknPlaceComplete = 1;
            fprintf("Pick and Place Complete! \n")
            OpenXHome(jointrajectoryPub,gripperClient);
            break;
        end
        TargetBlockXY = BlockPositions(NoOfStacked+1,:);
        fprintf('Hovering over block\n')
        % hover above block position
        % Pass XY position to target pose vector
        TargetPose(1:2) = TargetBlockXY';
        % hover above the block
        TargetPose(3) = zhover;
        % Orient EE to pick up pitch angle
        TargetPose(4) = PickUpPitch;
        % Pass block Yaw to targer pose
        TargetPose(5) = atan2(TargetBlockXY(2),TargetBlockXY(1));
        % move to point using function
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities, ...
            accelerations,manipulator,L,n,tol);
        if ~success
            break;
        end
        % Lower arm to block
        TargetPose(3) = zpick;
        % move to point using function
        fprintf('Lowering Arm\n');
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities*0.3, ...
            accelerations*0.3,manipulator,L,n,tol);
        % Close Gripper
        OpenXGripperCMD(gripperClient,'close');
        % lift Gripper
        TargetPose(3) = zhover;
        % move to joint using function
        fprintf('Raising Arm\n')
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities*0.3, ...
            accelerations*0.3,manipulator,L,n,tol);
    
        % Move to stack position
        % Pass XY values
        TargetPose(1:2) = StackPosition(1:2);
        % Hover over stack
        TargetPose(3) = zhover;
        % Pass stack Yaw
        TargetPose(5) = atan2(StackPosition(2),StackPosition(1));
    
        % move to point using function
        fprintf('Moving to Stack\n')
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities, ...
            accelerations,manipulator,L,n,tol);
        % Lower block to top of stack
        if NoOfStacked == 0
            TargetPose(3) = zmin;
        else
            TargetPose(3) = StackPosition(3) + zdrop;
        end
        % move to point using function
        fprintf('Lowering Arm\n')
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities*0.3, ...
            accelerations*0.3,manipulator,L,n,tol);
        % Drop Block
        OpenXGripperCMD(gripperClient,'open');
        % Increment stack height for next block
        StackPosition(3) = StackPosition(3) + zblock;
        % Lift arm
        TargetPose(3) = zhover;
        % move to point using function
        fprintf('Raising Arm\n')
        success = Move(jointrajectoryPub,readjointSub,TargetPose,velocities*0.3, ...
            accelerations*0.3,manipulator,L,n,tol);
        fprintf('Stack Successful\n')
        % increment stack counter
        NoOfStacked = NoOfStacked +1;
        % loop until all blocks stacked
    end
catch ME
    if strcmp(ME.identifier, 'Motion:Failed')
        fprintf('\nStopping Pick and Place: %s\n', ME.message);
    else
        rethrow(ME); % It was a different error (like a typo), so show it
    end
end

function success = Move(JointTrajPub,readjointSub,EndPose,Velocity,Acceleration,manipulator,L,n,errortol)
    [~,~,~,~,~,success] = OpenXMovePoint2PointJspace(JointTrajPub, ...
        readjointSub,EndPose,Velocity,Acceleration, ...
        manipulator,L,n,errortol);
    % End Process if any error in motion occured
    if ~success
        msg = 'Motion Failed at target [%.2f, %.2f, %.2f]. Terminating loop.';
        error('Motion:Failed', msg, EndPose(1), EndPose(2), EndPose(3));
    end
end