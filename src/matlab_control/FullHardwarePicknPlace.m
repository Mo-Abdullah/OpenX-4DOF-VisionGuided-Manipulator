%% Hardware Pick and Place
% OpenManipulator-X real hardware stacking routine.
% Stack priority:
% green -> yellow -> blue -> red
%
% The code reads detected object poses from ROS 2 topics, transforms the
% selected block pose from camera frame to robot base frame, then picks and
% stacks the blocks in the required order.

clc;
clear;
close all;

%% ROS 2 setup

setenv("ROS_DOMAIN_ID","30")
setpref("ros2", "UseSimTime", false)

ros2 topic list -t
ros2 node list

MATLABNode = ros2node("MATLABNode");

%% ROS 2 publishers, subscribers, and action clients

readjointSub = ros2subscriber(MATLABNode, ...
    "/joint_states", ...
    "sensor_msgs/JointState");

jointrajectoryPub = ros2publisher(MATLABNode, ...
    "/arm_controller/joint_trajectory", ...
    "trajectory_msgs/JointTrajectory");

gripperClient = ros2actionclient(MATLABNode, ...
    "/gripper_controller/gripper_cmd", ...
    "control_msgs/GripperCommand");

waitForServer(gripperClient);

%% Move robot to safe home pose

OpenXHome(jointrajectoryPub, gripperClient);

%% Load OpenManipulator-X robot model

urdfPath = "/home/ombook/omx.urdf";

if ~isfile(urdfPath)
    urdfPath = "open_manipulator_x.urdf";
end

manipulator = importrobot(urdfPath);
manipulator.DataFormat = "column";
manipulator.Gravity = [0 0 -9.81];

%% Robot link dimensions

l1 = 0.0595;
l2 = 0.130;
l3 = 0.124;
l4 = 0.081;
ee_offset = 0.045;

L = [l1 l2 l3 l4 ee_offset];

%% Stacking order and stack location

stackOrder = ["green", "yellow", "blue", "red"];

% Stack location in robot base frame [x y z]
StackPosition = [0, -0.1, 0];

NoOfStacked = 0;

%% Motion parameters

PickUpPitch = deg2rad(90);

vconst = 0.1;
wconst = 1;
velocities = [vconst, wconst];

aconst = 0.2;
wdconst = 2;
accelerations = [aconst, wdconst];

% Motion heights
zpick = 0.015;
zdrop = 0.020;
zmin = 0.0225;
zhover = 0.15;
zblock = 0.015;

% Trajectory settings
n = 100;
tol = 0.0025;

%% Detection and camera-to-base transform

% Detection timeout keeps the code from stalling
detectTimeout = 3.00;

% Camera origin expressed in robot base frame
t_c = [0.15; 0.478; 0.08];

% Rotation from camera frame to robot base frame
R_C_B = [ ...
     -1  0    0; ...
      0  0   -1; ...
      0   -1  0];

%% Main pick and place routine

TargetPose = zeros(5,1);

try
    fprintf("\nReturning to Home\n")
    OpenXHome(jointrajectoryPub, gripperClient);

    for k = 1:numel(stackOrder)

        colorName = stackOrder(k);
        colorField = char(colorName);

        fprintf("\nSearching for %s block\n", colorName)

        % Read all object poses without stalling
        [~, poses] = readOpenXPoses(detectTimeout, true);

        % Skip this color if it is not part of the returned structure
        if ~isfield(poses, colorField)
            fprintf("%s field not found. Skipping.\n", colorName)
            continue
        end

        % Skip this color if it was not detected
        if ~poses.(colorField).detected
            fprintf("%s block not detected. Skipping.\n", colorName)
            continue
        end

        %% Convert selected block pose from camera frame to base frame

        t_b = [ ...
            poses.(colorField).x; ...
            poses.(colorField).y; ...
            poses.(colorField).z];

        BlockXYZBase = t_c + R_C_B*t_b;
        TargetBlockXY = BlockXYZBase(1:2)';

        fprintf("\nSelected block: %s\n", colorName)
        fprintf("Base X = %.3f m, Y = %.3f m\n", ...
            TargetBlockXY(1), TargetBlockXY(2))

        %% Return home before each pick

        fprintf("Returning to Home\n")
        OpenXHome(jointrajectoryPub, gripperClient);

        %% Hover above selected block

        TargetPose(1:2) = TargetBlockXY';
        TargetPose(3) = zhover;
        TargetPose(4) = PickUpPitch;
        TargetPose(5) = atan2(TargetBlockXY(2), TargetBlockXY(1));

        fprintf("Hovering over %s block\n", colorName)

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities, ...
            accelerations, manipulator, L, n, tol);

        if ~success
            break
        end

        %% Lower to pick height

        TargetPose(3) = zpick;

        fprintf("Lowering to %s block\n", colorName)

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities*0.3, ...
            accelerations*0.3, manipulator, L, n, tol);

        if ~success
            break
        end

        %% Close gripper and lift block

        fprintf("Closing gripper\n")
        OpenXGripperCMD(gripperClient, "close");

        pause(0.5)

        TargetPose(3) = zhover;

        fprintf("Raising block\n")

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities*0.3, ...
            accelerations*0.3, manipulator, L, n, tol);

        if ~success
            break
        end

        %% Move above stack position

        TargetPose(1:2) = StackPosition(1:2)';
        TargetPose(3) = zhover;
        TargetPose(4) = PickUpPitch;
        TargetPose(5) = atan2(StackPosition(2), StackPosition(1));

        fprintf("Moving to stack position\n")

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities, ...
            accelerations, manipulator, L, n, tol);

        if ~success
            break
        end

        %% Lower block onto stack

        if NoOfStacked == 0
            TargetPose(3) = zmin;
        else
            TargetPose(3) = StackPosition(3) + zdrop;
        end

        fprintf("Lowering block to stack\n")

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities*0.3, ...
            accelerations*0.3, manipulator, L, n, tol);

        if ~success
            break
        end

        %% Open gripper and release block

        fprintf("Opening gripper\n")
        OpenXGripperCMD(gripperClient, "open");

        pause(0.5)

        %% Update stack height

        StackPosition(3) = StackPosition(3) + zblock;
        NoOfStacked = NoOfStacked + 1;

        %% Raise arm after release

        TargetPose(3) = zhover;

        fprintf("Raising arm\n")

        success = Move(jointrajectoryPub, readjointSub, TargetPose, velocities*0.3, ...
            accelerations*0.3, manipulator, L, n, tol);

        if ~success
            break
        end

        fprintf("%s stacked successfully\n", colorName)
    end

    %% Finish routine

    fprintf("\nStacking routine finished.\n")
    fprintf("Total stacked blocks: %d\n", NoOfStacked)

    OpenXHome(jointrajectoryPub, gripperClient);

catch ME

    %% Safe stop on motion failure

    if strcmp(ME.identifier, "Motion:Failed")
        fprintf("\nStopping Pick and Place: %s\n", ME.message);
        OpenXHome(jointrajectoryPub, gripperClient);
    else
        rethrow(ME);
    end
end

%% Local motion wrapper

function success = Move(JointTrajPub, readjointSub, EndPose, Velocity, Acceleration, manipulator, L, n, errortol)

% This function calls the existing point-to-point joint-space motion planner.
% If motion fails, it throws an error and stops the stacking loop safely.

[~,~,~,~,~,success] = OpenXMovePoint2PointJspace(JointTrajPub, ...
    readjointSub, EndPose, Velocity, Acceleration, ...
    manipulator, L, n, errortol);

if ~success
    msg = "Motion Failed at target [%.2f, %.2f, %.2f]. Terminating loop.";
    error("Motion:Failed", msg, EndPose(1), EndPose(2), EndPose(3));
end

end