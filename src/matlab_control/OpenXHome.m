function OpenXHome(JointPubTraj,GripperClient)
%Send robot arm to home position
%   Sends robot arm to 0 rad position with gripper open
    OpenXSendJointCommand(JointPubTraj,[0 0 0 0],2);
    OpenXGripperCMD(GripperClient,"open");
    % block until time finish
    pause(2);
end