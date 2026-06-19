function OpenXSendJointCommand(JointPublisher,q,TravelTime)
%Send Joint Command to real OpenManipulatorX
    % sends joint angles to joints 1:4 of the manipulator (the joints
    % responsible for end effector positon)
    % TravelTime in seconds
    limits = [-2.82, 2.82;-1.79, 1.5;-1.8, 1.1;-1.65, 2];
    % clamp command to joint angle limits (with a buffer for safety)
    for i = 1:length(q)
        q(i)=max(min(q(i),limits(i,2)),limits(i,1));
    end
    setpref('ros2', 'UseSimTime', false);    %hardware has no internal clock
    jointnames = {'joint1','joint2','joint3','joint4'};
    sendjointmsg = ros2message("trajectory_msgs/JointTrajectory");
    sendjointmsg.joint_names = jointnames;
    point = ros2message("trajectory_msgs/JointTrajectoryPoint");
    point.positions = [q(1), q(2), q(3), q(4)]'; 
    point.velocities = [];
    point.accelerations = [];
    point.effort = [];
    point.time_from_start = ros2duration(TravelTime); 
    sendjointmsg.points = point;
    sendjointmsg.header.frame_id = 'base_link';
    send(JointPublisher,sendjointmsg);
    return;
end