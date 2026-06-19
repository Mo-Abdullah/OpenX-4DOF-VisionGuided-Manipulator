function OpenXFollowQtraj(JointPublisher,qtraj,qdottraj,trajtime)
%Send Joint Space Trajectory to OpenManipulatorX arm
%   Send full joint space trajectory (position,velocity,time at each point)
    limits = [-2.82, 2.82;-1.79, 1.5;-1.8, 1.3;-1.79, 2];
    setpref('ros2', 'UseSimTime', false);
    [~, n] = size(qtraj);
    jointnames = {'joint1','joint2','joint3','joint4'};
    sendjointmsg = ros2message("trajectory_msgs/JointTrajectory");
    sendjointmsg.joint_names = jointnames;
    for i=1:n
        % clamp to joint limits
        qcurr = qtraj(:,i);
        for k = 1:4
            qcurr(k)=max(min(qcurr(k),limits(k,2)),limits(k,1));
        end
        point = ros2message("trajectory_msgs/JointTrajectoryPoint");
        point.positions = [qcurr(1), qcurr(2), qcurr(3), qcurr(4)]'; 
        point.velocities = [qdottraj(1,i), qdottraj(2,i), qdottraj(3,i), qdottraj(4,i)]';
        point.accelerations = [];
        point.effort = [];
        point.time_from_start = ros2duration(trajtime(i)); 
        sendjointmsg.points(i) = point;
    end
    sendjointmsg.header.frame_id = 'base_link';
    send(JointPublisher,sendjointmsg);
    return;
end