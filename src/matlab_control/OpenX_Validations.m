clear
clc

robot = importrobot("/home/ombook/omx.urdf");
robot.DataFormat = "row";

eeName = "end_effector_link";

node = ros2node("/matlab_omx_reader");
sub = ros2subscriber(node, "/joint_states");

disp("Move the robot manually using teleop.")
disp("MATLAB will print current joints and XYZ.")
disp("Press Ctrl+C to stop.")

while true
    js = receive(sub,5);

    names = string(js.name);
    pos = js.position;

    q = homeConfiguration(robot);

    for i = 1:4
        idx = find(names == "joint" + i);
        q(i) = pos(idx);
    end

    T = getTransform(robot, q, eeName);
    xyz = T(1:3,4)';

    fprintf("\nJoints [rad]:\n")
    fprintf("q1 = %.4f, q2 = %.4f, q3 = %.4f, q4 = %.4f\n", q(1), q(2), q(3), q(4))

    fprintf("End-effector XYZ [m]:\n")
    fprintf("x = %.4f, y = %.4f, z = %.4f\n", xyz(1), xyz(2), xyz(3))

    pause(0.5)
end