function [JointAngle, JointVelocity, JointTorque, Stamp] = OpenXreadjoints(readjointSub)
%Receive joint angles from true manipulator arm
    % reads /joint_states topic to retrieve joint angles, velocities and 
    % torques. Order is: Gripper Joint1, Joint2, Joint3, Joint 4
    msg = receive(readjointSub,1);
    gripperpos = msg.position(1);
    q1 = msg.position(2);
    q2 = msg.position(3);
    q3 = msg.position(4);
    q4 = msg.position(5);
    grippervel = msg.velocity(1);
    qdot1 = msg.velocity(2);
    qdot2 = msg.velocity(3);
    qdot3 = msg.velocity(4);
    qdot4 = msg.velocity(5);
    grippertorque = msg.effort(1);
    qT1 = msg.effort(2);
    qT2 = msg.effort(3);
    qT3 = msg.effort(4);
    qT4 = msg.effort(5);
    Stamp = msg.header.stamp;
    JointAngle = [gripperpos, q1, q2, q3, q4]';
    JointVelocity = [grippervel, qdot1, qdot2, qdot3, qdot4]';
    JointTorque = [grippertorque, qT1, qT2, qT3, qT4]';
    return;
end