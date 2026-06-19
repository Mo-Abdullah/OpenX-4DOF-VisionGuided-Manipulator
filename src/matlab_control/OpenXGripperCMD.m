function [resultmsg,success,status] = OpenXGripperCMD(GripperClient,state)
%Command the openXmanipulator gripper
%   Input is the action client of the gripper
grippermsg = ros2message(GripperClient);
grippermsg.command.max_effort = -1;
if strcmpi(state,"open")
    targetpos = 0;
elseif strcmpi(state,"close")
    targetpos = 0.02;
else
    warning("State must be 'open' or 'close' \n")
    success = 0;
    return;
end
grippermsg.command.position = targetpos;
goalHandle = sendGoal(GripperClient,grippermsg);
resultmsg = getResult(GripperClient,goalHandle);
status = getStatus(GripperClient,goalHandle);
    if status == 4 
        % Status 4: Succeeded (Reached goal without hitting anything. E.g., opening)
        fprintf('Movement complete. Reached target position.\n');
        success = 1;
        
    elseif status == 6 && resultmsg.stalled == 1
        % Status 6 (Aborted) + Stalled (Successful grasp)
        fprintf('Object grasped! (Jaws stalled at position: %.4f)\n', resultmsg.position);
        success = 1;
        
    else
        % Actual failures (e.g., communication loss, hardware fault)
        fprintf('FAILED. Action status code: %d\n', status);
        success = 0;
    end
end