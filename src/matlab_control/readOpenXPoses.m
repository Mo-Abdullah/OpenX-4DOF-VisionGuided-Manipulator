function [obj, poses] = readOpenXPoses(timeoutSec, doPrint)

if nargin < 1
    timeoutSec = 1.0;
end

if nargin < 2
    doPrint = true;
end

persistent node subs names topics priority

if isempty(node)
    setenv("ROS_DOMAIN_ID","0")

    node = ros2node("/matlab_openx_pose_reader",0);

    topics = {
        "/openx/color/green/pose",        "green"
        "/openx/color/yellow/pose",       "yellow"
        "/openx/color/blue/pose",         "blue"
        "/openx/color/red/pose",          "red"
        "/openx/yolo/bottle/pose",        "bottle"
        "/openx/yolo/cup/pose",           "cup"
        "/openx/yolo/mobile_phone/pose",  "mobile"
    };

    priority = ["green","yellow","blue","red"];

    names = topics(:,2);
    subs = cell(size(topics,1),1);

    for i = 1:size(topics,1)
        subs{i} = ros2subscriber(node,topics{i,1},"geometry_msgs/PoseStamped");
    end
end

poses = struct();

for i = 1:numel(names)
    name = names{i};

    poses.(name).detected = false;
    poses.(name).x = NaN;
    poses.(name).y = NaN;
    poses.(name).z = NaN;
    poses.(name).frame = "";
end

obj.detected = false;
obj.name = "";
obj.x = NaN;
obj.y = NaN;
obj.z = NaN;
obj.frame = "";

t0 = tic;

while toc(t0) < timeoutSec
    for i = 1:numel(names)
        try
            msg = receive(subs{i},0.001);

            name = names{i};

            poses.(name).detected = true;
            poses.(name).x = msg.pose.position.x;
            poses.(name).y = msg.pose.position.y;
            poses.(name).z = msg.pose.position.z;
            poses.(name).frame = string(msg.header.frame_id);

            if name == "green"
                obj = poses.green;
                obj.name = "green";
                printResult(obj, poses, names, timeoutSec, doPrint)
                return
            end
        catch
        end
    end
end

for k = 1:numel(priority)
    name = priority(k);

    if poses.(name).detected
        obj = poses.(name);
        obj.name = name;
        break
    end
end

printResult(obj, poses, names, timeoutSec, doPrint)

end

function printResult(obj, poses, names, timeoutSec, doPrint)

if ~doPrint
    return
end

clc
fprintf("OpenX detected poses\n")
fprintf("Timeout: %.2f s\n\n", timeoutSec)

if obj.detected
    fprintf("Selected object: %s\n", obj.name)
    fprintf("X = %+7.2f cm   Y = %+7.2f cm   Z = %+7.2f cm\n\n", ...
        100*obj.x, 100*obj.y, 100*obj.z);
else
    fprintf("No priority object detected within %.2f seconds.\n\n", timeoutSec)
end

fprintf("All detected objects:\n")

foundAny = false;

for i = 1:numel(names)
    name = names{i};

    if poses.(name).detected
        foundAny = true;

        fprintf("%-10s  X = %+7.2f cm   Y = %+7.2f cm   Z = %+7.2f cm\n", ...
            name, ...
            100*poses.(name).x, ...
            100*poses.(name).y, ...
            100*poses.(name).z);
    end
end

if ~foundAny
    fprintf("None\n")
end

end