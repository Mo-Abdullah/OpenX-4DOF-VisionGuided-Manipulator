function poses = readOpenXPoses(timeoutSec, doPrint)

if nargin < 1
    timeoutSec = 1.0;
end

if nargin < 2
    doPrint = true;
end

persistent node subs names topics

if isempty(node)
    setenv("ROS_DOMAIN_ID","0")

    node = ros2node("/matlab_openx_pose_reader",0);

    topics = {
        "/openx/color/red/pose",          "red"
        "/openx/color/green/pose",        "green"
        "/openx/color/yellow/pose",       "yellow"
        "/openx/color/blue/pose",         "blue"
        "/openx/yolo/bottle/pose",        "bottle"
        "/openx/yolo/cup/pose",           "cup"
        "/openx/yolo/mobile_phone/pose",  "mobile"
    };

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

t0 = tic;

while toc(t0) < timeoutSec
    for i = 1:numel(names)
        try
            msg = receive(subs{i},0.02);

            name = names{i};

            poses.(name).detected = true;
            poses.(name).x = msg.pose.position.x;
            poses.(name).y = msg.pose.position.y;
            poses.(name).z = msg.pose.position.z;
            poses.(name).frame = string(msg.header.frame_id);
        catch
        end
    end
end

if doPrint
    clc
    fprintf("OpenX detected poses\n")
    fprintf("Timeout: %.2f s\n\n", timeoutSec)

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
        fprintf("No object detected within %.2f seconds.\n", timeoutSec)
    end
end

end