function qsol = OpenXinvKine(target, L, config)
    % Function works when wrist position is within reach of links 2 and 3
    % otherwise the end effector position will be coupled to the pitch
    % angle and they can no longer be decoupled for a solution
    % pitch angle and reach are coupled since the arm does not have a proper
    % wrist 
    % Be careful of collision and other joint angle restraints for the real arm
    % target = [x y z pitch (radians)]
    % L = [l1 l2 l3 l4 ee_offset]
    % config = 1 for elbow up, -1 for elbow down
    x = target(1); y = target(2); z = target(3); pitch = target(4);
    q1 = atan2(y, x); 
    % Project to the Plane
    % robot base axis is shifted slightly from the world frame
    r = sqrt(x^2 + y^2) - 0.012;
    zeff = z - L(1);
    Leff = L(4) + L(5);
    % Wrist Position
    Wr = r - Leff*cos(pitch);
    Wz = zeff + Leff*sin(pitch);
    W = sqrt(Wr^2 + Wz^2);
    if W > L(2) + L(3) % Wrist position outside of geometric solution limits
        % assume the boundary solution to minimize error
        w = L(2) + L(3);
        q3 = 0;
        d = sqrt(r^2 + zeff^2);
        if d > L(2) + L(3) + L(4) + L(5)
            % position lies outside of full extension
            fprintf("Position is unreachable \n")
            qsol = NaN(4,1);
            return;
        end
        q4 = config*acos((d^2 - w^2 - Leff^2)/(2*w*Leff));
        alpha = atan2(zeff,r);
        Beta = acos((w^2+d^2-Leff^2)/(2*w*d));
        if q4 > 0 % elbow up
            q2 = -(alpha + Beta);
        else
            q2 = Beta - alpha;
        end
    else
        % solve for joint angles
        Cq3 = (W^2 - L(2)^2 - L(3)^2)/(2*L(2)*L(3));
        q3 = config*acos(min(max(Cq3,-1),1));
        alpha = atan2(Wz,Wr);
        Beta = acos((L(2)^2 + W^2 - L(3)^2)/(2*L(2)*W));
        if q3 > 0 %elbow up
            q2 = -(alpha + Beta);
        else
            q2 = Beta - alpha;
        end
    end
    % IK solution assumes links 2,3 and 4 are parralel to the xy plane at 0
    % rad. In reality 0 rad position has link 2 vertically up and links 3
    % and 4 perpendicular to link 2. Shift solution appropriately
    % The physical link 2 is NOT perfectly vertical at 0 rad, it has a 10.62 degree slant.
    gamma = atan2(0.024, 0.128);
    % Shift solution appropriately, accounting for the slant
    q2 = q2 + (pi/2 - gamma);
    q3 = q3 - (pi/2 - gamma);
    q4 = pitch - q3 - q2;
    qsol = [q1 q2 q3 q4]';
end

