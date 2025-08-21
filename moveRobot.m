function qSol = moveRobot(tStart, tEnd, dt, Tstart, Tend, ik, endEffector, weights, qInit, q6override)
    tVec = tStart+dt : dt : tEnd;
    [Ttraj, ~, ~] = transformtraj(Tstart, Tend, [tStart, tEnd], tVec);
    qSol = zeros(length(tVec), numel(qInit));

    % compute the inverse kinematics for all poses
    for i = 1:length(tVec)
        [qSol_i, ~] = ik(endEffector, Ttraj(:,:,i), weights, qInit);
        if nargin >= 10 && ~isempty(q6override)
            qSol_i(6) = q6override(i);
        end
        qSol(i,:) = qSol_i;
        qInit = qSol_i;
    end

    % % Solve IK only for start and end pose
    % q0 = ik(endEffector, Tstart, weights, qSol(1,:));
    % q1 = ik(endEffector, Tend, weights, qSol(end,:)); % use q0 as guess for smoother motion
    % % Joint-space interpolation
    % [qMat, ~, ~] = cubicpolytraj([q0' q1'], [tStart tEnd], tVec);
    % 
    % % Transpose to match expected output format
    % qSol = qMat';
    % 
    % % Apply q6 override if provided
    % if nargin >= 10 && ~isempty(q6override)
    %     qSol(:,6) = q6override(:);
    % end
    

end