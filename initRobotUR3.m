function [robot, ik, weights, endEffector] = initRobotUR3()
    robot = loadrobot('universalUR3','DataFormat', 'row');
    % aggiunta gripper
    gripper = rigidBody('gripper');
    tform = trvec2tform([0, 0.0, 0.1442]); 
    gripperJoint = rigidBodyJoint('gripper_fixed', 'fixed');
    setFixedTransform(gripper.Joint, tform);
    addBody(robot, gripper, 'tool0');
    % rimuove limiti writst_3_joint
    j = robot.Bodies{8}.Joint;
        if strcmp(j.Type, 'revolute')
            j.PositionLimits = [-inf, inf];
        end
    % for i = 1:robot.NumBodies
    %     j = robot.Bodies{i}.Joint;
    %     if strcmp(j.Type, 'revolute')
    %         j.PositionLimits = [-inf, inf];
    %     end
    % end
    % IK
    ik = inverseKinematics("RigidBodyTree",robot,"SolverAlgorithm","LevenbergMarquardt");
    % ik.SolverParameters.MaxIterations = 2000;
    % ik.SolverParameters.GradientTolerance = 1e-6;  % opzionale
    % ik.SolverParameters.SolutionTolerance = 1e-6;  % opzionale
    weights = [1 1 1 1 1 1];
    endEffector = robot.BodyNames{end};
end
