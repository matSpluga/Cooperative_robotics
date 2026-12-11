function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
theta = pi;
wTbRight = ...
[cos(theta) -sin(theta) 0  1.06;
 sin(theta) cos(theta)  0 -0.01;
     0          0       1   0;
     0          0       0   1];
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% These initial tool goals are offset from the object center to give the two arms distinct grasp poses.
psi = deg2rad(30);
toolGoalPositionRightArm = [0.56; 0; 0.59];
toolGoalPositionLeftArm =  [0.44; 0; 0.59];
initialToolRotationLeftArm = leftArm.wTt(1:3,1:3);
initialToolRotationRightArm = rightArm.wTt(1:3,1:3);
leftArm.setGoal(objectPosition, objectOrientation, toolGoalPositionLeftArm, initialToolRotationLeftArm*RPYToRotationMatrix(0, psi, 0));
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPositionRightArm, initialToolRotationRightArm*RPYToRotationMatrix(0, psi, 0));

% The object goal is used after the initial approach to define the cooperative transport goal.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;
leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");
leftEEMinAltTask = TaskMiniEEAltitude(leftArm, "left", "left EE minimum altitude");
rightEEMinAltTask = TaskMiniEEAltitude(rightArm, "right", "right EE minimum altitude");
rightJointLimitsTask = TaskJointLimits(rightArm, "right", "right joint limits");
leftJointLimitsTask = TaskJointLimits(leftArm, "left", "left joint limits");
bimanualRigidConstraintTask = TaskRigidConstraint(leftArm, rightArm);
stopTask = TaskStop(leftArm, rightArm, "stop-motion task");


goToObjectTasks = { rightJointLimitsTask, leftJointLimitsTask, rightEEMinAltTask, leftEEMinAltTask, ...
                     leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};

moveObjectTasks = { bimanualRigidConstraintTask, rightJointLimitsTask, leftJointLimitsTask, ...
                    leftEEMinAltTask, rightEEMinAltTask, rightManipulabilityTask, leftManipulabilityTask, ...
                    leftToolTask, rightToolTask };

stopArmsTasks = { leftEEMinAltTask, rightEEMinAltTask, stopTask};

unified_task_list = { bimanualRigidConstraintTask, rightJointLimitsTask, leftJointLimitsTask, rightEEMinAltTask, ...
                    leftEEMinAltTask, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask };

actionManager = ActionManager(bimanualSystem);
actionManager.addUnifyingTaskList(unified_task_list);
actionManager.addAction("go to object", goToObjectTasks);
actionManager.addAction("move the object", moveObjectTasks);
actionManager.addAction("stop the motion", stopArmsTasks);
actionManager.setCurrentAction("go to object");

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectTasks);

%% Run the closed-loop kinematic simulation
endFirstAction = 0;
endSecondAction = 0;

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % Update the active tasks and solve their strict-priority hierarchy.
    q_dot = actionManager.computeICAT(endFirstAction, endSecondAction);

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    relativeRotationLeftArm = initialToolRotationLeftArm'*leftArm.wTt(1:3,1:3);
    relativeRotationRightArm = initialToolRotationRightArm'*rightArm.wTt(1:3,1:3);
    [~, pitchLeftArm, ~] = RotationMatrixToRPY(relativeRotationLeftArm);
    [~, pitchRightArm, ~] = RotationMatrixToRPY(relativeRotationRightArm);
    [~, worldPitchLeftArm, ~] = RotationMatrixToRPY(leftArm.wTt(1:3,1:3));
    [~, worldPitchRightArm, ~] = RotationMatrixToRPY(rightArm.wTt(1:3,1:3));
    goalRotationErrorLeftArm = leftArm.wTg(1:3,1:3)'*leftArm.wTt(1:3,1:3);
    goalRotationErrorRightArm = rightArm.wTg(1:3,1:3)'*rightArm.wTt(1:3,1:3);
    orientationErrorLeftArm = acos(max(-1, min(1, (trace(goalRotationErrorLeftArm) - 1)/2)));
    orientationErrorRightArm = acos(max(-1, min(1, (trace(goalRotationErrorRightArm) - 1)/2)));

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
        fprintf('Left arm tool rotation from initial local frame about Y: %.2f deg (target %.2f)\n', rad2deg(pitchLeftArm), rad2deg(psi));
        fprintf('Right arm tool rotation from initial local frame about Y: %.2f deg (target %.2f)\n', rad2deg(pitchRightArm), rad2deg(psi));
        fprintf('World-frame Euler pitch (left, right): %.2f, %.2f deg\n', rad2deg(worldPitchLeftArm), rad2deg(worldPitchRightArm));
        fprintf('Left arm orientation error from goal: %.2f deg\n', rad2deg(orientationErrorLeftArm));
        fprintf('Right arm orientation error from goal: %.2f deg\n', rad2deg(orientationErrorRightArm));
        fprintf('Right arm tool altitude: %.2f m\n', rightArm.wTt(3,4));
        fprintf('Right arm EE altitude: %.2f m\n', rightArm.wTe(3,4));
        fprintf('Left arm tool altitude: %.2f m\n', leftArm.wTt(3,4));
        fprintf('Left arm EE altitude: %.2f m\n', leftArm.wTe(3,4));
    end

    positionErrorLeftArm = leftArm.wTt(1:3,4) - leftArm.wTg(1:3,4);
    positionErrorRighttArm = rightArm.wTt(1:3,4) - rightArm.wTg(1:3,4);
    orientationErrorLeftArm = RotationMatrixToRPY(leftArm.wTt(1:3,1:3)'*leftArm.wTg(1:3,1:3));
    orientationErrorRightArm = RotationMatrixToRPY(rightArm.wTt(1:3,1:3)'*rightArm.wTg(1:3,1:3));

    if endFirstAction == 0
        if norm(positionErrorLeftArm) < 0.05 && norm(positionErrorRighttArm) < 0.05 && ...
             norm(orientationErrorLeftArm) < deg2rad(1) && norm(orientationErrorRightArm) < deg2rad(1)
            endFirstAction = 1;

            % Computing transforms of center object wrt arms' tools to build Rigid Body Jacobian
            bimanualRigidConstraintTask.computeObjectToolFrme();

            % Updating goals
            ltTo = leftArm.wTt \ leftArm.wTo; % inv(wTt)*wTo = tTw*wTo = tTo
            rtTo = rightArm.wTt \ rightArm.wTo;

            leftArm_wTg = leftArm.wTog / ltTo; % wTog*inv(tTo) = wTog*oTt = wTt(new goal position for the tool)
            rightArm_wTg = rightArm.wTog / rtTo;

            leftArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),leftArm_wTg(1:3,4),leftArm_wTg(1:3,1:3));
            rightArm.setGoal(wTog(1:3,4),wTog(1:3,1:3),rightArm_wTg(1:3,4),rightArm_wTg(1:3,1:3));
            fprintf('End first action.\n');
        end
    elseif endSecondAction == 0
        if norm(positionErrorLeftArm) < 0.02 && norm(positionErrorRighttArm) < 0.02 && ...
            norm(orientationErrorLeftArm) < deg2rad(2) && norm(orientationErrorRightArm) < deg2rad(2)
            endSecondAction = 1;
            fprintf('End second action.\n');
        end
    end

    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
