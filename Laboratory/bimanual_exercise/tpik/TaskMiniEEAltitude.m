classdef TaskMiniEEAltitude < Task
    %TASKMINIEEALTITUDE Maintain a minimum world-frame altitude for one Panda end effector.
    %
    % This scalar task activates near the minimum altitude and requests upward
    % motion through the end effector's world-frame vertical Jacobian row.

    properties
        robot                     % PandaArm whose end-effector altitude and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Gain converting altitude error into vertical velocity [1/s].
        maxAngularVelocity = 0.3   % Maximum angular-velocity component [rad/s] (not used by this scalar task).
        maxLinearVelocity = 0.3    % Maximum vertical-velocity component [m/s].
        min_ee_relative_altitude = 0.15 % Minimum end-effector world z-coordinate [m].
        ee_relative_altitude       % Current end-effector world z-coordinate [m].
        delta = 0.02               % Altitude activation band [m].
    end

    methods
        function obj = TaskMiniEEAltitude(robot, armID, taskName)
            %TASKMINIEEALTITUDE Construct a minimum-altitude task for one arm.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether the vertical Jacobian row occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskTool:InvalidArmID', 'armID must be either "left" or "right".');
            end
            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Request vertical motion toward the minimum safe altitude.
            %
            % Output: Updates the scalar vertical-velocity reference obj.xdotbar.

            obj.ee_relative_altitude = obj.robot.wTe(3,4);

            obj.xdotbar = obj.feedbackGain*((obj.min_ee_relative_altitude + obj.delta) - obj.ee_relative_altitude);
            obj.xdotbar = Saturate(obj.xdotbar, obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm's vertical Jacobian row.
            %
            % Output: Updates obj.J as a [1x14] row ordered [left arm; right arm].
            if obj.ee_relative_altitude < (obj.min_ee_relative_altitude + obj.delta)
                if obj.armID == "left"
                    obj.J = [obj.robot.wJt(6,1:7) zeros(1,7)];
                else
                    obj.J = [zeros(1,7) obj.robot.wJt(6,1:7)];
                end
            else
                obj.J = zeros(1, numel(obj.robot.q)*2);
            end
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Smoothly activate altitude recovery near the minimum.
            obj.A = DecreasingBellShapedFunction(obj.min_ee_relative_altitude,...
             obj.min_ee_relative_altitude + obj.delta, 0, 1, obj.ee_relative_altitude);
        end
    end
end
