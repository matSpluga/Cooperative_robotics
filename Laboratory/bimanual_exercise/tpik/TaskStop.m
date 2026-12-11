classdef TaskStop < Task
    %TASKSTOP Zero-joint-velocity task used by the stop-motion action.
    %
    % The identity Jacobian maps the zero reference to both arms' joint
    % velocities, requesting that all fourteen joints stop.

    properties
        leftRobot                    % Left PandaArm in the bimanual system.
        rightRobot                   % Right PandaArm in the bimanual system.
        feedbackGain = 1             % Unused proportional gain retained from the Cartesian-task template.
        maxAngularVelocity = 0.3     % Unused angular-velocity bound retained from the Cartesian-task template.
        maxLinearVelocity = 0.3      % Unused linear-velocity bound retained from the Cartesian-task template.
    end

    methods
        function obj = TaskStop(leftRobot, rightRobot, taskName)
            %TASKSTOP Construct the two-arm task used in the stop-motion action.
            %
            % Inputs:
            %   leftRobot  - Left PandaArm.
            %   rightRobot - Right PandaArm.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(leftRobot, 'PandaArm') || ~isa(rightRobot, 'PandaArm') 
                error('TaskStop:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            obj.leftRobot = leftRobot;
            obj.rightRobot = rightRobot;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Set the desired velocity of every joint to zero.
            %
            % Output: Updates obj.xdotbar in [left joints; right joints] order [rad/s].
            obj.xdotbar = zeros(14,1);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Map each joint velocity directly to the task space.
            %
            % Output: Sets obj.J to the [14x14] identity matrix.
            obj.J = eye(14);
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Fully activate the fourteen-dimensional task.
            obj.A = eye(14);
        end
    end
end
