classdef TaskBimanualRigidContraint < Task
    %TASKBIMANUALRIGIDCONTRAINT Track the object pose with both grasp frames.
    %
    % Each arm's tool tracks the corresponding goal pose stored in its PandaArm.

    properties
        robotLeft                     % PandaArm whose tool pose and Jacobian define this task.
        robotRight
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
    end

    methods
        function obj = TaskBimanualRigidContraint(robotLeft, robotRight)
            %TASKBIMANUALRIGIDCONTRAINT Construct a two-arm object-pose tracking task.
            %
            % Inputs:
            %   robotLeft  - Left PandaArm.
            %   robotRight - Right PandaArm.
            if ~isa(robotLeft, 'PandaArm') || ~isa(robotRight, 'PandaArm')
                error('TaskBimanualRigidContraint:InvalidRobot', 'Both robots must be PandaArm handles.');
            end
            
            obj.robotLeft = robotLeft;
            obj.robotRight = robotRight;
            obj.taskName = "bimanual object pose";
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute bounded pose references for both tools.
            %
            % Output:
            %   None. Updates obj.xdotbar in [left pose; right pose] order.
            [leftAngularError, leftLinearError] = CartesianError(obj.robotLeft.wTog, obj.robotLeft.wTt);
            [rightAngularError, rightLinearError] = CartesianError(obj.robotRight.wTog, obj.robotRight.wTt);

            obj.robotLeft.orientationError = leftAngularError;
            obj.robotLeft.positionError = leftLinearError;
            obj.robotRight.orientationError = rightAngularError;
            obj.robotRight.positionError = rightLinearError;

            leftReference = obj.feedbackGain*[leftAngularError; leftLinearError];
            rightReference = obj.feedbackGain*[rightAngularError; rightLinearError];
            leftReference(1:3) = Saturate(leftReference(1:3), obj.maxAngularVelocity);
            leftReference(4:6) = Saturate(leftReference(4:6), obj.maxLinearVelocity);
            rightReference(1:3) = Saturate(rightReference(1:3), obj.maxAngularVelocity);
            rightReference(4:6) = Saturate(rightReference(4:6), obj.maxLinearVelocity);
            obj.xdotbar = [leftReference; rightReference];
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Map each arm's joint velocity to its tool twist.
            %
            % Output: obj.J is a [12x14] block-diagonal Jacobian.
            obj.J = blkdiag(obj.robotLeft.wJt, obj.robotRight.wJt);
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep the twelve-dimensional bimanual pose task active.
            obj.A = eye(12);
        end
    end
end
