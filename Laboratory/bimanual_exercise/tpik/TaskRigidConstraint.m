classdef TaskRigidConstraint < Task
    %TASKRIGIDCONSTRAINT Enforce a rigid relationship between the two grasp frames.
    %
    % The object-to-tool transforms are captured at grasp time. The task then
    % uses their relative rigid-body Jacobian to prevent relative tool motion.

    properties
        robotLeft                     % Left PandaArm contributing its tool Jacobian.
        robotRight                    % Right PandaArm contributing its grasp-frame Jacobian.
        feedbackGain = 1           % Reserved proportional gain; the rigid-constraint reference is zero.
        maxAngularVelocity = 0.3   % Reserved angular-velocity bound; not used by this constraint.
        maxLinearVelocity = 0.3    % Reserved linear-velocity bound; not used by this constraint.
        ltTo = eye(4)
        rtTo = eye(4)
    end

    methods
        function obj = TaskRigidConstraint(robotLeft, robotRight)
            %TASKRIGIDCONSTRAINT Construct a two-arm rigid-grasp constraint.
            %
            % Inputs:
            %   robotLeft  - Left PandaArm.
            %   robotRight - Right PandaArm.
            if ~isa(robotLeft, 'PandaArm') || ~isa(robotRight, 'PandaArm')
                error('TaskBimanualRigidContraint:InvalidRobot', 'Both robots must be PandaArm handles.');
            end
            
            obj.robotLeft = robotLeft;
            obj.robotRight = robotRight;
            obj.taskName = "bimanual rigid-grasp constraint";
        end

        function computeObjectToolFrme(obj)
            %COMPUTEOBJECTTOOLFRME Capture each tool-to-object transform at grasp time.
            obj.ltTo = obj.robotLeft.wTt \ obj.robotLeft.wTo; % inv(wTt)*wTo = tTw*wTo = tTo
            obj.rtTo = obj.robotRight.wTt \ obj.robotRight.wTo;
        end

        function updateReference(obj)
            %UPDATEREFERENCE Request zero relative twist to preserve the rigid grasp.
            %
            % Output: Sets the six-dimensional constraint reference to zero.
            obj.xdotbar = 0;
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Map both arms' joint velocities to relative object twist.
            %
            % Output: obj.J is a [6x14] relative rigid-body Jacobian.
            ltBo = [eye(3) zeros(3,3);
                    skew(obj.robotLeft.wTt(1:3,1:3)*obj.ltTo(1:3,4)) eye(3)];
            rtBo = [eye(3) zeros(3,3);
                    skew(obj.robotRight.wTt(1:3,1:3)*obj.rtTo(1:3,4)) eye(3)];

            ltJo = ltBo*obj.robotLeft.wJt;
            rtJo = rtBo*obj.robotRight.wJt;
            obj.J = [ltJo -rtJo];
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep the six-dimensional rigid-grasp constraint active.
            obj.A = eye(6);
        end
    end
end
