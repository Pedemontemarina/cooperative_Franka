% altitude scalar value along the world z direction
% x = a = Ko(Ptool - Ground)
% x_dot = Ko' * Vtool = [0 0 1]* Vtool/w in w frame

classdef TaskminAlt< Task

    properties
        x
        robot
        armID = ""
        feedbackGain = 1         % Proportional gain that converts Cartesian error into a velocity reference [1/s].
        maxLinearVelocity = 0.3  % Maximum absolute component of the linear velocity reference [m/s].
        delta = 0.03
        a_min = 0.15             %15 cm
 
    end

    methods
        function obj = TaskminAlt(robot, armID, taskName)
            %Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            
            if ~isa(robot, 'PandaArm')
                error('TaskMinAlt:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskMinAlt:InvalidArmID', 'armID must be either "left" or "right".');
            end

            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
          end

        function updateReference(obj)
            %UPDATEREFERENCE Build a bounded Cartesian feedback velocity.
           
            obj.x = obj.robot.wTt(3,4); % z component of tool position

            %non fare niente
            if isnan(obj.x)
                obj.xdotbar = 0;
                return
            end

            x_bar = obj.a_min + obj.delta;

            % xdotbar = k(x_bar -x) desired behaviour
            obj.xdotbar = Saturate(obj.feedbackGain*(x_bar- obj.x), obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Build the tool Jacobian for arm and vehicle motion.
            %Xdot = K0' Vtool/w = [0 0 1]*Jtool/lin * qdot = 
            % [0 0 1]*[zero(3), eye(3)]* Jtool *qdot
            if obj.armID == "left"
                obj.J = [0 0 1]*[zeros(3), eye(3)]*[obj.robot.wJt, zeros(6,7)];
            else
                obj.J = [0 0 1]*[zeros(3), eye(3)]*[zeros(6,7), obj.robot.wJt];
            end
         
           
        end

        function updateActivation(obj)
          
            obj.x = obj.robot.wTt(3,4);
            if isnan(obj.x)
                obj.A = 0;     % task inattivo finché non c'è una misura valida
            
            else
                obj.A = DecreasingBellShapedFunction(obj.a_min, obj.a_min+obj.delta, 0, 1, obj.x);
            end
        end
    end
end