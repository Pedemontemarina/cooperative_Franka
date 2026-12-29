% joint limits 

classdef TaskJointLimits< Task

    properties
        jlmin
        jlmax

        x % joint position
   
        robot
        armID = ""
        feedbackGain = 1         % Proportional gain that converts Cartesian error into a velocity reference [1/s].
        maxLinearVelocity = 0.3  % Maximum absolute component of the linear velocity reference [m/s].
        delta = 0.03
       
 
    end

    methods
        function obj = TaskJointLimits(robot, armID, taskName)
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
           
            obj.x = obj.robot.q; %joint position 

            %non fare niente
            if any(isnan(obj.x))
                obj.xdotbar = zeros(7,1);
                return
            end

            x_bar = zeros(7,1);
            for i = 1:7
                % se sono più vicino al val min 
                if  abs(obj.x(i) - obj.robot.jlmin(i)) < abs(obj.robot.jlmax(i) - obj.x(i))
                    x_bar(i) = obj.robot.jlmin(i) + obj.delta;
                else
                    x_bar(i) = obj.robot.jlmax(i) - obj.delta;

                end
            end
         

            % xdotbar = k(x_bar -x) desired behaviour
            obj.xdotbar = Saturate(obj.feedbackGain*(x_bar- obj.x), obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Build the tool Jacobian for arm and vehicle motion.
          
             if obj.armID == "left"
                obj.J = [eye(7), zeros(7)];
            else
                obj.J = [zeros(7), eye(7)];
            end
           
        end

        function updateActivation(obj)

            obj.x = obj.robot.q;
            a = zeros(7,1);
            l = obj.robot.jlmin(:); %low limit
            h = obj.robot.jlmax(:); %high limit

            for i=1:7
                if isnan(obj.x(i))
                    continue     % task inattivo finché non c'è una misura valida
                end
                
                if abs(obj.x(i) - l(i)) < abs(h(i) - obj.x(i))
                    a(i) = DecreasingBellShapedFunction(obj.robot.jlmin(i), obj.robot.jlmin(i)+obj.delta, 0, 1, obj.x(i));
                else    
                    a(i) = IncreasingBellShapedFunction(obj.robot.jlmax(i) - obj.delta, obj.robot.jlmax(i), 0,1, obj.x(i));
                end
            end
            obj.A = diag(a);
        end
    end
end