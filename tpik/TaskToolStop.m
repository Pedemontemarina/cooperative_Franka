classdef TaskToolStop < Task
    properties
        robot
        armID = ""
    end

    methods
        function obj = TaskToolStop(robot, armID, taskName)
            if ~isa(robot, 'PandaArm')
                error('TaskToolStop:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskToolStop:InvalidArmID', 'armID must be either "left" or "right".');
            end
            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            obj.xdotbar = zeros(7,1);
        end

        function updateJacobian(obj)
            if obj.armID == "left"
                obj.J = [eye(7), zeros(7,7)];
            else
                obj.J = [zeros(7,7), eye(7)];
            end
        end

        function updateActivation(obj)
            obj.A = eye(7);
        end
    end
end