classdef TaskBimanualRigidConstraint < Task
    properties
        robotL          % PandaArm sinistro
        robotR          % PandaArm destro
        tTo_L = []      % trasformazione costante tool -> oggetto (braccio sinistro)
        tTo_R = []      % trasformazione costante tool -> oggetto (braccio destro)
    end
    methods
        function obj = TaskBimanualRigidConstraint(robotL, robotR, taskName)
            if ~isa(robotL, 'PandaArm') || ~isa(robotR, 'PandaArm')
                error('TaskBimanualRigidConstraint:InvalidRobot', ...
                      'robotL and robotR must be PandaArm handles.');
            end
            obj.robotL = robotL;
            obj.robotR = robotR;
            obj.taskName = string(taskName);
        end

        function setGraspTransforms(obj, wTo)
            %SETGRASPTRANSFORMS Da chiamare UNA VOLTA, quando i tool sono arrivati
            % ai punti di presa. wTo è la posa dell'oggetto nel mondo in quel momento.
            obj.tTo_L = obj.robotL.wTt' * wTo;   % inv(wTt) * wTo
            obj.tTo_R = obj.robotR.wTt' * wTo;
        end

        function updateReference(obj)
            % Vincolo: la differenza tra le due velocità dell'oggetto deve essere zero.
            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj)
            if isempty(obj.tTo_L) || isempty(obj.tTo_R)
                obj.J = zeros(6,14);
                return
            end
            
            JoL = obj.objectJacobian(obj.robotL, obj.tTo_L);   % 6x7
            JoR = obj.objectJacobian(obj.robotR, obj.tTo_R);   % 6x7
            obj.J = [JoL, -JoR];                               % 6x14
        end

        function updateActivation(obj)
          
            obj.A = eye(6);
        end
    end

    methods (Access = private)
        function Jo = objectJacobian(~, robot, tTo)
            % Sposta il punto di riferimento dal tool all'origine dell'oggetto.
            r  = robot.wTt(1:3,1:3) * tTo(1:3,4);   % tool -> oggetto, nel mondo
            S  = [eye(3), zeros(3); -skew(r), eye(3)];
            Jo = S * robot.wJt;                      % wJt: [angolare; lineare]
        end
    end
end