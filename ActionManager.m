classdef ActionManager < handle
    %ACTIONMANAGER Store named actions and solve the active bimanual task hierarchy.
    %
    % An action is a cell array of Task objects. The unified list contains all the tasks of all the actions, ordered by priority; each action only selects which of them are active.

    properties (Access = private)
        actions                              % Dictionary: action name -> task stack.
        currentActionName (1,1) string = ""  % Name of the active action.
        dof                                  % Total number of controlled joints in both arms.
        satMin                               % [dof x 1] lower joint-velocity limits.
        satMax                               % [dof x 1] upper joint-velocity limits.

        previousActionName (1,1) string = ""
        unifiedList = {}          % tutti i task, ordinati a mano per priorità
        tSinceSwitch = 0          % secondi dall'ultimo cambio di azione
        transitionTime = 1.0      % durata della transizione [s]
    end

    properties (Constant, Access = private)
        residualLambda = 1e-4
        residualThreshold = 0.01
        residualGain = 10
    end

    methods

        function setUnifyingTaskList(obj, taskList)
            if ~iscell(taskList) || isempty(taskList) || ~all(cellfun(@(t) isa(t,'Task'), taskList))
                error('ActionManager:InvalidTaskStack', 'Unifying list must be a non-empty cell array of Task objects.');
            end
            obj.unifiedList = taskList;
        end

        function obj = ActionManager(bimanualSystem)
            
            obj.actions = configureDictionary("string", "cell");
            obj.dof = numel(bimanualSystem.leftArm.q) + numel(bimanualSystem.rightArm.q);

            leftMax = bimanualSystem.leftArm.q_dot_max(:);
            rightMax = bimanualSystem.rightArm.q_dot_max(:);
            if numel(leftMax) ~= numel(bimanualSystem.leftArm.q) || numel(rightMax) ~= numel(bimanualSystem.rightArm.q) || any(~isfinite([leftMax; rightMax])) || any([leftMax; rightMax] < 0)
                error('ActionManager:InvalidVelocityLimits', 'Each PandaArm must provide one finite, non-negative q_dot_max value for every joint.');
            end
            obj.satMax = [leftMax; rightMax];
            obj.satMin = -obj.satMax;
        end

        function addAction(obj, actionName, taskStack)
           
            actionName = string(actionName);

            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);

            if ~iscell(taskStack) || isempty(taskStack) || ~all(cellfun(@(task) isa(task, 'Task'), taskStack))
                error('ActionManager:InvalidTaskStack', 'Task stack must be a non-empty cell array of Task objects.');
            end

            if isKey(obj.actions, actionName)
                error('ActionManager:DuplicateAction', 'An action named "%s" is already registered.', actionName);
            end

            obj.actions(actionName) = {taskStack};
        end

        function q_dot = computeICAT(obj, dt)
            %COMPUTEICAT Compute the joint-velocity references for the active action.
            %
            % Input:
            %   dt    - Sample time [s], used to advance the action transition.
            % Output:
            %   q_dot - [dof x 1] joint velocity ordered as [left arm; right arm] [rad/s].
            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Select an action before calling computeICAT.');
            end
            if isempty(obj.unifiedList)
                error('ActionManager:NoUnifyingList', 'Set the unifying task list before calling computeICAT.');
            end

            % 1) Tempo trascorso dall'ultimo cambio di azione
            obj.tSinceSwitch = obj.tSinceSwitch + dt;

            % 2) Si lavora sulla lista unificata
            tasks = obj.unifiedList;

            % 3) Id dei task dell'azione corrente e di quella precedente
            curIds  = obj.taskIds(obj.actions{obj.currentActionName});
            prevIds = obj.taskIds(obj.actions{obj.previousActionName});

            % 4) Rampa da 0 a 1 durante la transizione
            ramp = IncreasingBellShapedFunction(0, obj.transitionTime, 0, 1, obj.tSinceSwitch);

            % 5) Aggiornamento dei task e attivazione di transizione
            for i = 1:length(tasks)
                tasks{i}.updateReference();
                tasks{i}.updateJacobian();
                tasks{i}.updateActivation();

                inCur  = ismember(tasks{i}.taskName, curIds);
                inPrev = ismember(tasks{i}.taskName, prevIds);


                if isa(tasks{i}, 'TaskBimanualRigidConstraint')
                    if inCur
                        aTransition = 1;
                    else
                        aTransition = 0;
                    end
                elseif inCur && inPrev
                    aTransition = 1;
                elseif inCur
                    aTransition = ramp;
                elseif inPrev
                    aTransition = 1 - ramp;
                else
                    aTransition = 0;
                end

                tasks{i}.A = tasks{i}.A * aTransition;
            end

            % 6) Cascata a priorità stretta sulla lista unificata
            q_dot = zeros(obj.dof,1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof);
            for i = 1:length(tasks)
                [Qp, q_dot, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task(tasks{i}.A, tasks{i}.J, Qp, q_dot, tasks{i}.xdotbar, tasks{i}.lambda, tasks{i}.threshold, tasks{i}.gain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end

            % 7) Task residuo
            [~, q_dot] = iCAT_task(eye(obj.dof), eye(obj.dof), Qp, q_dot, zeros(obj.dof,1), obj.residualLambda, obj.residualThreshold, obj.residualGain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
        end

        function setCurrentAction(obj, actionName)
            actionName = string(actionName);
            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);
            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'No action named "%s" has been registered.', actionName);
            end

            if obj.currentActionName == ""
                % prima azione in assoluto: nessuna transizione
                obj.previousActionName = actionName;
                obj.tSinceSwitch = obj.transitionTime;
            elseif actionName ~= obj.currentActionName
                obj.previousActionName = obj.currentActionName;
                obj.tSinceSwitch = 0;
            end
            obj.currentActionName = actionName;
        end
    end

    methods (Access = private)
        function ids = taskIds(~, taskList)
            ids = strings(1, numel(taskList));
            for i = 1:numel(taskList)
                ids(i) = taskList{i}.taskName;
            end
        end
    end
end