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
% right-arm base pose in the world frame.
wTbRight = [-1  0  0  1.06;
            0  -1  0  -0.01; 
            0   0  1  0;
            0   0  0  1]; 

leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.590];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

toolGoalPosition_left= objectPosition - [0.06 0 0]';
toolGoalPosition_right= objectPosition + [0.06 0 0]'; %oggetto lungo 12 cm

toolGoalOrientation_left = leftArm.wTt(1:3,1:3)  * RPYToRotationMatrix(0, deg2rad(30), 0);
toolGoalOrientation_right = rightArm.wTt(1:3,1:3)  * RPYToRotationMatrix(0, deg2rad(30), 0);

% distinct left and right tool goals from the object pose and the desired grasp transforms.
leftArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_left,toolGoalOrientation_left );
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPosition_right,toolGoalOrientation_right);

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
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
leftMinAltTask = TaskminAlt(leftArm, "left", "left altitude");
rightMinAltTask = TaskminAlt(rightArm, "right", "right altitude");
leftJointLimitsTask = TaskJointLimits(leftArm, "left", "left joint limits");
rightJointLimitsTask = TaskJointLimits(rightArm, "right", "right joint limits");
bimanualConstraintTask = TaskBimanualRigidConstraint(leftArm,rightArm,"bimanual constraint");

unifiedList = {bimanualConstraintTask,...
               leftJointLimitsTask, rightJointLimitsTask, ...
               leftMinAltTask, rightMinAltTask, ...
               leftManipulabilityTask, rightManipulabilityTask, ...
               leftToolTask, rightToolTask};
%actions
goToObjectTasks = {leftJointLimitsTask,rightJointLimitsTask,leftMinAltTask, rightMinAltTask,...
                    leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};
moveObjectTasks = {bimanualConstraintTask,leftJointLimitsTask,rightJointLimitsTask,leftMinAltTask, ...
                    rightMinAltTask, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};
deactivationTasks = {leftMinAltTask, rightMinAltTask};

actionManager = ActionManager(bimanualSystem);
actionManager.setUnifyingTaskList(unifiedList);
actionManager.addAction("go to object", goToObjectTasks);
actionManager.addAction("move object", moveObjectTasks);
actionManager.addAction("deactivation", deactivationTasks);


actionManager.setCurrentAction("go to object");



%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, goToObjectTasks);

%% Run the closed-loop kinematic simulation

rigid_grasp= false;
deactivation = false;

t_grasp = NaN;
t_deact = NaN;

t_log   = zeros(1, bimanualSystem.maxSteps);
vtL_log = zeros(6, bimanualSystem.maxSteps); % [wx; wy; wz; vx; vy; vz] tool L
vtR_log = zeros(6, bimanualSystem.maxSteps); % [wx; wy; wz; vx; vy; vz] tool R
voL_log = NaN(6, bimanualSystem.maxSteps);   % oggetto visto da L
voR_log = NaN(6, bimanualSystem.maxSteps);   % oggetto visto da R


tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % change Action
    if ~rigid_grasp && ActionEnd("go to object", leftArm, rightArm)

        t_grasp = bimanualSystem.time;
        % compute transform (position of the object in the world)
        bimanualConstraintTask.setGraspTransforms(leftArm.wTo)
          
        actionManager.setCurrentAction("move object");
        fprintf('>>> OBJECT GRASPED ');
        rigid_grasp = true;

        % set the new goal for the tools
        wTg_left  = wTog / bimanualConstraintTask.tTo_L;   % wTog * inv(tTo_L)
        wTg_right = wTog / bimanualConstraintTask.tTo_R;
        
        leftArm.setGoal(wTog(1:3,4), wTog(1:3,1:3), wTg_left(1:3,4),  wTg_left(1:3,1:3));
        rightArm.setGoal(wTog(1:3,4), wTog(1:3,1:3), wTg_right(1:3,4), wTg_right(1:3,1:3));
    end

    if ~deactivation && ActionEnd("move object", leftArm, rightArm) && rigid_grasp
        actionManager.setCurrentAction("deactivation");
        fprintf('>>> GOALPOSITION REACHED');
        t_deact = bimanualSystem.time;
        deactivation = true;
    end

    % if rigid_grasp
    %     fprintf('errPos L=%.3f R=%.3f | errOri L=%.3f R=%.3f\n', ...
    %         norm(leftArm.wTt(1:3,4)-leftArm.wTg(1:3,4)), ...
    %         norm(rightArm.wTt(1:3,4)-rightArm.wTg(1:3,4)), ...
    %         norm(VersorLemma(leftArm.wTg(1:3,1:3), leftArm.wTt(1:3,1:3))), ...
    %         norm(VersorLemma(rightArm.wTg(1:3,1:3), rightArm.wTt(1:3,1:3))));
    % end

    % Update the active tasks and solve their strict-priority hierarchy.
    q_dot = actionManager.computeICAT(dt);

    %% plot vel tools and objects
    t_log(step) = bimanualSystem.time;

    % 1) Velocità dei due tool nel world frame (sempre disponibili)
    vtL = leftArm.wJt  * q_dot(1:7);
    vtR = rightArm.wJt * q_dot(8:14);
    vtL_log(:, step) = vtL;
    vtR_log(:, step) = vtR;
    
    % 2) Trasporto all'object frame (solo dopo la presa)
    if rigid_grasp
        rL = leftArm.wTt(1:3,1:3) * bimanualConstraintTask.tTo_L(1:3,4);
        SL = [eye(3), zeros(3); -skew(rL), eye(3)];
        voL_log(:, step) = SL * vtL;
    
        rR = rightArm.wTt(1:3,1:3) * bimanualConstraintTask.tTo_R(1:3,4);
        SR = [eye(3), zeros(3); -skew(rR), eye(3)];
        voR_log(:, step) = SR * vtR;
    end

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
        fprintf('altR = %.2f m, altL = %.2f m ' , rightArm.wTt(3,4), leftArm.wTt(3,4));
        %fprintf('XO = %.2f m, YO = %.2f m ' , rightArm.wTo(1,4), leftArm.wTo(2,4));
    end
    SlowdownToRealtime(dt);
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);

%% Plot object velocity in world frame
figure('Name', 'Object Velocity (World Frame)');

subplot(2,1,1);
plot(t_log, voL_log(4:6, :), 'LineWidth', 1.2); hold on;
plot(t_log, voR_log(4:6, :), '--', 'LineWidth', 1.2);
if ~isnan(t_grasp)
    xline(t_grasp, '--k', 'move object', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
end
if ~isnan(t_deact)
    xline(t_deact, '-.r', 'deactivation', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
end
grid on;
ylabel('Linear vel [m/s]');
title('Object Velocity in World Frame (solid: Left, dashed: Right)');
legend('v_x (L)', 'v_y (L)', 'v_z (L)', 'v_x (R)', 'v_y (R)', 'v_z (R)');

subplot(2,1,2);
plot(t_log, voL_log(1:3, :), 'LineWidth', 1.2); hold on;
plot(t_log, voR_log(1:3, :), '--', 'LineWidth', 1.2);
if ~isnan(t_grasp)
    xline(t_grasp, '--k', 'move object', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
end
if ~isnan(t_deact)
    xline(t_deact, '-.r', 'deactivation', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'bottom');
end
grid on;
xlabel('Time [s]');
ylabel('Angular vel [rad/s]');
legend('\omega_x (L)', '\omega_y (L)', '\omega_z (L)', '\omega_x (R)', '\omega_y (R)', '\omega_z (R)');




end
