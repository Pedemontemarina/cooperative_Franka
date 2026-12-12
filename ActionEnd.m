function done = ActionEnd(actionName, leftArm, rightArm)
    
done = false;
    
    if actionName == "go to object"
        leftPosErr = norm(leftArm.wTt(1:3,4) - leftArm.wTg(1:3,4));
        rightPosErr = norm(rightArm.wTt(1:3,4) - rightArm.wTg(1:3,4));
        rho_l = VersorLemma(leftArm.wTg(1:3,1:3), leftArm.wTt(1:3,1:3));
        rho_r = VersorLemma(rightArm.wTg(1:3,1:3), rightArm.wTt(1:3,1:3));
        leftOrientErr = norm(rho_l);
        rightOrientErr = norm(rho_r);
  
        % 2 cm e 0.5 rad
        done = (leftPosErr < 0.02) && (rightPosErr < 0.02) && (leftOrientErr < 0.01) && (rightOrientErr < 0.01);

    elseif actionName == "move object"

        leftPosErr = norm(leftArm.wTt(1:3,4) - leftArm.wTg(1:3,4));
        rightPosErr = norm(rightArm.wTt(1:3,4) - rightArm.wTg(1:3,4));
        rho_l = VersorLemma(leftArm.wTg(1:3,1:3), leftArm.wTt(1:3,1:3));
        rho_r = VersorLemma(rightArm.wTg(1:3,1:3), rightArm.wTt(1:3,1:3));
        leftOrientErr = norm(rho_l);
        rightOrientErr = norm(rho_r);
  
        % 2 cm e 0.5 rad
        done = (leftPosErr < 0.005) && (rightPosErr < 0.005) && (leftOrientErr < 0.05) && (rightOrientErr < 0.05);

    end
end