// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

//blah

package org.team1540.robot.subsystems.EndEffector;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static org.team1540.robot.subsystems.EndEffector.EndEffectorConstants.VOLTAGE_CLOSE;
import static org.team1540.robot.subsystems.EndEffector.EndEffectorConstants.VOLTAGE_OPEN;

import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;


public class EndEffector extends SubsystemBase
{
    EndEffectorIOTalonFX io = new EndEffectorIOTalonFX();
    EndEffectorInputsAutoLogged inputs = new EndEffectorInputsAutoLogged();
    
    public EndEffector() {
        setDefaultCommand(idle());
    }
    
    public boolean exampleCondition()
    {
        return false;
    }
    
    
    @Override
    public void periodic()
    {
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("EndEffector", inputs);
        LoggedTracer.record("EndEffector");

    }
    
    @Override
    public void simulationPeriodic()
    {
        // This method will be called once per scheduler run during simulation
    }

    public Command closingClaw() {
        return run(
                () ->
                
                io.setEndEffectorMotorVoltage(VOLTAGE_CLOSE)//closes claw

                );
    }

    public Command openingClaw() {
        return run(
                () ->
                
                io.setEndEffectorMotorVoltage(VOLTAGE_OPEN)//opens claw

                );
    }
}
