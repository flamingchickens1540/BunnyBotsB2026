package org.team1540.robot.subsystems.EndEffector;

import org.littletonrobotics.junction.AutoLog;

public interface EndEffectorIO {
    @AutoLog
    class EndEffectorInputs{
        public boolean endEffectorMotorConnected = true;
        public double endEffectorMotorStatorCurrentAmps = 0.0;
        public double endEffectorMotorSupplyCurrentAmps = 0.0;
        public double endEffectorMotorTempCelsius = 0.0;
    }
    default void updateInputs(EndEffectorInputs inputs) {}
    default void setEndEffectorMotorVoltage(double voltage) {}

    
}
