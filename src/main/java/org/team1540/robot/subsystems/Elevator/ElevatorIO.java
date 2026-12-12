package org.team1540.robot.subsystems.Elevator;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
    @AutoLog
    class ElevatorIOInputs {
        public boolean[] elevatorConnected;
        public double[] elevatorMotorVelocityRPS;
        public double[] elevatorMotorAppliedVolts;
        public double[] elevatorSupplyCurrentAmps;
        public double[] elevatorStatorCurrentAmps;
        public double[] elevatorMotorTemp;
        public double[] elevatorPIDError;
        public boolean atUpperLimit;
        public boolean atLowerLimit;
    }

    default void setElevatorPID(double kP, double kI, double kD) {}

    default void setElevatorFF(double kS, double kV, double kG) {}

    default void setElevatorSetpoint(Rotation2d rotations) {}

    default void setElevatorVoltage(double voltage) {}

    default void updateInputs(ElevatorIOInputs inputs) {}

    default void setBrakeMode(boolean isBrake) {}
}
