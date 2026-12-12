package org.team1540.robot.subsystems.Elevator;

import static org.team1540.robot.subsystems.Elevator.ElevatorConstants.*;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;
import org.team1540.robot.util.LoggedTracer;
import org.team1540.robot.util.LoggedTunableNumber;

public class Elevator extends SubsystemBase {
    public enum ElevatorStates {
        STOW(new LoggedTunableNumber("Elevator/Setpoints/Stow", 0)),
        HALF(new LoggedTunableNumber("Elevator/Setpoints/Half", 1)),
        FULL(new LoggedTunableNumber("Elevator/Setpoint/Full", 2));

        final DoubleSupplier height;

        ElevatorStates(DoubleSupplier height) {
            this.height = height;
        }
    }


    private final LoggedTunableNumber kP = new LoggedTunableNumber("Elevator/kP", KP);
    private final LoggedTunableNumber kI = new LoggedTunableNumber("Elevator/kI", KI);
    private final LoggedTunableNumber kD = new LoggedTunableNumber("Elevator/kD", KD);
    private final LoggedTunableNumber kS = new LoggedTunableNumber("Elevator/kS", KS);
    private final LoggedTunableNumber kV = new LoggedTunableNumber("Elevator/kV", KV);
    private final LoggedTunableNumber kG = new LoggedTunableNumber("Elevator/kG", KG);

    ElevatorIO io;
    ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
    Alert leaderDisconnectedAlert = new Alert("Elevator leader disconnected", Alert.AlertType.kError);
    Alert followerDisconnectedAlert = new Alert("Elevator follower disconnected", Alert.AlertType.kError);

    private Elevator(ElevatorIO io) {
        this.io = io;
    }

    public Elevator createReal() {
        return new Elevator(new ElevatorIOTalonFX());
    }

    @Override
    public void periodic() {
        // Processing data
        LoggedTracer.reset();
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        // Updates PID/FF of motor if changed during tuning
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setElevatorFF(kS.get(), kV.get(), kG.get()), kS, kV, kG);
        LoggedTunableNumber.ifChanged(hashCode(), () -> io.setElevatorPID(kP.get(), kI.get(), kD.get()), kP, kI, kD);

        leaderDisconnectedAlert.set(!inputs.elevatorConnected[0]);
        leaderDisconnectedAlert.set(!inputs.elevatorConnected[1]);

        // Logging data
        LoggedTracer.record("Elevator");
    }

    public Elevator createDummy() {
        return new Elevator(new ElevatorIO() {});
    }
}
