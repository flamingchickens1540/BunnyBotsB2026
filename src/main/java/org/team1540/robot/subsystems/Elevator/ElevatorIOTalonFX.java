package org.team1540.robot.subsystems.Elevator;

import static org.team1540.robot.subsystems.Elevator.ElevatorConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.DigitalInput;

public class ElevatorIOTalonFX implements ElevatorIO {
    TalonFX leader = new TalonFX(LEADER_CAN_ID);
    TalonFX follower = new TalonFX(FOLLOWER_CAN_ID);

    private final StatusSignal<AngularVelocity> leaderVelocityRPS = leader.getVelocity();
    private final StatusSignal<Angle> leaderPosition = leader.getPosition();
    private final StatusSignal<Voltage> leaderAppliedVolts = leader.getMotorVoltage();
    private final StatusSignal<Current> leaderSupplyCurrentAmps = leader.getSupplyCurrent();
    private final StatusSignal<Current> leaderStatorCurrentAmps = leader.getStatorCurrent();
    private final StatusSignal<Temperature> leaderTemp = leader.getDeviceTemp();
    private final StatusSignal<Double> leaderPIDError = leader.getClosedLoopError();

    private final StatusSignal<AngularVelocity> followerVelocityRPS = follower.getVelocity();
    private final StatusSignal<Angle> followerPosition = leader.getPosition();
    private final StatusSignal<Voltage> followerAppliedVolts = follower.getMotorVoltage();
    private final StatusSignal<Current> followerSupplyCurrentAmps = follower.getSupplyCurrent();
    private final StatusSignal<Current> followerStatorCurrentAmps = follower.getStatorCurrent();
    private final StatusSignal<Temperature> followerTemp = follower.getDeviceTemp();
    private final StatusSignal<Double> followerPIDError = follower.getClosedLoopError();

    private final DigitalInput upperLimitSwitch = new DigitalInput(UPPER_LIMIT_ID);
    private final DigitalInput lowerLimitSwitch = new DigitalInput(LOWER_LIMIT_ID);

    private final Debouncer leaderDebouncer = new Debouncer(0.5);
    private final Debouncer followerDebouncer = new Debouncer(0.5);

    private final Follower followerControl = new Follower(LEADER_CAN_ID, MotorAlignmentValue.Opposed);
    private final MotionMagicVoltage profiledPositionControl = new MotionMagicVoltage(0).withEnableFOC(true);

    ElevatorIOTalonFX() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;

        Slot0Configs slot0 = config.Slot0;
        slot0.kP = KP;
        slot0.kI = KI;
        slot0.kD = KD;
        slot0.kS = KS;
        slot0.kV = KV;
        slot0.kG = KG;
        slot0.GravityType = GravityTypeValue.Elevator_Static;

        MotionMagicConfigs motionMagicCfgs = config.MotionMagic;
        motionMagicCfgs.MotionMagicCruiseVelocity = CRUISE_VELOCITY_MPS;
        motionMagicCfgs.MotionMagicAcceleration = MAX_ACCELERATION_MPS2;

        leader.getConfigurator().apply(config);
        follower.getConfigurator().apply(config);
        follower.setControl(followerControl);

        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                leaderPosition,
                followerPosition,
                leaderVelocityRPS,
                followerVelocityRPS,
                leaderAppliedVolts,
                followerAppliedVolts,
                leaderSupplyCurrentAmps,
                followerSupplyCurrentAmps,
                leaderStatorCurrentAmps,
                followerStatorCurrentAmps,
                leaderTemp,
                followerTemp,
                leaderPIDError,
                followerPIDError);

        leader.optimizeBusUtilization();
        follower.optimizeBusUtilization();
    }

    @Override
    public void setElevatorPID(double kP, double kI, double kD) {
        Slot0Configs cfgs = new Slot0Configs();
        leader.getConfigurator().refresh(cfgs);
        cfgs.kP = kP;
        cfgs.kI = kI;
        cfgs.kD = kD;
        leader.getConfigurator().apply(cfgs);
        follower.setControl(followerControl);
    }

    @Override
    public void setElevatorFF(double kS, double kV, double kG) {
        Slot0Configs cfgs = new Slot0Configs();
        leader.getConfigurator().refresh(cfgs);
        cfgs.kS = kS;
        cfgs.kV = kV;
        cfgs.kG = kG;
        leader.getConfigurator().apply(cfgs);
        follower.setControl(followerControl);
    }

    @Override
    public void setElevatorSetpoint(Rotation2d rotations) {
        leader.setControl(profiledPositionControl.withPosition(rotations.getRotations()));
        follower.setControl(followerControl);
    }

    @Override
    public void setElevatorVoltage(double voltage) {
        leader.setVoltage(voltage);
        follower.setControl(followerControl);
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        StatusCode leaderStatus = BaseStatusSignal.refreshAll(
                leaderPosition,
                leaderVelocityRPS,
                leaderAppliedVolts,
                leaderSupplyCurrentAmps,
                leaderStatorCurrentAmps,
                leaderTemp,
                leaderPIDError);
        StatusCode followerStatus = BaseStatusSignal.refreshAll(
                followerPosition,
                followerVelocityRPS,
                followerAppliedVolts,
                followerSupplyCurrentAmps,
                followerStatorCurrentAmps,
                followerTemp,
                followerPIDError);
        inputs.elevatorConnected = new boolean[] {
            leaderDebouncer.calculate(leaderStatus.isOK()), followerDebouncer.calculate(followerStatus.isOK())
        };
        inputs.elevatorMotorVelocityRPS =
                new double[] {leaderVelocityRPS.getValueAsDouble(), followerVelocityRPS.getValueAsDouble()};
        inputs.elevatorMotorAppliedVolts =
                new double[] {leaderAppliedVolts.getValueAsDouble(), followerAppliedVolts.getValueAsDouble()};
        inputs.elevatorSupplyCurrentAmps =
                new double[] {leaderSupplyCurrentAmps.getValueAsDouble(), followerSupplyCurrentAmps.getValueAsDouble()};
        inputs.elevatorStatorCurrentAmps =
                new double[] {leaderStatorCurrentAmps.getValueAsDouble(), followerStatorCurrentAmps.getValueAsDouble()};
        inputs.elevatorMotorTemp = new double[] {leaderTemp.getValueAsDouble(), followerTemp.getValueAsDouble()};
        inputs.elevatorPIDError = new double[] {leaderPIDError.getValueAsDouble(), followerPIDError.getValueAsDouble()};
        inputs.atUpperLimit = !upperLimitSwitch.get();
        inputs.atLowerLimit = !lowerLimitSwitch.get();
    }

    @Override
    public void setBrakeMode(boolean isBrake) {
        if (isBrake) {
            leader.setNeutralMode(NeutralModeValue.Brake);
        } else {
            leader.setNeutralMode(NeutralModeValue.Coast);
        }
        follower.setControl(followerControl);
    }
}
