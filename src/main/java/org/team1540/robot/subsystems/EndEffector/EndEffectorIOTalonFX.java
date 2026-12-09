
package org.team1540.robot.subsystems.EndEffector;

import static org.team1540.robot.subsystems.EndEffector.EndEffectorConstants.*;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;

public class EndEffectorIOTalonFX implements EndEffectorIO{
    private final TalonFX endEffectorMotor = new TalonFX(EndEffectorConstants.ENDEFFECTOR_MOTOR_ID);

    private final StatusSignal<Current> endEffectorMotorStatorCurrentAmps = endEffectorMotor.getStatorCurrent();
    private final StatusSignal<Current> endEffectorMotorSupplyCurrentAmps = endEffectorMotor.getSupplyCurrent();
    private final StatusSignal<Temperature> endEffectorMotorTempCelsius = endEffectorMotor.getDeviceTemp();

    public EndEffectorIOTalonFX(){
        TalonFXConfiguration endEffectorMotorTalonFXConfig = new TalonFXConfiguration();
        endEffectorMotorTalonFXConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        endEffectorMotorTalonFXConfig.CurrentLimits.StatorCurrentLimit = EndEffectorConstants.ENDEFFECTOR_STATOR;
        
        endEffectorMotorTalonFXConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        endEffectorMotorTalonFXConfig.CurrentLimits.SupplyCurrentLimit = EndEffectorConstants.ENDEFFECTOR_SUPPLY;
        
        endEffectorMotorTalonFXConfig.MotorOutput.Inverted =
                InvertedValue.CounterClockwise_Positive;
                
        endEffectorMotorTalonFXConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        endEffectorMotor.getConfigurator().apply(endEffectorMotorTalonFXConfig);
    }

    @Override
    public void updateInputs(EndEffectorInputs inputs) {
        inputs.endEffectorMotorConnected = endEffectorMotor.isConnected();
        inputs.endEffectorMotorStatorCurrentAmps = endEffectorMotorStatorCurrentAmps.getValueAsDouble();
        inputs.endEffectorMotorSupplyCurrentAmps = endEffectorMotorSupplyCurrentAmps.getValueAsDouble();
        inputs.endEffectorMotorTempCelsius = endEffectorMotorTempCelsius.getValueAsDouble();
    }

    @Override
    public void setEndEffectorMotorVoltage(double voltage) {
        endEffectorMotor.setVoltage(voltage);
    }
}
