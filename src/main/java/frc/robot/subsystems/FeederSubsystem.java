package frc.robot.subsystems;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.FeederConstants;

public class FeederSubsystem extends SubsystemBase {
    private final TalonFX FeederMotor;

    // Control Request
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);

    public FeederSubsystem() {
        FeederMotor = new TalonFX(FeederConstants.Feeder_MOTOR_ID, "rio");
        configMotor();
    }

    private void configMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        // Current Limits
        config.CurrentLimits.StatorCurrentLimit = FeederConstants.CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // PID & Feedforward (Slot 0)
        Slot0Configs slot0 = config.Slot0;
        slot0.kP = FeederConstants.kP;
        slot0.kI = FeederConstants.kI;
        slot0.kD = FeederConstants.kD;
        slot0.kS = FeederConstants.kS;
        slot0.kV = FeederConstants.kV;
        slot0.kA = FeederConstants.kA;

        FeederMotor.getConfigurator().apply(config);
    }

    /**
     * Sets the shooter to a target velocity in RPS.
     * 
     * @param rps Target rotations per second
     */
    public void setVelocity(double rps) {
        FeederMotor.setControl(velocityRequest.withVelocity(rps));
    }

    /**
     * Sets the shooter motor to a specific percent output.
     * 
     * @param percent Output from -1.0 to 1.0
     */
    public void setPercentOutput(double percent) {
        FeederMotor.set(percent);
    }

    /**
     * Stops the shooter motor.
     */
    public void stop() {
        FeederMotor.stopMotor();
    }

    /**
     * Gets the current velocity of the shooter motor in rotations per second (RPS).
     * 
     * @return Velocity in RPS
     */
    public double getVelocity() {
        return FeederMotor.getVelocity().getValueAsDouble();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Feeder Velocity", getVelocity());

        SmartDashboard.putBoolean("is ready", Math.abs(getVelocity() - 80) < 1);
    }
}
