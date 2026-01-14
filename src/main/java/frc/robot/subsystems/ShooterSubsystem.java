
package frc.robot.subsystems;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;

public class ShooterSubsystem extends SubsystemBase {
    private final TalonFX shooterMotor;

    // Control Request
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withSlot(0);

    public ShooterSubsystem() {
        shooterMotor = new TalonFX(ShooterConstants.SHOOTER_MOTOR_ID, "rio");
        configMotor();
    }

    private void configMotor() {
        TalonFXConfiguration config = new TalonFXConfiguration();

        // Current Limits
        config.CurrentLimits.StatorCurrentLimit = ShooterConstants.CURRENT_LIMIT;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        // PID & Feedforward (Slot 0)
        Slot0Configs slot0 = config.Slot0;
        slot0.kP = ShooterConstants.kP;
        slot0.kI = ShooterConstants.kI;
        slot0.kD = ShooterConstants.kD;
        slot0.kS = ShooterConstants.kS;
        slot0.kV = ShooterConstants.kV;
        slot0.kA = ShooterConstants.kA;

        shooterMotor.getConfigurator().apply(config);
    }

    /**
     * Sets the shooter to a target velocity in RPS.
     * 
     * @param rps Target rotations per second
     */
    public void setVelocity(double rps) {
        shooterMotor.setControl(velocityRequest.withVelocity(rps));
    }

    /**
     * Sets the shooter motor to a specific percent output.
     * 
     * @param percent Output from -1.0 to 1.0
     */
    public void setPercentOutput(double percent) {
        shooterMotor.set(percent);
    }

    /**
     * Stops the shooter motor.
     */
    public void stop() {
        shooterMotor.stopMotor();
    }

    /**
     * Gets the current velocity of the shooter motor in rotations per second (RPS).
     * 
     * @return Velocity in RPS
     */
    public double getVelocity() {
        return shooterMotor.getVelocity().getValueAsDouble();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter Velocity", getVelocity());

        SmartDashboard.putBoolean("is ready", Math.abs(getVelocity() - 80) < 1);
    }
}
