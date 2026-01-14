// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.GravityTypeValue;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
// import frc.robot.Constants;
import frc.robot.Constants.ElevatorConst;

/**
 * Motion Magic based Elevator Subsystem using Phoenix 6 API.
 * 
 * Motion Magic provides smooth trapezoidal motion profiling with built-in PID
 * control.
 * This results in smoother motion compared to manual PID control.
 */
public class ElevatorMotionMagic extends SubsystemBase {

    // ==================== HARDWARE ====================
    private static final int LEFT_MOTOR_ID = 10;
    private static final int RIGHT_MOTOR_ID = 12;

    private final TalonFX elevatorMotor = new TalonFX(LEFT_MOTOR_ID);
    private final TalonFX elevatorFollower = new TalonFX(RIGHT_MOTOR_ID);

    // ==================== CONTROL REQUESTS ====================
    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0)
            .withSlot(0)
            .withEnableFOC(true); // Field Oriented Control for better torque

    private final DutyCycleOut manualRequest = new DutyCycleOut(0);

    // ==================== STATE ====================
    public enum ElevatorState {
        NONE,
        ZERO,
        L2,
        L3,
        L4,
        UNDER_ALGAE,
        UPPER_ALGAE,
        NET,
        MANUAL
    }

    private ElevatorState currentState = ElevatorState.NONE;
    private double targetPositionRotations = 0.0;
    private final DoubleSupplier manualInput;

    // ==================== CONSTANTS ====================

    // Gear ratio: 4:1 (motor turns 4 times for 1 shaft turn)
    // Gear ratio: 4:1 (motor turns 4 times for 1 shaft turn)
    // private static final double GEAR_RATIO = 4.0; // Unused

    // Position targets are in MOTOR ROTATIONS, not meters
    // To find target: Move elevator manually, read motor position from
    // SmartDashboard
    // Example positions (you'll find your own values):

    // 1. ADIM: Asansörü en alta indirin ve rotasyon değerini okuyun
    private static final double POSITION_ZERO = 0.0; // TODO: En alt pozisyon (Motor Rotasyonu)

    // 2. ADIM: Asansörü en üste çıkarın ve rotasyon değerini okuyun
    private static final double POSITION_MAX = 0.0; // TODO: En üst pozisyon (Motor Rotasyonu)

    // 3. ADIM: Yerçekimini tutacak voltajı bulun
    // Asansörü ortaya getirin, bu değeri artırarak asansörün düşmemesini sağlayın
    // (0.0 - 1.0 arası)
    private static final double kG = 0.0; // TODO: Yerçekimi kompanzasyonu

    // 4. ADIM: PID ve Hız Ayarları
    private static final double kP = 0.0; // TODO: PID P Kazancı (Önce 0.5 ile başlayın)
    private static final double CRUISE_VELOCITY = 0.0; // TODO: Hız (Örn: 50.0 rot/s)
    private static final double ACCELERATION = 0.0; // TODO: İvme (Örn: 100.0 rot/s²)

    // ==================== CONSTRUCTOR ====================
    public ElevatorMotionMagic(DoubleSupplier manualInput) {
        this.manualInput = manualInput;
        configureMotors();
    }

    private void configureMotors() {
        // Create configuration
        TalonFXConfiguration config = new TalonFXConfiguration();

        // ---- Motor Output Config ----
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        // ---- Current Limits (Safety) ----
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40; // Amps
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = 80; // Amps

        // ---- Soft Limits (in motor rotations) ----
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = POSITION_MAX;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = POSITION_ZERO;

        // ---- PID Gains (Slot 0) ----
        Slot0Configs slot0 = config.Slot0;
        slot0.kP = kP;
        slot0.kI = 0; // Kullanılmıyor
        slot0.kD = 0; // Kullanılmıyor
        slot0.kS = 0; // Kullanılmıyor
        slot0.kV = 0; // Kullanılmıyor
        slot0.kA = 0; // Kullanılmıyor
        slot0.kG = kG;
        slot0.GravityType = GravityTypeValue.Elevator_Static; // Constant gravity (elevator)

        // ---- Motion Magic Config ----
        MotionMagicConfigs motionMagic = config.MotionMagic;
        motionMagic.MotionMagicCruiseVelocity = CRUISE_VELOCITY;
        motionMagic.MotionMagicAcceleration = ACCELERATION;
        motionMagic.MotionMagicJerk = 0; // S-curve kapalı (trapez profil)

        // Apply configuration to master motor
        elevatorMotor.getConfigurator().apply(config);

        // Configure follower
        TalonFXConfiguration followerConfig = new TalonFXConfiguration();
        followerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        followerConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive; // Opposite direction
        elevatorFollower.getConfigurator().apply(followerConfig);

        // Set follower to follow master (inverted because opposite side)
        elevatorFollower.setControl(new Follower(LEFT_MOTOR_ID, true));

        // Zero sensor position at startup
        elevatorMotor.setPosition(0);
    }

    // ==================== PERIODIC ====================
    @Override
    public void periodic() {
        // Telemetry
        // SmartDashboard.putNumber("ElevatorMM/Height (m)", getHeightMeters());
        SmartDashboard.putNumber("ElevatorMM/Position (rot)", elevatorMotor.getPosition().getValueAsDouble());
        SmartDashboard.putNumber("ElevatorMM/Target (rot)", targetPositionRotations);
        SmartDashboard.putNumber("ElevatorMM/Velocity", elevatorMotor.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("ElevatorMM/Error", getError());
        SmartDashboard.putString("ElevatorMM/State", currentState.toString());
        SmartDashboard.putBoolean("ElevatorMM/AtTarget", isAtTarget());

        // Update finish value for commands (compatibility with existing code)
        if (isAtTarget() && currentState != ElevatorState.MANUAL && currentState != ElevatorState.NONE) {
            ElevatorConst.changefinish(1);
        } else {
            ElevatorConst.changefinish(0);
        }

        // Execute based on state
        switch (currentState) {
            case ZERO:
                setTargetPosition(ElevatorConst.zeroHeight); // Use your rotations values
                break;
            case L2:
                setTargetPosition(ElevatorConst.L2Height);
                break;
            case L3:
                setTargetPosition(ElevatorConst.L3Height);
                break;
            case L4:
                setTargetPosition(ElevatorConst.L4Height);
                break;
            case UNDER_ALGAE:
                setTargetPosition(ElevatorConst.underalgaeHeight);
                break;
            case UPPER_ALGAE:
                setTargetPosition(ElevatorConst.upperalgaeHeight);
                break;
            case NET:
                setTargetPosition(ElevatorConst.netheight);
                break;
            case MANUAL:
                runManual();
                break;
            case NONE:
            default:
                // Hold current position
                break;
        }
    }

    // ==================== CONTROL METHODS ====================

    /**
     * Set target position in motor rotations using Motion Magic
     */
    public void setTargetPosition(double rotations) {
        // Clamp to valid range
        rotations = MathUtil.clamp(rotations, POSITION_ZERO, POSITION_MAX);

        targetPositionRotations = rotations;
        elevatorMotor.setControl(motionMagicRequest.withPosition(targetPositionRotations));
    }

    /**
     * Run in manual mode using joystick input
     */
    private void runManual() {
        double input = MathUtil.applyDeadband(manualInput.getAsDouble(), 0.05);

        // Scale input differently for up/down
        double output;
        if (input < 0) {
            output = input * 0.4; // Down (same as original)
        } else {
            output = input * 0.15; // Up (same as original)
        }

        elevatorMotor.setControl(manualRequest.withOutput(output));
    }

    /**
     * Set elevator state
     */
    public void setState(ElevatorState state) {
        this.currentState = state;
    }

    /**
     * Stop the elevator
     */
    public void stop() {
        elevatorMotor.setControl(new DutyCycleOut(0));
    }

    /**
     * Zero the encoder at current position
     */
    public void zeroEncoder() {
        elevatorMotor.setPosition(0);
    }

    // ==================== GETTERS ====================

    /**
     * Get current position in motor rotations
     */
    public double getPositionRotations() {
        return elevatorMotor.getPosition().getValueAsDouble();
    }

    /**
     * Get error between target and current position in rotations
     */
    public double getError() {
        return targetPositionRotations - getPositionRotations();
    }

    /**
     * Check if elevator is at target position (within 1 rotation tolerance)
     */
    public boolean isAtTarget() {
        return Math.abs(getError()) < 1.0; // 1 rotation tolerance
    }

    /**
     * Get current state
     */
    public ElevatorState getState() {
        return currentState;
    }

    // No conversion needed - working directly in motor rotations
}
