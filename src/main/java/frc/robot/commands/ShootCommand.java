package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.ShooterSubsystem;

public class ShootCommand extends Command {
    private final ShooterSubsystem shooterSubsystem;

    public ShootCommand(ShooterSubsystem shooter) {
        this.shooterSubsystem = shooter;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        // Optional: Log start
    }

    @Override
    public void execute() {
        shooterSubsystem.setVelocity(ShooterConstants.SHOOTER_TARGET_RPS);
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stop();
    }

    @Override
    public boolean isFinished() {
        return false; // Command only ends when interrupted (e.g. button released)
    }
}
