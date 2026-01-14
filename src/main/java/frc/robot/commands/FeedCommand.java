package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.FeederConstants;
import frc.robot.subsystems.FeederSubsystem;

public class FeedCommand extends Command {
    private final FeederSubsystem Feedersubsystem;

    public FeedCommand(FeederSubsystem feeder) {
        this.Feedersubsystem = feeder;
        addRequirements(Feedersubsystem);
    }

    @Override
    public void initialize() {
        // Optional: Log start
    }

    @Override
    public void execute() {
        Feedersubsystem.setVelocity(-FeederConstants.Feeder_TARGET_RPS);    
        
    }

    @Override
    public void end(boolean interrupted) {
        Feedersubsystem.stop();
    }

    @Override
    public boolean isFinished() {
        return false; // Command only ends when interrupted (e.g. button released)
    }
}
