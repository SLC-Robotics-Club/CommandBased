package org.firstinspires.ftc.teamcode.Commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.RobotContainer;


// command template
public class WristUp extends CommandBase {

    // constructor
    public WristUp() {

        // add subsystem requirements (if any) - for example:
        addRequirements(RobotContainer.wrist);
    }

    // This method is called once when command is started
    @Override
    public void initialize() {RobotContainer.wrist.moveWrist(RobotContainer.wrist.);

    }

    // This method is called periodically while command is active
    @Override
    public void execute() {

    }

    // This method to return true only when command is to finish. Otherwise return false
    @Override
    public boolean isFinished() {

        return false;

    }

    // This method is called once when command is finished.
    @Override
    public void end(boolean interrupted) {

    }

}