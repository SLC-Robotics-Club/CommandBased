package org.firstinspires.ftc.teamcode.Commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Utils;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

// command moves robot to designated tag
public class MoveToTagR5 extends CommandBase {

    private PIDController xPID = new PIDController(0.22, 0.005, 0.02);
    private PIDController yPID = new PIDController(0.22, 0.005, 0.02);
    private PIDController omegaPID = new PIDController(0.06, 0.006, 0.001);


    private double TargetX = 132.0;
    private double TargetY = 41.0;
    private double TargetAngle = 0.0;


    // constructor
    public MoveToTagR5() {

        // this command requires mecanum drive subsystem
        addRequirements(RobotContainer.drivesystem);
    }

    // This method is called once when command is started
    @Override
    public void initialize() {
       xPID.reset();
       yPID.reset();
       omegaPID.reset();
    }

    // This method is called periodically while command is active
    @Override
    public void execute() {

        // get current odometry
        Pose2d current = RobotContainer.odemetry.getPose2d();

        // determine x and y speeds
        double xSpeed = -xPID.calculate(TargetX - current.getX());
        double ySpeed = yPID.calculate(TargetY - current.getY());
        double omega = omegaPID.calculate(Utils.AngleDifference(TargetAngle,current.getRotation().getDegrees()));

        // drive robot
        RobotContainer.drivesystem.RobotDrive(xSpeed, ySpeed, -omega);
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