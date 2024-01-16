package org.firstinspires.ftc.teamcode.Commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.controller.PIDController;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

// command moves robot to designated tag
public class MoveToTagR4 extends CommandBase {

    private PIDController rangePID = new PIDController(0.22, 0.005, 0.02);
    private PIDController omegaPID = new PIDController(0.06, 0.006, 0.001);
    //private PIDController yPID = new PIDController(0.22, 0.005, 0.02);
    //private PIDController JeffPID = new PIDController(0.019, 0.008, 0.001);

    private double TargetRange = 8.0;
    private double TargetAngle = 0.0;

    private boolean TargetDetected;
    private double CurrentYaw;
    private double CurrentBearing;
    private double CurrentRange;

    // constructor
    public MoveToTagR4() {

        // this command requires mecanum drive subsystem
        addRequirements(RobotContainer.drivesystem);
    }

    // This method is called once when command is started
    @Override
    public void initialize() {
        rangePID.reset();
        //yPID.reset();
        //omegaPID.reset();
        //JeffPID.reset();
        //state=false;
    }

    // This method is called periodically while command is active
    @Override
    public void execute() {

        TargetDetected = false;
        CurrentYaw = 0.0;
        CurrentBearing = 0.0;
        CurrentRange = 0.0;

        // look for AprilTag #4
        List<AprilTagDetection> tags = RobotContainer.camera1.GetCurrentAprilTagDetections();
        for (int i = 0; i < tags.size(); ++i)
            if (tags.get(i).id == 4) {
                TargetDetected = true;
                CurrentYaw = tags.get(i).ftcPose.yaw;
                CurrentBearing = tags.get(i).ftcPose.bearing;
                CurrentRange = tags.get(i).ftcPose.range;
            }

        double desiredRobotSpeed;
        //if (TargetDetected == true)
        //{
            desiredRobotSpeed = rangePID.calculate(TargetRange - CurrentRange);
        //}
        //else
        //{
         //   rangePID.reset();
         //   desiredRobotSpeed = 0.0;
        //}


        // rotate robot
        double omega = 0.0;
//        if (TargetDetected)
//        {
//        if (Math.abs(CurrentBearing) >1.0 || CurrentRange>15)
//            omega = omegaPID.calculate(-CurrentBearing);
//        else
//            omega = omegaPID.calculate(TargetAngle - CurrentYaw);

            //    if (Math.abs(CurrentBearing) > 2 || CurrentRange>15) {
                //omega = omegaPID.calculate(-CurrentBearing);
        //    } else {
        //    omega = omegaPID.calculate(TargetAngle - CurrentYaw);
        //    }
        //}

        // determine y and x speeds to move robot in front of AprilTag
        double ySpeed = desiredRobotSpeed * Math.cos(Math.toRadians(CurrentBearing));
        double xSpeed = desiredRobotSpeed * Math.sin(Math.toRadians(CurrentBearing));
        // move robot
        RobotContainer.drivesystem.RobotDrive(ySpeed, xSpeed, -omega);




    }

    // This method to return true only when command is to finish. Otherwise return false
    @Override
    public boolean isFinished() {

        return false;
        //return TargetDetected &&
        //        (Math.abs(TargetRange-CurrentRange)<0.5) &&
        //        Math.abs(TargetAngle-CurrentYaw)<1.0;

    }

    // This method is called once when command is finished.
    @Override
    public void end(boolean interrupted) {

    }

}