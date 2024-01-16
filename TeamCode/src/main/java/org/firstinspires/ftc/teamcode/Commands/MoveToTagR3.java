package org.firstinspires.ftc.teamcode.Commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.controller.PIDController;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import java.util.List;

// command moves robot to designated tag
public class MoveToTagR3 extends CommandBase {

    private PIDController xPID = new PIDController(0.22, 0.005, 0.02);
    private PIDController yPID = new PIDController(0.22, 0.005, 0.02);
    private PIDController omegaPID = new PIDController(0.035, 0.006, 0.001);
    private PIDController JeffPID = new PIDController(0.019, 0.008, 0.001);

    private double TargetX = -0.35;
    private double TargetY = 8.0;
    private double TargetAngle = 0;

    boolean state;

    // construtcor
    public MoveToTagR3() {

        // this command requires mecanum drive subsystem
        addRequirements(RobotContainer.drivesystem);
    }

    // This method is called once when command is started
    @Override
    public void initialize() {
        xPID.reset();
        yPID.reset();
        omegaPID.reset();
        JeffPID.reset();
        state=false;
    }

    // This method is called periodically while command is active
    @Override
    public void execute() {

        boolean TargetDetected = false;

        double CurrentX = 0.0;
        double CurrentY = 0.0;
        double CurrentYaw = 0.0;
        double CurrentBearing = 0.0;
        double CurrentRange = 0.0;

        // look for AprilTag #4
        List<AprilTagDetection> tags = RobotContainer.camera1.GetCurrentAprilTagDetections();
        for (int i=0; i<tags.size(); ++i)
            if (tags.get(i).id == 4)
            {
                TargetDetected = true;
                CurrentX = tags.get(i).ftcPose.x;
                CurrentY = tags.get(i).ftcPose.y;
                CurrentYaw = tags.get(i).ftcPose.yaw;
                CurrentBearing = tags.get(i).ftcPose.bearing;
                CurrentRange = tags.get(i).ftcPose.range;
            }

        if (TargetDetected == true)
        {
            double x; // = xPID.calculate(TargetX - CurrentX);
            double y = yPID.calculate(TargetY - CurrentRange);
            //double omega = omegaPID.calculate(TargetAngle -  CurrentYaw);
            double omega = 0.0;

            omega = omegaPID.calculate(-CurrentBearing);

            if (CurrentRange > 10.0)
            {
               if (CurrentRange < 15.0)
                   yPID.setP(0.11);
               else
                   yPID.setP(0.22);
                    
                x=0.0;
                //JeffPID.reset();
                //omega = omegaPID.calculate(-CurrentBearing);
            }
            else {

                y=0;
                x=JeffPID.calculate(TargetAngle -  CurrentYaw);
                //if (CurrentYaw > 0.0)
                //    omega = omegaPID.calculate(CurrentBearing - Math.min(CurrentYaw, 5.0));
                //else
                //    omega = omegaPID.calculate(CurrentBearing + Math.min(CurrentYaw, 5.0));
            }

            // drive robot
            RobotContainer.drivesystem.RobotDrive(y, x, -omega);
        }
        else
        {
            xPID.reset();
            xPID.reset();
            // commented out.  Works well to just keep driving.
            // Will need exit/timeout condition if target not quickly reaquired.
            //RobotContainer.drivesystem.RobotDrive(0, 0, 0.0);
        }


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