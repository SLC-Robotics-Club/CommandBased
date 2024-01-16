package org.firstinspires.ftc.teamcode.Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.arcrobotics.ftclib.geometry.Translation2d;
import com.arcrobotics.ftclib.kinematics.wpilibkinematics.MecanumDriveKinematics;
import com.arcrobotics.ftclib.kinematics.wpilibkinematics.MecanumDriveOdometry;
import com.arcrobotics.ftclib.kinematics.wpilibkinematics.MecanumDriveWheelSpeeds;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;


/** Odometry Subsystem */
public class Odometry extends SubsystemBase {

    // mecanum kinematics and odemetry objects
    MecanumDriveKinematics kinematics;
    MecanumDriveOdometry odometry;

    // time
    ElapsedTime time;

    // deg to rad conversion fatcor
    final double DEGTORAD = 3.1415926/180.0;

    /** Place code here to initialize subsystem */
    public Odometry() {

        // set up and initialize timer
        time = new ElapsedTime();
        time.reset();

        // set up mecanum kinematics
        Translation2d FrontLeftMeters = new Translation2d(0.098, -0.13);
        Translation2d FrontRightMeters = new Translation2d(0.098, 0.13);
        Translation2d BackLeftMeters = new Translation2d(-0.098, -0.13);
        Translation2d BackRightMeters = new Translation2d(-0.098, 0.13);

        kinematics = new MecanumDriveKinematics(FrontLeftMeters,
                                                FrontRightMeters,
                                               BackLeftMeters,
                                                BackRightMeters);

        // create mecanum odometry
        odometry = new MecanumDriveOdometry(kinematics,
                    new Rotation2d(0.0));
    }

    /** Method called periodically by the scheduler
     * Place any code here you wish to have run periodically */
    @Override
    public void periodic() {

        // get robot angle from gyro - convert from deg to rad
        double robotanglerad = DEGTORAD * RobotContainer.gyro.getAngle();

        // get wheel speeds from drivetrain
        MecanumDriveWheelSpeeds wheelspeeds = RobotContainer.drivesystem.GetWheelSpeeds();

        //  go ahead and update odometry
        odometry.updateWithTime(time.seconds(),
                new Rotation2d(robotanglerad),
                wheelspeeds);

        // look through apriltag detections and manually update odeometry
        List<AprilTagDetection> tags = RobotContainer.camera1.GetFreshAprilTagDetections();

        if (tags!=null)
            for (int i=0; i<tags.size(); ++i)
            {
                AprilTagDetection target = tags.get(i);
                if (target!=null)
                {
                    Pose2d AprilTag = getPose2dfromAprilTag (target);
                    Pose2d current = getPose2d();

                    // adjust new odometry value
                    setPose2d(new Pose2d (0.3*AprilTag.getX() + 0.-7*current.getX(),
                                        0.3*AprilTag.getY() + 0.7*current.getY(),
                        new Rotation2d(current.getRotation().getRadians())  ));
                }
            }

        // get new odometry and display in telemetry
        Pose2d posn = getPose2d();
        String str = JavaUtil.formatNumber(posn.getX(), 2) + "," +
                    JavaUtil.formatNumber(posn.getY(), 2) + "," +
                JavaUtil.formatNumber(posn.getRotation().getDegrees(), 2);
        RobotContainer.ActiveOpMode.telemetry.addData("Odometry", str);
        RobotContainer.ActiveOpMode.telemetry.update();
    }

    // returns current estimated position of robot
    public Pose2d getPose2d() {
        return odometry.getPoseMeters();
    }

    // sets current position of robot to provided position
    public void setPose2d(Pose2d position) {
        odometry.resetPosition(position,
                new Rotation2d(DEGTORAD*RobotContainer.gyro.getAngle()));
    }

    // returns position from apriltag detection
    public Pose2d getPose2dfromAprilTag(AprilTagDetection target)
    {
        double fieldx = 0.0;
        double fieldy = 0.0;

        switch (target.id) {
            case 1:
                fieldy = 112.0; fieldx = 144.0 - 8.5;
                break;
            case 2:
                fieldy = 106.0; fieldx = 144.0 - 8.5;
                break;
            case 3:
                fieldy = 100.0; fieldx = 144.0 - 8.5;
                break;
            case 4:
                fieldy = 41.0; fieldx = 144.0 - 8.5;
                break;
            case 5:
                fieldy = 35.0; fieldx = 144.0 - 8.5;
                break;
            case 6:
                fieldy = 29.0; fieldx = 144.0 - 8.5;
                break;
        }

        // get field coordinate offsets from detected target
        fieldy -= target.ftcPose.range*Math.sin(Math.toRadians(target.ftcPose.bearing - target.ftcPose.yaw));
        fieldx -= target.ftcPose.range*Math.cos(Math.toRadians(target.ftcPose.bearing - target.ftcPose.yaw));

        return new Pose2d (fieldx, fieldy, new Rotation2d(0.0));
    }


}