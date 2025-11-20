package org.firstinspires.ftc.teamcode.Subsystems;

import static java.lang.Math.abs;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotContainer;


/** Subsystem */
public class Wrist extends SubsystemBase {

    // Local objects and variables here
    static final int WRIST_UP_TICKS     =  0;     // Gge MUST be started at all times with the claw fully raised and over the conveyor.
    static final int WRIST_SAFETY_TICKS = 30;     // Gge needs to have a safety  position for the wrist to allow the linear slides to raise.
    public static final int WRIST_DOWN_TICKS   =  144;     // The number of ticks that achieve ground position for the wrist.
    double WRIST_POWER = 1.0; // Set the power of the wrist movement
    public DcMotorEx wrist;
    /** Place code here to initialize subsystem */
    public Wrist() {
        wrist = RobotContainer.ActiveOpMode.hardwareMap.get(DcMotorEx.class, "wrist");
        wrist.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER); // Reset the motor encoder
    }

    /** Method called periodically by the scheduler
     * Place any code here you wish to have run periodically */
    @Override
    public void periodic() {

    }

    // place special subsystem methods here
    public void moveWrist(int ticks, double power){
        wrist.setTargetPosition(ticks); // Tells the motor that the position it should go to is desiredPosition
        wrist.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
        wrist.setPower(power);
        // Hold the start of the next command until this movement is within 30 ticks of its position
    }
}