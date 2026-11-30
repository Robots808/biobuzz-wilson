package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name="Tip the Hive - Simple", group="Robot")
public class TipTheHiveSimple extends LinearOpMode {

    HardwareIntake robot = new HardwareIntake(this);

    @Override
    public void runOpMode() {
        robot.init();

        telemetry.addData("Status", "Initialized. Ready for Tip the Hive - Simple.");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // --- Seconds 9 - 9.5: Move forward to park ---
            // reverse direction so the robot moves away from the perimeter
            if (robot.leftFront != null) robot.leftFront.setDirection(DcMotor.Direction.FORWARD);
            if (robot.leftBack != null) robot.leftBack.setDirection(DcMotor.Direction.FORWARD);
            if (robot.rightFront != null) robot.rightFront.setDirection(DcMotor.Direction.REVERSE);
            if (robot.rightBack != null) robot.rightBack.setDirection(DcMotor.Direction.REVERSE);
            setDrivePower(0.5, 0.5, 0.5, 0.5);
            telemetry.addData("Status", "Seconds 9-9.5: Moving forward to park...");
            telemetry.update();
            sleep(500);
            setDrivePower(0, 0, 0, 0);

            // --- Seconds 1 - 3: Start launcher and let it run to get up to speed ---
            if (robot.pollenlauncher != null) robot.pollenlauncher.setPower(0.55);
            telemetry.addData("Status", "Seconds 1-3: Spinning up launcher...");
            telemetry.update();
            sleep(5000);

            // --- Seconds 4 - 9: Keep launcher going, start mover and both servos ---
            if (robot.mover != null) robot.mover.setPower(1.0);
            if(robot.intake != null) robot.intake.setDirection(DcMotor.Direction.REVERSE);
            if(robot.intake != null) robot.intake.setPower(1.0);
            if (robot.servo1 != null) robot.servo1.setPower(1.0);
            if (robot.servo2 != null) robot.servo2.setPower(1.0);
            if (robot.servo2Standard != null) robot.servo2Standard.setPosition(1.0);
            
            telemetry.addData("Status", "Seconds 4-9: Feeding pollen into launcher...");
            telemetry.update();
            sleep(6000);

            // --- Stop Launch & Feeding Mechanisms ---
            if (robot.pollenlauncher != null) robot.pollenlauncher.setPower(0.0);
            if (robot.mover != null) robot.mover.setPower(0.0);
            if(robot.intake != null) robot.intake.setPower(0.0);
            if (robot.servo1 != null) robot.servo1.setPower(0.0);
            if (robot.servo2 != null) robot.servo2.setPower(0.0);
            if (robot.servo2Standard != null) robot.servo2Standard.setPosition(0.0);


            // --- Stop Robot ---
            setDrivePower(0, 0, 0, 0);
            telemetry.addData("Status", "Parked! Autonomous complete.");
            telemetry.update();
        }
    }

    private void setDrivePower(double lf, double lb, double rf, double rb) {
        if (robot.leftFront != null) robot.leftFront.setPower(lf);
        if (robot.leftBack != null) robot.leftBack.setPower(lb);
        if (robot.rightFront != null) robot.rightFront.setPower(rf);
        if (robot.rightBack != null) robot.rightBack.setPower(rb);

    }
}
