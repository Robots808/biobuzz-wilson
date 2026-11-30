package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Disabled
@TeleOp(name="just-drive", group="Robot")
public class just_drive extends LinearOpMode {

    HardwareIntake robot = new HardwareIntake(this);

    @Override
    public void runOpMode() {
        robot.init();

        while (!isStarted() && !isStopRequested()) {
            if (robot.imu == null) {
                telemetry.addLine("!!! NO IMU FOUND !!!");
            } else {
                telemetry.addLine("IMU Found! Field-centric drive ready.");
            }
            telemetry.update();
        }

        waitForStart();
        if (robot.imu != null) robot.imu.resetYaw();

        while (opModeIsActive()) {
            // Manual Drive Controls with deadzone
            double gamepadY = (Math.abs(gamepad1.left_stick_y) > 0.05) ? -gamepad1.left_stick_y : 0;
            double gamepadX = (Math.abs(gamepad1.left_stick_x) > 0.05) ? gamepad1.left_stick_x : 0;
            double gamepadRX = (Math.abs(gamepad1.right_stick_x) > 0.05) ? gamepad1.right_stick_x : 0;
            
            double x = gamepadX;
            double y = gamepadY;
            double rx = gamepadRX;

            double botHeading = 0;
            if (robot.imu != null) {
                botHeading = robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                if (gamepad1.options) robot.imu.resetYaw();
            }

            // Field-centric vs Robot-centric (Hold D-pad Up for Robot-Centric)
            double rotX, rotY;
            if (!gamepad1.dpad_up) {
                rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            } else {
                rotX = x;
                rotY = y;
            }

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
            double leftFrontPower = (rotY + rotX + rx) / denominator;
            double leftBackPower = (rotY - rotX + rx) / denominator;
            double rightFrontPower = (rotY - rotX - rx) / denominator;
            double rightBackPower = (rotY + rotX - rx) / denominator;

            robot.leftFront.setPower(leftFrontPower);
            robot.leftBack.setPower(leftBackPower);
            robot.rightFront.setPower(rightFrontPower);
            robot.rightBack.setPower(rightBackPower);

            telemetry.addData("Mode", gamepad1.dpad_up ? "Robot-Centric" : "Field-Centric");
            telemetry.addData("Heading", "%.1f Deg", Math.toDegrees(botHeading));
            telemetry.addData("LF Pwr", "%.2f", leftFrontPower);
            telemetry.addData("LB Pwr", "%.2f", leftBackPower);
            telemetry.addData("RF Pwr", "%.2f", rightFrontPower);
            telemetry.addData("RB Pwr", "%.2f", rightBackPower);
            telemetry.update();

            sleep(10);
        }
    }
}
