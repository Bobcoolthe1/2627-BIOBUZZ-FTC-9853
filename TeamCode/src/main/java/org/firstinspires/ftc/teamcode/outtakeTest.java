package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
@TeleOp(name = "Outtake Test", group = "Test")
public class outtakeTest extends LinearOpMode {

    DcMotorEx outtake;
    CRServoImplEx outtakeMiddle;
    ServoImplEx turretServo;
    private double motorPower = 1500;
    private double servoPos = 0;

    @Override
    public void runOpMode() {

        outtake = hardwareMap.get(DcMotorEx.class, "O");
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake.setMotorType(MotorConfigurationType.getMotorType(RevRobotics20HdHexMotor.class));
        outtake.setCurrentAlert(5000.0, CurrentUnit.MILLIAMPS);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // P=15 (Aggressive response), I=3 (Correction), D=0, F=11.7 (Calculated for REV HD Hex)
        outtake.setVelocityPIDFCoefficients(12, 0.75, 0.0, 11.7);
        outtake.setTargetPositionTolerance(2);

        outtakeMiddle = hardwareMap.get(CRServoImplEx.class, "HS");
        outtakeMiddle.setDirection(CRServoImplEx.Direction.REVERSE);
        turretServo = hardwareMap.get(ServoImplEx.class, "TS");

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_up) {
                motorPower += 10;
                sleep(250);
            }
            if (gamepad1.dpad_down) {
                motorPower -= 10;
                sleep(250);
            }
            outtake.setVelocity(motorPower,AngleUnit.DEGREES);

            if (gamepad1.dpad_left) {
                servoPos -= 10;
                sleep(250);
            }
            if (gamepad1.dpad_right) {
                servoPos += 10;
                sleep(250);
            }
            turretServo.setPosition(servoPos);

            outtakeMiddle.setPower(1);

            telemetry.addData("setVel",motorPower);
            telemetry.addData("serPos",servoPos);
            double a = outtake.getVelocity(AngleUnit.DEGREES);
            double b = outtake.getVelocity();
            telemetry.addData("Motor:", outtake.getDeviceName());
            telemetry.addData("Velocity (deg/s)", a);
            telemetry.addData("Velocity (tick/s)", b);
            telemetry.update();
        }
    }
}
