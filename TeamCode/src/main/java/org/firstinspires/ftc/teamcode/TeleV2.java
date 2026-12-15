package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.motors.GoBILDA5201Series;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.ServoImpl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.lang.reflect.Array;

@TeleOp(name = "Tele",group = "1")
public class
TeleV2 extends LinearOpMode {
    private DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx outtake, intake, conveyor;
    private CRServoImplEx outtakeLeft, outtakeRight, outtakeMiddle;
    private ServoImplEx turretServo;
    private HuskyLens huskylens;
    private Limelight3A limelight;
    private GoBildaPinpointDriver OP;
    private VoltageSensor VS;

    //Master Variables
    private boolean red = true;
    private boolean type = true;
    private boolean ready = false;
    private double tag = 0;
    private double pollenEquation = 1810;
    private double nectarEquation = 1800;
    private boolean expel = false;

    //Toggle Variables
    private boolean intakeOn = false;
    private boolean lastButton1 = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean outtakeOn = false;
    private boolean lastButton2 = false;
    private boolean controllerOn = false;
    private boolean lastButton3 = false;

    // Tele-Op Variables
    private double y = 0;
    private double x = 0;
    private double rx = 0;

    @Override
    public void runOpMode() {

        frontLeft = hardwareMap.get(DcMotorEx.class, "FL");
        frontRight = hardwareMap.get(DcMotorEx.class, "FR");
        backLeft = hardwareMap.get(DcMotorEx.class, "BL");
        backRight = hardwareMap.get(DcMotorEx.class, "BR");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake = hardwareMap.get(DcMotorEx.class, "O");
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //TODO: Find Optimal values
        // P=15 (Aggressive response), I=3 (Correction), D=0, F=11.7 (Calculated for REV HD Hex)
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = hardwareMap.get(DcMotorEx.class, "I");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        conveyor = hardwareMap.get(DcMotorEx.class,"CS");
        conveyor.setDirection(CRServo.Direction.REVERSE);

        outtakeMiddle = hardwareMap.get(CRServoImplEx.class,"OM");
        outtakeMiddle.setDirection(CRServo.Direction.REVERSE);
        outtakeLeft = hardwareMap.get(CRServoImplEx.class,"OL");
        outtakeLeft.setDirection(CRServo.Direction.FORWARD);
        outtakeRight = hardwareMap.get(CRServoImplEx.class,"OR");
        outtakeRight.setDirection(CRServo.Direction.FORWARD);
        turretServo = hardwareMap.get(ServoImplEx.class,"TS");
        turretServo.setDirection(Servo.Direction.FORWARD);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        OP = hardwareMap.get(GoBildaPinpointDriver.class, "OP");
        OP.setOffsets(-159.4, -88.6, DistanceUnit.MM);
        OP.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        OP.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        OP.resetPosAndIMU();

        VS = hardwareMap.voltageSensor.iterator().next();

        Master master = new Master(
                this,
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                outtake,
                intake,
                outtakeMiddle,
                conveyor,
                outtakeLeft,
                outtakeRight,
                OP,
                VS,
                limelight,
                turretServo,
                huskylens,
                type,
                red,
                ready,
                pollenEquation,
                nectarEquation
        );

        waitForStart();

        while (opModeIsActive()) {
            //Toggles between Controller Orientation
            if (gamepad1.left_bumper && !lastButton3) {
                controllerOn = !controllerOn;
            }
            lastButton3 = gamepad1.left_bumper;
            if (controllerOn) {
                y  = -gamepad1.left_stick_y;
                x  = gamepad1.left_stick_x;
                rx = gamepad1.right_stick_x;
            } else {
                y  = -gamepad1.right_stick_y;
                x  = gamepad1.right_stick_x;
                rx = gamepad1.left_stick_x;
            }

            //Basic Mecnuam Code (Not Field Centric)
            double frontLeftPower  = y + x + rx;
            double backLeftPower   = y - x + rx;
            double frontRightPower = y - x - rx;
            double backRightPower  = y + x - rx;
            double max = Math.max(1.0,
                    Math.max(Math.abs(frontLeftPower),
                            Math.max(Math.abs(backLeftPower),
                                    Math.max(Math.abs(frontRightPower),
                                            Math.abs(backRightPower)))));
            frontLeft.setPower(frontLeftPower / max);
            backLeft.setPower(backLeftPower / max);
            frontRight.setPower(frontRightPower / max);
            backRight.setPower(backRightPower / max);

            //Outtakes Pollen
            //This works by waiting for a second press of the "a" button to allow for the pollen to get shot
            if(gamepad1.a && !lastA && master.outtakeState != Master.OuttakeState.SHOT){
                if(master.outtakeState == Master.OuttakeState.POLLEN){
                    master.setReady(true);
                }else{
                    master.setReady(false);
                    master.outtakeState = Master.OuttakeState.POLLEN;
                }
            }
            lastA = gamepad1.a;

            //Outtakes Nectar
            //This works by waiting for a second press of the "a" button to allow for the nectar to get shot.
            if(gamepad1.b && !lastB && master.outtakeState != Master.OuttakeState.SHOT){
                if(master.outtakeState == Master.OuttakeState.NECTAR){
                    master.setReady(true);
                }else{
                    master.setReady(false);
                    master.outtakeState = Master.OuttakeState.NECTAR;
                }
            }
            lastB = gamepad1.b;

            //Turns Intake (ON/OFF)
            if (gamepad1.y && !lastButton1) {
                intakeOn = !intakeOn;
            }
            lastButton1 = gamepad1.y;
            if (intakeOn) {
                master.intakeState = Master.IntakeState.INTAKE;
            } else {
                master.intakeState = Master.IntakeState.OFF;
            }

            //Allows second drivers to change the shotting equation for the balls.
            if(gamepad2.dpad_left && !lastDpadLeft){
                pollenEquation = pollenEquation - 10;
                master.setPollenVelocity(pollenEquation);
            }
            lastDpadLeft = gamepad2.dpad_left;
            if(gamepad2.dpad_right && !lastDpadRight){
                pollenEquation = pollenEquation + 10;
                master.setPollenVelocity(pollenEquation);
            }
            lastDpadRight = gamepad2.dpad_right;
            if(gamepad2.dpad_up && !lastDpadUp){
                nectarEquation = nectarEquation + 10;
                master.setNectarVelocity(nectarEquation);
            }
            lastDpadUp = gamepad2.dpad_up;
            if(gamepad2.dpad_down && !lastDpadDown){
                nectarEquation = nectarEquation - 10;
                master.setNectarVelocity(nectarEquation);
            }
            lastDpadDown = gamepad2.dpad_down;

            //Expels the balls.
            if(gamepad2.left_bumper){
                master.outtakeState = Master.OuttakeState.EXPEL;
                master.intakeState = Master.IntakeState.EXPEL;
            }
            if(gamepad2.right_bumper){
                master.outtakeState = Master.OuttakeState.OFF;
                master.intakeState = Master.IntakeState.OFF;
            }

            //Enums from the MASTER file
            master.updateOuttake();
            master.updateIntake();
            master.updateTurret();


            //Data that shows up on the driver station
            OP.update();
            Pose2D op = OP.getPosition();
            double heading = -op.getHeading(AngleUnit.DEGREES);
            double currentX = -op.getY(DistanceUnit.INCH);
            double currentY = op.getX(DistanceUnit.INCH);
            telemetry.addData("X",currentX);
            telemetry.addData("Y",currentY);
            telemetry.addData("Heading",heading);
            telemetry.addData("Red?",red);
            telemetry.addData("turretPos",turretServo.getPosition());
            telemetry.addData("PE",pollenEquation);
            telemetry.addData("NE",nectarEquation);
            telemetry.update();
        }
    }
}