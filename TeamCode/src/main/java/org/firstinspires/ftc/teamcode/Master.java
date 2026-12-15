package org.firstinspires.ftc.teamcode;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.motors.RevRobotics20HdHexMotor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import com.qualcomm.hardware.dfrobot.HuskyLens;

import java.util.ArrayList;
import java.util.ArrayDeque;
import java.util.Deque;
public class Master{
    private final LinearOpMode opmode;
    private final DcMotorEx frontLeft, frontRight, backLeft, backRight, outtake, intake, conveyor;
    private final CRServoImplEx outtakeMiddle, outtakeLeft, outtakeRight;
    private final ServoImplEx turretServo;
    private boolean red,type,ready;
    private boolean state = false;
    public double tag;
    private double pollenEquation, nectarEquation;
    GoBildaPinpointDriver OP;
    private Limelight3A limelight;
    private HuskyLens huskyLens;
    VoltageSensor batteryVoltage;
    //Movement Constants
    private final double positionTolerance = 0.5;
    private final double angleTolerance = 1;

    //Aim Constants
    private double GoalX = 10;
    private double GoalY = 10;

    public void cords(double X, double Y, double Degrees) {
        double powerScale;
        while (opmode.opModeIsActive()) {
            OP.update();
            Pose2D op = OP.getPosition();

            double heading = -op.getHeading(AngleUnit.RADIANS);
            double currentX = -op.getY(DistanceUnit.INCH);
            double currentY = op.getX(DistanceUnit.INCH);

            double deltaX = X - currentX;
            double deltaY = Y - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            double dirX = distance > 1e-6 ? deltaX / distance : 0;
            double dirY = distance > 1e-6 ? deltaY / distance : 0;

            double cosH = Math.cos(heading);
            double sinH = Math.sin(heading);

            double robotX = dirX * cosH - dirY * sinH;
            double robotY = dirX * sinH + dirY * cosH;

            powerScale = 0.0404292*distance + 0.0297;

            if(distance >= 24){
                powerScale = 1;
            }
            powerScale = Math.max(powerScale,0.1);

            robotX = robotX * powerScale;
            robotY = robotY * powerScale;

            if(distance < positionTolerance){
                robotX = 0;
                robotY = 0;
            }

            //Turn
            double headingDegrees = -op.getHeading(AngleUnit.DEGREES);
            double error = wrapAngle(Degrees - headingDegrees);

            double turnScale = 0.008*Math.abs(error) + 0.18;
            turnScale = Math.min(1, turnScale);

            double turnPower = (error < 0) ? -turnScale : turnScale;

            if(Math.abs(error) < angleTolerance){
                turnPower = 0;
            }

            //Breakable
            if (distance < positionTolerance && Math.abs(error) < angleTolerance) {
                break;
            }
            if (opmode.gamepad1.right_trigger > 0) {
                stopMotors();
                break;
            }

            double denom = Math.max(Math.abs(robotY) + Math.abs(robotX) + Math.abs(turnPower), 1);
            double fl = (robotY + robotX + turnPower) / denom;
            double bl = (robotY - robotX + turnPower) / denom;
            double fr = (robotY - robotX - turnPower) / denom;
            double br = (robotY + robotX - turnPower) / denom;

            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            backLeft.setPower(bl);
            backRight.setPower(br);

            // Telemetry
            opmode.telemetry.addData("Distance", distance);
            opmode.telemetry.addData("Heading Error", error);
            opmode.telemetry.update();
        }
        stopMotors();
    }
    public void motorInitialize(DcMotorEx motor){
        motor.setMotorType(MotorConfigurationType.getMotorType(RevRobotics20HdHexMotor.class));
        motor.setCurrentAlert(5000.0, CurrentUnit.MILLIAMPS);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // P=15 (Aggressive response), I=3 (Correction), D=0, F=11.7 (Calculated for REV HD Hex)
        motor.setVelocityPIDFCoefficients(12, 0.75, 0.0, 11.7);
        motor.setTargetPositionTolerance(2);
    }
    public void motorInfo(DcMotorEx motor){
        double a = motor.getVelocity(AngleUnit.DEGREES);
        double b = motor.getVelocity();
        opmode.telemetry.addData("Motor:", motor.getDeviceName());
        opmode.telemetry.addData("Velocity (deg/s)", a);
        opmode.telemetry.addData("Velocity (tick/s)", b);
    }
    public void hivedetect(){
        OP.update();
        Pose2D op = OP.getPosition();
        double currentY = op.getX(DistanceUnit.INCH);

        if(red) {
            if(currentY > 60){
               GoalX = 0;
               GoalY = 0;
            }else{
                GoalX = 0;
                GoalY = 0;
            }
        }
        if(!red) {
            if(currentY > 60){
                GoalX = 0;
                GoalY = 0;
            }else{
                GoalX = 0;
                GoalY = 0;
            }
        }
    }
    public int ballColor(){
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            opmode.telemetry.addLine("None");
            return -1;
        }
        int ballResult = -1;
        double[] pythonOut = result.getPythonOutput();
        if (pythonOut != null && pythonOut.length > 0 && pythonOut[0] >= 0) {
            ballResult = (int) Math.round(pythonOut[0]);
        } else {
            if (result.getClassifierResults() != null
                    && !result.getClassifierResults().isEmpty()) {
                ballResult = result.getClassifierResults().get(0).getClassId();
            }
        }
        if(ballResult == 0){
            opmode.telemetry.addLine("Pollen - Yellow");
        }else if(ballResult == 1){
            opmode.telemetry.addLine("Nectar - Red");
        }else if(ballResult == 2){
            opmode.telemetry.addLine("Nectar - Blue");
        }else{
            opmode.telemetry.addLine("None");
        }
        return ballResult;
    }
    private void stopMotors() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
    public void locChange(double x, double y, double heading){
        Pose2D start = new Pose2D(DistanceUnit.INCH,-y,-x,AngleUnit.DEGREES,heading);
        OP.setPosition(start);
    }
    public void setReady(boolean ready) {
        this.ready = ready;
    }
    public void setPollenVelocity(double velocity) {
        this.pollenEquation = velocity;
    }
    public void setNectarVelocity(double velocity) {
        this.nectarEquation = velocity;
    }
    public void outtake(int[] balls) {
        if (balls == null || balls.length == 0) {
            outtakeState = OuttakeState.POLLEN;
            ready = true;
            while (opmode.opModeIsActive() && outtakeState != OuttakeState.OFF) {
                updateOuttake();
                opmode.idle();
            }
            return;
        }

        for (int ball : balls) {
            if (ball == 1) {
                outtakeState = OuttakeState.NECTAR;
            } else {
                outtakeState = OuttakeState.POLLEN;
            }
            ready = true;
            while (opmode.opModeIsActive() && outtakeState != OuttakeState.OFF) {
                updateOuttake();
                opmode.idle();
            }
        }
    }
    public double map(double value,
                             double inMin, double inMax,
                             double outMin, double outMax) {
        return (value - inMin) * (outMax - outMin)
                / (inMax - inMin) + outMin;
    }
    public void updateTurret() {
        Pose2D op = OP.getPosition();
        double robotHeading = -op.getHeading(AngleUnit.DEGREES);
        double currentX = -op.getY(DistanceUnit.INCH);
        double currentY = op.getX(DistanceUnit.INCH);


        double dis = 5.118; //Distance in inches of turret center from robot center
        double TURRET_ANGLE_FROM_CENTER = 200; //Degree offest of turret from (0-360)
        double angle = wrapAngle(unwrapAngle(robotHeading) + TURRET_ANGLE_FROM_CENTER);

        double offestX = dis * Math.cos(Math.toRadians(angle));
        double offestY = dis * Math.sin(Math.toRadians(angle));

        double turretX = currentX + offestX;
        double turretY = currentY + offestY;

        hivedetect();
        double goalAngle = Math.toDegrees(
                Math.atan2(GoalY - turretY, GoalX - turretX)
        );

        /*
        double zeroOffest = 90; //I would guess until right.
        double turretAngle = goalAngle - robotHeading + zeroOffest;

        turretAngle = wrapAngle(turretAngle);

        double max = 0.888; //Pos at 360, u will need to find
        double pos = ((turretAngle + 180) / 360.0) * max;

        pos = Math.max(0, Math.min(max, pos));
         */

        double turretAngle = wrapAngle(goalAngle - robotHeading + 90);
        double max = 0.888;
        double pos = ((turretAngle + 180) / 360.0) * max;
        pos = Math.max(0, Math.min(max, pos));
        turretServo.setPosition(pos);

        opmode.telemetry.addData("TurretAngle", angle);
        opmode.telemetry.addData("GoalAngle", goalAngle);
        opmode.telemetry.addData("Servo Pos", pos);
        opmode.telemetry.addData("RobotPos:", "(%.2f, %.2f)", currentX, currentY);
        opmode.telemetry.addData("TurretPos:", "(%.2f, %.2f)", turretX, turretY);
    }
    public static double wrapAngle(double angle) {
        while(angle > 180) {
            angle -= 360;
        }
        while(angle <= -180) {
            angle += 360;
        }
        return angle;
    }
    public static double unwrapAngle(double angle) {
        if(angle < 0) {
            angle += 360;
        }
        return angle;
    }

    public enum OuttakeState {
        OFF,
        IDLE,
        EXPEL,
        POLLEN,
        NECTAR,
        SHOT
    }
    public OuttakeState outtakeState = OuttakeState.IDLE;
    private final ElapsedTime timer = new ElapsedTime();
    double outtakeVelocity;
    double outtakeThreshold; // Threshold for stability
    double outtakeError;
    double shotTime = 0;
    public void updateOuttake(){
        switch (outtakeState) {
            case OFF:
                outtake.setPower(0);
                conveyor.setPower(0);
                outtakeMiddle.setPower(0);
                break;
            case IDLE:
                outtake.setPower(0);
                conveyor.setPower(0);
                outtakeMiddle.setPower(0);
                break;
            case EXPEL:
                outtake.setPower(-1);
                conveyor.setPower(-1);
                outtakeMiddle.setPower(-1);
                break;
            case POLLEN:
                intakeState = intakeState.OFF;
                shotTime = 2.5;
                conveyor.setPower(0);
                outtake.setVelocity(pollenEquation);

                outtakeVelocity = outtake.getVelocity();
                outtakeThreshold = 15; // Threshold for stability
                outtakeError = Math.abs(pollenEquation - outtakeVelocity);

                if (outtakeError < outtakeThreshold && ready){
                    timer.reset();
                    outtakeState = OuttakeState.SHOT;
                }
                break;
            case NECTAR:
                intakeState = intakeState.OFF;
                shotTime = 2.5;
                conveyor.setPower(0);
                outtake.setVelocity(nectarEquation);

                outtakeVelocity = outtake.getVelocity();
                outtakeThreshold = 15; // Threshold for stability
                outtakeError = Math.abs(nectarEquation - outtakeVelocity);

                if (outtakeError < outtakeThreshold && ready) {
                    timer.reset();
                    outtakeState = OuttakeState.SHOT;
                }
                break;
            case SHOT:
                outtakeMiddle.setPower(1);
                conveyor.setPower(1);

                if(timer.seconds() > shotTime){
                    ready = false;
                    outtakeState = OuttakeState.OFF;
                }
                break;
        }
    }

    public enum IntakeState {
        OFF,
        IDLE,
        EXPEL,
        INTAKE
    }
    public IntakeState intakeState = IntakeState.IDLE;
    public void updateIntake(){
        switch (intakeState) {
            case OFF:
                intake.setPower(0);
                break;
            case IDLE:
                intake.setPower(0);
                break;
            case EXPEL:
                conveyor.setPower(-1);
                intake.setPower(-1);
                break;
            case INTAKE:
                conveyor.setPower(1);
                intake.setPower(1);
                outtakeMiddle.setPower(-1);
                break;
        }
    }

    public Master(LinearOpMode opmode,
                  DcMotorEx frontLeft,
                  DcMotorEx frontRight,
                  DcMotorEx backLeft,
                  DcMotorEx backRight,
                  DcMotorEx outtake,
                  DcMotorEx intake,
                  CRServoImplEx outtakeMiddle,
                  DcMotorEx conveyor,
                  CRServoImplEx outtakeLeft,
                  CRServoImplEx outtakeRight,
                  GoBildaPinpointDriver OP,
                  VoltageSensor batteryVoltage,
                  Limelight3A limelight,
                  ServoImplEx turretServo,
                  HuskyLens huskyLens,
                  boolean type,
                  boolean red,
                  boolean ready,
                  double pollenEquation,
                  double nectarEquation


    ){
        this.opmode = opmode;
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
        this.outtake = outtake;
        this.intake = intake;
        this.outtakeMiddle = outtakeMiddle;
        this.conveyor = conveyor;
        this.outtakeLeft = outtakeLeft;
        this.outtakeRight = outtakeRight;
        this.OP = OP;
        this.batteryVoltage = batteryVoltage;
        this.limelight = limelight;
        this.huskyLens = huskyLens;
        this.turretServo = turretServo;
        this.type = type;
        this.red = red;
        this.ready = ready;
        this.pollenEquation = pollenEquation;
        this.nectarEquation = nectarEquation;
    }

    public Master(LinearOpMode opmode,
                  DcMotorEx frontLeft,
                  DcMotorEx frontRight,
                  DcMotorEx backLeft,
                  DcMotorEx backRight,
                  DcMotorEx outtake,
                  DcMotorEx intake,
                  CRServoImplEx outtakeMiddle,
                  DcMotorEx conveyor,
                  CRServoImplEx outtakeLeft,
                  CRServoImplEx outtakeRight,
                  GoBildaPinpointDriver OP,
                  VoltageSensor batteryVoltage,
                  Limelight3A limelight,
                  ServoImplEx turretServo,
                  HuskyLens huskyLens,
                  boolean type,
                  boolean red,
                  double pollenEquation,
                  double nectarEquation) {
        this(opmode, frontLeft, frontRight, backLeft, backRight,
                outtake, intake, outtakeMiddle, conveyor,
                outtakeLeft, outtakeRight, OP, batteryVoltage,
                limelight, turretServo, huskyLens, type, red, false,
                pollenEquation, nectarEquation);
    }
}