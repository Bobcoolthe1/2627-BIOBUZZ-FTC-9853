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
    private boolean red;
    private boolean type;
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
    private double GoalX = 0;
    private double GoalY = 0;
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
        this.pollenEquation = pollenEquation;
        this.nectarEquation = nectarEquation;
    }
    public void setPollenEquation(double value) {
        this.pollenEquation = value;
    }
    public void setNectarEquation(double value) {
        this.nectarEquation = value;
    }
    public double getPollenEquation() {
        return pollenEquation;
    }
    public double getNectarEquation() {
        return nectarEquation;
    }
    public void cords(double X, double Y, double Degrees) {
        double powerScale;
        while (opmode.opModeIsActive()) {
            OP.update();
            Pose2D op = OP.getPosition();

            double heading = -op.getHeading(AngleUnit.RADIANS);
            double currentX = -op.getY(DistanceUnit.INCH);
            double currentY = -op.getX(DistanceUnit.INCH);

            double deltaX = X - currentX;
            double deltaY = Y - currentY;
            double distance = Math.hypot(deltaX, deltaY);
            double dirX = deltaX / distance;
            double dirY = deltaY / distance;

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
            double error = Degrees - headingDegrees;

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
    double equation;
    long sleep;
    public void outtake(int[] array) {
        for (int i = 0; i < array.length; i++) {

            equation = (array[i] == 0) ? pollenEquation : nectarEquation;
            outtake.setVelocity(equation);

            while(opmode.opModeIsActive()) {

                double vel = outtake.getVelocity();
                double threshold = 15; // Increased threshold for stability
                double error = Math.abs(equation - vel);

                if (error < threshold) {
                    outtakeMiddle.setPower(1);
                    conveyor.setPower(1);
                    opmode.telemetry.addLine("Outtaking");
                    sleep = (array[i] == 0) ? 450 : 300;
                    opmode.sleep(sleep);
                    outtake.setVelocity(0);
                    outtakeMiddle.setPower(0);
                    conveyor.setPower(0);
                    break;
                }
                if(opmode.gamepad2.x){
                    break;
                }
                opmode.telemetry.addData("Target",equation);
                opmode.telemetry.addData("Current",vel);
                opmode.telemetry.addData("Error",error);
                opmode.telemetry.update();
            }
        }
    }
    public void turret(){
        turretCam();

        OP.update();
        Pose2D op = OP.getPosition();
        double heading = -op.getHeading(AngleUnit.RADIANS);
        double currentX = -op.getY(DistanceUnit.INCH);
        double currentY = -op.getX(DistanceUnit.INCH);

        double angle = Math.atan2(GoalX - currentX, GoalY - currentY);
        while (angle < 0){
            angle += 360;
        }
        while (angle > 360){
            angle -= 360;
        }

        turretServo.setPosition(angle/360);
    }
    public void turretCam(){
        ArrayList<Integer> tag = new ArrayList<>();
        int pos = 0;

        HuskyLens.Block[] blocks = huskyLens.blocks();
        for (int i = 0; i < blocks.length; i++) {
            int value = blocks[i].id;
            tag.add(value);
        }

        if (tag.contains(0) || tag.contains(1) || tag.contains(2) || tag.contains(3)){
            GoalX = 10;
            GoalY = 10;
        }
        if (tag.contains(4) || tag.contains(5) || tag.contains(6) || tag.contains(7)){
            GoalX = 10;
            GoalY = 10;
        }
        if (tag.contains(8) || tag.contains(9) || tag.contains(10) || tag.contains(11)){
            GoalX = 10;
            GoalY = 10;
        }
        if (tag.contains(12) || tag.contains(13) || tag.contains(14) || tag.contains(15)){
            GoalX = 10;
            GoalY = 10;
        }
    }
    public int ballColor(){
        int ballResult = 4;
        for (int i = 0; i <= 2; i++){
            if(i == 0){
                ballResult = 3;
            }
            limelight.pipelineSwitch(i);
            opmode.sleep(50);

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                ballResult = i;
                break;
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
}