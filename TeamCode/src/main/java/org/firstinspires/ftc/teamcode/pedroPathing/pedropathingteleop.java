package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.hardware.limelightvision.*;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Pedro Hybrid TeleOp", group = "TeleOp")
public class pedropathingteleop extends OpMode {

    // ===== PIDF COEFFICIENTS (TUNE THESE) =====
    public static double kP = 9.5;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 13.5;




    // Target velocity (ticks per second)


    final static double a = Math.PI*(47.0/180.0);
    static double Tx = 2.72621408;
    final static double Ty = 1.65735 + 0.1 - 0.432;
    final static double g = 9.8;

    public static double equationthing = (Tx/Math.cos(a)) * Math.sqrt((g)/(2.0*Tx*Math.tan(a)-2.0*Ty)); //target velocity in m/s
    public static double TARGET_VELOCITY = 2 * 1.2 * - (equationthing / (Math.PI * 0.096)) * 28.0; // converted to ticks/s

    public static double boosterVelocity = -1000;



    // ===== DRIVE MOTORS =====
    private DcMotor leftFront, rightFront, leftBack, rightBack;

    // ===== MECHANISMS =====
    private DcMotorEx shooter;
    private DcMotorEx shooter2;
    PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);

    private DcMotor booster;
    private DcMotor frontIntake;

    private Servo led, led2;
    private ColorSensor colorSensor;

    private Limelight3A limelight;

    // ===== PEDRO =====
    private Follower follower;
    private boolean autoActive = false;

    private PathChain currentPath;

    // ===== PRESETS =====
    private static class Preset {
        Pose pose;
        double headingDeg;

        Preset(double x, double y, double headingDeg) {
            this.pose = new Pose(x, y, Math.toRadians(headingDeg));
            this.headingDeg = headingDeg;
        }
    }

    private List<Preset> presets = new ArrayList<>();
    private Preset currentTarget;

    // ===== STATES =====
    private boolean limelightLock = false;
    private boolean lastX1 = false;
    private boolean lastCancel = false;
    private boolean lastSnap = false;
    private boolean lastPreset = false;

    private int intakeState = 0;
    private boolean lastLeftTriggerPressed = false;

    private boolean forwardBoosterRunning = false;
    private boolean reverseBoosterRunning = false;
    private long forwardBoosterStartTime = 0;
    private long reverseBoosterStartTime = 0;

    private static final long FORWARD_BOOSTER_DURATION_MS = 240;
    private static final long REVERSE_BOOSTER_DURATION_MS = 150;

    private static final double STICK_DEADZONE = 0.1;

    @Override
    public void init() {

        leftFront  = hardwareMap.get(DcMotor.class, "leftfront_wheel");
        leftBack   = hardwareMap.get(DcMotor.class, "leftback_wheel");
        rightFront = hardwareMap.get(DcMotor.class, "rightfront_wheel");
        rightBack  = hardwareMap.get(DcMotor.class, "rightback_wheel");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter  = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        // Apply PIDF coefficients
        PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        boolean shooterOn = false;

        booster  = hardwareMap.get(DcMotor.class, "booster");
        frontIntake = hardwareMap.get(DcMotor.class, "frontintake");

        led = hardwareMap.get(Servo.class, "led");
        led2 = hardwareMap.get(Servo.class, "led2");
        colorSensor = hardwareMap.get(ColorSensor.class, "color");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        limelight.pipelineSwitch(0);

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(72,72,0));

        presets.add(new Preset(100,150,45));
    }

    @Override
    public void loop() {

        follower.update(); // ALWAYS FIRST

        Tx = Math.pow(Math.pow(follower.getPose().getX()*0.0354,2) + Math.pow(follower.getPose().getY()*0.0354,2),0.5);

        equationthing = (Tx/Math.cos(a)) * Math.sqrt((g)/(2.0*Tx*Math.tan(a)-2.0*Ty)); //target velocity in m/s
        TARGET_VELOCITY = 2 * 1.2 * - (equationthing / (Math.PI * 0.096)) * 28.0; // converted to ticks/s

        // =========================================
        // CANCEL AUTO (FULL STOP)
        // gamepad2.b
        // =========================================

        boolean cancelPressed = gamepad2.b;

        if (cancelPressed && !lastCancel) {
            autoActive = false;

            leftFront.setPower(0);
            leftBack.setPower(0);
            rightFront.setPower(0);
            rightBack.setPower(0);
        }
        lastCancel = cancelPressed;

        // =========================================
        // CHECK AUTO FINISH
        // =========================================

        if (autoActive && !follower.isBusy()) {
            autoActive = false;
        }

        // =========================================
        // SNAP TO HEADING (gamepad2.left_bumper)
        // =========================================

        boolean snapPressed = gamepad2.left_bumper;

        if (snapPressed && !lastSnap && !autoActive) {
            rotateToHeading(90);
            autoActive = true;
        }
        lastSnap = snapPressed;

        // =========================================
        // MOVE TO PRESET (gamepad2.a)
        // =========================================

        boolean presetPressed = gamepad2.a;

        if (presetPressed && !lastPreset && !autoActive) {
            currentTarget = findClosestPreset(follower.getPose());
            moveToPreset(currentTarget);
            autoActive = true;
        }
        lastPreset = presetPressed;

        // =========================================
        // MANUAL DRIVE (ONLY IF NOT AUTO)
        // =========================================

        if (!autoActive) {

            double heading = follower.getPose().getHeading();

            double rawY = applyDeadzone(gamepad1.left_stick_y);
            double rawX = applyDeadzone(-gamepad1.left_stick_x);
            double rawRx = applyDeadzone(-gamepad1.right_stick_x);

            double y = Math.copySign(rawY * rawY, rawY);
            double x = Math.copySign(rawX * rawX, rawX);
            double rx = Math.copySign(rawRx * rawRx, rawRx);

            if (limelightLock) {
                rx += getLimelightRotation();
            }

            double rotatedX = x * Math.cos(heading) - y * Math.sin(heading);
            double rotatedY = x * Math.sin(heading) + y * Math.cos(heading);

            double denominator = Math.max(
                    Math.abs(rotatedY) + Math.abs(rotatedX) + Math.abs(rx),
                    1.0
            );

            leftFront.setPower((rotatedY + rotatedX + rx) / denominator);
            leftBack.setPower((rotatedY - rotatedX + rx) / denominator);
            rightFront.setPower((rotatedY - rotatedX - rx) / denominator);
            rightBack.setPower((rotatedY + rotatedX - rx) / denominator);
        }

        // =========================================
        // INTAKE
        // =========================================

        boolean lt = gamepad2.left_trigger > 0.5;

        if (lt && !lastLeftTriggerPressed)
            intakeState = (intakeState == 2) ? 0 : 2;

        lastLeftTriggerPressed = lt;

        frontIntake.setPower(
                -(intakeState == 1 ? -1.0 :
                        intakeState == 2 ? 1.0 : 0.0)
        );

        // =========================================
        // BOOSTER TIMING
        // =========================================

        long now = System.currentTimeMillis();
        telemetry.addData("Right Bumper", gamepad2.right_bumper);
        telemetry.addData("forwardBoosterRunning", forwardBoosterRunning);

        if(gamepad2.right_bumper) {
            telemetry.addData("forwardBoosterRunning motor not running ", forwardBoosterRunning);
            forwardBoosterRunning = true;



           shooter.setVelocity(TARGET_VELOCITY);
            shooter2.setVelocity(TARGET_VELOCITY);

        pidf = new PIDFCoefficients(kP, kI, kD, kF);
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

            booster.setPower(boosterVelocity);



            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.update();
        }

        if(gamepad2.left_bumper) {
            telemetry.addData("forwardBoosterRunning motor running ", forwardBoosterRunning);
            booster.setPower(0);
        }

        // =========================================
        // TELEMETRY
        // =========================================

        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading",
                Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("Shooter1 Velocity", shooter.getVelocity());
        telemetry.addData("Shooter2 Velocity", shooter2.getVelocity());
        telemetry.addData("Auto Active", autoActive);
        telemetry.update();
    }

    // =========================================
    // PEDRO ROTATE
    // =========================================

    private void rotateToHeading(double targetHeadingDeg) {

        Pose start = follower.getPose();

        // Add tiny forward offset (0.1 inches)
        Pose end = new Pose(
                start.getX() + 0.1,
                start.getY(),
                start.getHeading()
        );

        PathChain rotatePath = follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setConstantHeadingInterpolation(
                        Math.toRadians(targetHeadingDeg)
                )
                .build();

        follower.followPath(rotatePath, true);
    }

    // =========================================
    // MOVE TO PRESET
    // =========================================

    private void moveToPreset(Preset preset) {

        currentPath = follower.pathBuilder()
                .addPath(new BezierLine(
                        follower.getPose(),
                        preset.pose
                ))
                .setConstantHeadingInterpolation(
                        Math.toRadians(preset.headingDeg)
                )
                .build();

        follower.followPath(currentPath, true);
    }

    private double applyDeadzone(double value){
        return Math.abs(value) > STICK_DEADZONE ? value : 0.0;
    }

    private double getLimelightRotation(){
        LLResult result = limelight.getLatestResult();
        if(result == null || !result.isValid()) return 0.0;

        for(LLResultTypes.FiducialResult tag : result.getFiducialResults()){
            if(tag.getFiducialId() == 24){
                double tx = result.getTx();
                return -tx * 0.02;
            }
        }
        return 0.0;
    }

    private Preset findClosestPreset(Pose currentPose){
        Preset closest = null;
        double bestDist = Double.MAX_VALUE;

        for(Preset p : presets){
            double dx = currentPose.getX() - p.pose.getX();
            double dy = currentPose.getY() - p.pose.getY();
            double dist = Math.hypot(dx, dy);

            if(dist < bestDist){
                bestDist = dist;
                closest = p;
            }
        }
        return closest;
    }
}