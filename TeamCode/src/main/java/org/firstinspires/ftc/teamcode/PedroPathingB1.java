package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp
public class PedroPathingB1 extends OpMode {

    private Follower follower;
    private Timer pathTimer, opModeTimer;

    // Shooter and mechanism hardware
    private DcMotorEx shooter;
    private DcMotorEx booster;
    private Servo gate;

    // Shooting configuration
    private double targetTPS = 2800;       // 6000 RPM goBILDA motor
    private double velocityTolerance = 120; // ticks/sec
    private int ballsShot = 0;

    public enum PathState {
        DRIVE_STARTPOS_SHOOT_POS,
        SHOOT_SEQUENCE,
        POST_SHOOT,
        DRIVE_PICKUP_ONE
    }

    private PathState pathState;

    private final Pose startPose = new Pose(13.77265, 128.04612, Math.toRadians(140));
    private final Pose shootPose = new Pose(52.44151, 91.04118, Math.toRadians(140));
    private final Pose pickUpOnePose = new Pose(38.13344, 82.84184, Math.toRadians(-174));

    private PathChain driveStartPosShootPos, driveShootPosPickUpOnePos;

    // ======== PATH BUILDING ========
    public void buildPaths() {
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();

        driveShootPosPickUpOnePos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, pickUpOnePose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), pickUpOnePose.getHeading())
                .build();
    }

    // ======== STATE MACHINE ========
    public void statePathUpdate() {
        switch(pathState) {

            case DRIVE_STARTPOS_SHOOT_POS:
                follower.followPath(driveStartPosShootPos, true);
                setPathState(PathState.SHOOT_SEQUENCE);
                break;

            case SHOOT_SEQUENCE:
                // Always maintain flywheel velocity
                shooter.setVelocity(targetTPS);

                // Wait until flywheel reaches target velocity before starting first ball
                if (ballsShot == 0 && Math.abs(shooter.getVelocity() - targetTPS) > velocityTolerance) {
                    break; // wait in this loop until up to speed
                }

                double t = pathTimer.getElapsedTimeSeconds();
                double cycleTime = 1.75;                 // total per ball
                double currentBallTime = t - (ballsShot * cycleTime);

                // Match original timing: 0.10 + 0.45 + 0.20 + 1.0 = 1.75
                if (currentBallTime < 0.10) {
                    // optional predelay before booster
                }
                else if (currentBallTime < 0.55) {       // 0.10 + 0.45
                    booster.setPower(-0.5);
                }
                else if (currentBallTime < 0.75) {       // +0.20
                    booster.setPower(0);
                }
                else if (currentBallTime < 1.75) {       // +1.00
                    gate.setPosition(0.3);
                }
                else {
                    gate.setPosition(0.7);
                    ballsShot++;
                }

                // After 3 balls, transition to POST_SHOOT
                if (ballsShot >= 3) {
                    shooter.setVelocity(0);
                    setPathState(PathState.POST_SHOOT);
                }
                break;

            case POST_SHOOT:
                follower.followPath(driveShootPosPickUpOnePos, true);
                setPathState(PathState.DRIVE_PICKUP_ONE);
                break;

            case DRIVE_PICKUP_ONE:
                if (!follower.isBusy()) {
                    telemetry.addLine("Done driving after shooting");
                }
                break;
        }
    }

    // ======== HELPER ========
    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }

    // ======== INIT ========
    @Override
    public void init() {
        pathTimer = new Timer();
        opModeTimer = new Timer();

        follower = Constants.createFollower(hardwareMap);

        // Initialize hardware
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        booster = hardwareMap.get(DcMotorEx.class, "booster");
        gate = hardwareMap.get(Servo.class, "gate");

        buildPaths();
        follower.setPose(startPose);

        pathState = PathState.DRIVE_STARTPOS_SHOOT_POS;
    }

    @Override
    public void start() {
        setPathState(PathState.DRIVE_STARTPOS_SHOOT_POS);
    }

    // ======== LOOP ========
    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.addData("Balls Shot", ballsShot);
        //telemetry.addData("Shooter TPS", shooter.getVelocity());
        telemetry.addData("Path Timer", pathTimer.getElapsedTimeSeconds());
    }
}
