package org.firstinspires.ftc.teamcode.pedroPathing;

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

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Pedro TeleOp Preset Shooter Pro", group = "TeleOp")
public class pedropathingteleop extends OpMode {

    private Follower follower;
    private Timer timer;
    private DcMotorEx shooter;
    private DcMotorEx booster;
    private Servo gate;

    private boolean sequenceRunning = false;
    private boolean rpmReached = false;
    private long rpmStableStartTime = 0;
    private final long RPM_STABLE_DELAY_MS = 1000; // 1 second

    private int ballsShot = 0;
    private final double BALL_CYCLE_TIME = 1.75; // seconds per ball

    private class Preset {
        Pose pose;
        double rpm;

        Preset(double x, double y, double headingDeg, double rpm) {
            this.pose = new Pose(x, y, Math.toRadians(headingDeg));
            this.rpm = rpm;
        }
    }

    private List<Preset> presets = new ArrayList<>();
    private Preset currentTarget;
    private PathChain currentPath;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        timer = new Timer();

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        booster = hardwareMap.get(DcMotorEx.class, "booster");
        gate = hardwareMap.get(Servo.class, "gate");

        // Set initial robot pose
        follower.setPose(new Pose(0, 0, 0));

        // Initialize preset positions
        presets.add(new Preset(63.40186916, 16.97196262, 107, 1030));
        presets.add(new Preset(62.26622247, 79.88678912, 134, 900));
        presets.add(new Preset(49.92977387, 92.89613491, 134, 790));
        presets.add(new Preset(36.92042808, 105.6811816, 134, 500));
        presets.add(new Preset(44.09799817, 122.5036115, 144, 980));
        presets.add(new Preset(58.67743742, 103.66249, 140, 1200));
        presets.add(new Preset(65.63070845, 120.9335181, 151, 1300));
        presets.add(new Preset(73.70547481, 104.7839854, 151, 1340));
        presets.add(new Preset(74.378372, 124.9709013, 163, 1100));
        presets.add(new Preset(76.17276453, 107.026976, 153, 1360));
        presets.add(new Preset(71.23818509, 20.89613491, 121, 1380));
        presets.add(new Preset(56.43444677, 5.868097526, 107, 1400));
    }

    @Override
    public void loop() {
        follower.update();

        // --- X button cancel ---
        if (gamepad1.x) {
            // Build a zero-length path to cancel the current motion
            PathChain stopPath = follower.pathBuilder()
                    .addPath(new BezierLine(follower.getPose(), follower.getPose()))
                    .setLinearHeadingInterpolation(follower.getPose().getHeading(), follower.getPose().getHeading())
                    .build();
            follower.followPath(stopPath, true);

            shooter.setPower(0);
            booster.setPower(0);
            ballsShot = 0;
            sequenceRunning = false;
            rpmReached = false;
        }

        // --- Right trigger starts closest pose sequence ---
        if (gamepad1.right_trigger > 0.5 && !sequenceRunning) {
            currentTarget = findClosestPreset(follower.getPose());

            // Start shooter immediately
            shooter.setVelocity(currentTarget.rpm);

            // Build path to preset
            currentPath = follower.pathBuilder()
                    .addPath(new BezierLine(follower.getPose(), currentTarget.pose))
                    .setLinearHeadingInterpolation(follower.getPose().getHeading(), currentTarget.pose.getHeading())
                    .build();

            follower.followPath(currentPath, true);

            sequenceRunning = true;
            rpmReached = false;
            rpmStableStartTime = 0;
            ballsShot = 0;
            timer.resetTimer();
        }

        // --- Sequence logic ---
        if (sequenceRunning) {
            // Shooter RPM check
            if (!rpmReached && Math.abs(shooter.getVelocity() - currentTarget.rpm) < 20) {
                rpmReached = true;
                rpmStableStartTime = System.currentTimeMillis();
            }

            // Check arrival + 1 sec stability
            if (rpmReached
                    && (System.currentTimeMillis() - rpmStableStartTime >= RPM_STABLE_DELAY_MS)
                    && !follower.isBusy()) {

                // --- 3-ball shooting sequence ---
                double t = timer.getElapsedTimeSeconds();
                double currentBallTime = t - (ballsShot * BALL_CYCLE_TIME);

                if (ballsShot < 3) {
                    if (currentBallTime < 0.10) {
                        // optional predelay
                    } else if (currentBallTime < 0.55) { // 0.10 + 0.45
                        booster.setPower(-0.5);
                    } else if (currentBallTime < 0.75) { // +0.20
                        booster.setPower(0);
                    } else if (currentBallTime < 1.75) { // +1.0
                        gate.setPosition(0.3);
                    } else {
                        gate.setPosition(0.7);
                        ballsShot++;
                        timer.resetTimer(); // reset for next ball
                    }
                } else {
                    // Shooting done
                    shooter.setVelocity(0);
                    booster.setPower(0);
                    sequenceRunning = false;
                }
            }
        }

        telemetry.addData("Sequence Running", sequenceRunning);
        telemetry.addData("Shooter RPM", shooter.getVelocity());
        telemetry.addData("Balls Shot", ballsShot);
    }

    private Preset findClosestPreset(Pose currentPose) {
        Preset closest = null;
        double bestDist = Double.MAX_VALUE;

        for (Preset p : presets) {
            double dx = currentPose.getX() - p.pose.getX();
            double dy = currentPose.getY() - p.pose.getY();
            double dist = Math.hypot(dx, dy);
            if (dist < bestDist) {
                bestDist = dist;
                closest = p;
            }
        }
        return closest;
    }
}