package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.follower;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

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

import org.firstinspires.ftc.teamcode.pedroPathing.VelocityFinder;

@TeleOp(name="PIDF TUNING", group="Linear Opmode")
public class pidfTuning extends LinearOpMode {

    // ===== PIDF COEFFICIENTS (TUNE THESE) =====
    public static double kP = 9.5;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 13.5;
    
    


    // Target velocity (ticks per second)
    
    
    final static double a = Math.PI*(47.0/180.0);
    final static double Tx = 2.72621408;
    final static double Ty = 1.65735 + 0.1 - 0.432;
    final static double g = 9.8;
    
    public static double equationthing = (Tx/Math.cos(a)) * Math.sqrt((g)/(2.0*Tx*Math.tan(a)-2.0*Ty)); //target velocity in m/s
    public static double TARGET_VELOCITY = 2 * 1.2 * - (equationthing / (Math.PI * 0.096)) * 28.0; // converted to ticks/s
    
    public static double boosterVelocity = -1000;


    @Override
    public void runOpMode() {

        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, "shooter");
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        DcMotorEx booster = hardwareMap.get(DcMotorEx.class, "booster");
        DcMotor intake = hardwareMap.get(DcMotor.class, "frontintake");

        // Reset encoders
        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        booster.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};
        int stepIndex = 0;

        double[] stepsSizes = {1000, 100, 10, 1};
        int stepsIndex = 0;

        // Apply PIDF coefficients
        PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        boolean shooterOn = false;

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.right_bumper) {
                shooterOn = true;
            }
            // Toggle OFF
            if (gamepad1.left_bumper) {
                shooterOn = false;
            }
            if (shooterOn) {
                shooter1.setVelocity(TARGET_VELOCITY);
                shooter2.setVelocity(TARGET_VELOCITY);
            } else {
                shooter1.setVelocity(0);
                shooter2.setVelocity(0);
            }
            if (gamepad1.bWasPressed()) {
                booster.setVelocity(boosterVelocity);
            }
            if (gamepad1.aWasPressed()) {
                booster.setVelocity(0);
            }

    /*  if (Math.abs(shooter1.getVelocity()) >= Math.abs(-1460) && Math.abs(shooter2.getVelocity()) >= Math.abs(-1460)) {
    booster.setVelocity(boosterVelocity);
    } else {
    booster.setVelocity(0);
    }*/

            if (gamepad1.xWasPressed()) {
                stepIndex = (stepIndex +1) % stepSizes.length;
            }
            if (gamepad1.dpadRightWasPressed()) {
                kF += stepSizes[stepIndex];
            }
            if (gamepad1.dpadLeftWasPressed()) {
                kF -= stepSizes[stepIndex];
            }
            if (gamepad1.dpadUpWasPressed()) {
                kP += stepSizes[stepIndex];
            }
            if (gamepad1.dpadDownWasPressed()) {
                kP -= stepSizes[stepIndex];
            }
            if(gamepad1.right_trigger > 0.1 & intake.getPower()==0){
                intake.setPower(-1);
            } else {
                intake.setPower(0);
            }


            pidf = new PIDFCoefficients(kP, kI, kD, kF);
            shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

           // shooter1.setVelocity(TARGET_VELOCITY);
        //    shooter2.setVelocity(TARGET_VELOCITY);

            double currentVelocity = shooter1.getVelocity();


            telemetry.addData("Shooter ON", shooterOn);
            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("Shooter1 Velocity", shooter1.getVelocity());
            telemetry.addData("Shooter2 Velocity", shooter2.getVelocity());
            telemetry.addData("Step Size of kF and kP", "%.4f (X button)", stepSizes[stepIndex]);
            telemetry.addData("kF", "%.4f (dpad left/right)", kF);
            telemetry.addData("kP", "%.4f (dpad up/down)", kP);
            telemetry.addData("RPM", shooter1.getVelocity()*60/28);
            telemetry.update();
        }
    }


}
