package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@TeleOp(name = "TeleOp")
public class TeleOpV1 extends OpMode {
    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private DcMotor intake;
    private DcMotorEx flywheel, gate;

    private Limelight3A limelight;
    private IMU imu;

    final static double MAX_VELOCITY = 2800.0;
    final static double VELOCITY_STEP = 50.0;
    private final double gateVelocity = 600.0;

    private double driveSpeed = 1.0;
    private double targetVelocity = 1150.0;
    private boolean flywheelEnabled = false;

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevA = false;

    @Override
    public void init() {
        // Initialize wheel motors, assuming names match last year's setup.
        leftFront = hardwareMap.get(DcMotor.class, "LF");
        rightFront = hardwareMap.get(DcMotor.class, "RF");
        leftBack = hardwareMap.get(DcMotor.class, "LB");
        rightBack = hardwareMap.get(DcMotor.class, "RB");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);

        // Initialize flywheel and gate motors using DcMotorEx, plus intake.
        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        gate = hardwareMap.get(DcMotorEx.class, "agitator");
        intake = hardwareMap.get(DcMotor.class, "intake");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        gate.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel.setDirection(DcMotor.Direction.REVERSE);
        gate.setDirection(DcMotor.Direction.REVERSE);

        // Initialize Limelight
        limelight.pipelineSwitch(0);
        limelight.start();

        //IMU Orientation (Update logo/usb direction if your hub is mounted differently)
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
            RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(parameters);
    }

    @Override
    public void loop() {
        // Gamepad 1 sets speeds for the drive motors.
        if (gamepad1.left_trigger > 0.3) {
            driveSpeed = 0.35;
        } else if (gamepad1.right_trigger > 0.3) {
            driveSpeed = 1.0;
        } else {
            driveSpeed = 0.75;
        }

        // Math to allow gamepad to move motors.
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        double frontLeftPower  = ((y + x + rx) / denominator) * driveSpeed;
        double backLeftPower   = ((y - x + rx) / denominator) * driveSpeed;
        double frontRightPower = ((y - x - rx) / denominator) * driveSpeed;
        double backRightPower  = ((y + x - rx) / denominator) * driveSpeed;

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);

        // Gamepad 2: adjust flywheel velocity in increments with D-pad up/down.
        if (gamepad2.dpad_up && !prevDpadUp) {
            targetVelocity = Math.min(MAX_VELOCITY, targetVelocity + VELOCITY_STEP);
        }
        if (gamepad2.dpad_down && !prevDpadDown) {
            targetVelocity = Math.max(0.0, targetVelocity - VELOCITY_STEP);
        }

        // Gamepad 2: toggle flywheel on/off with A.
        if (gamepad2.a && !prevA) {
            flywheelEnabled = !flywheelEnabled;
        }

        double activeFlywheelVelocity = flywheelEnabled ? targetVelocity : 0.0;
        flywheel.setVelocity(activeFlywheelVelocity);

        // Gamepad 2: hold B to move the gate and let balls through.
        if (gamepad2.b) {
            gate.setVelocity(gateVelocity);
        } else {
            gate.setVelocity(0.0);
        }

        prevDpadUp = gamepad2.dpad_up;
        prevDpadDown = gamepad2.dpad_down;
        prevA = gamepad2.a;

        // Gamepad 2 intake.
        if (gamepad2.right_bumper) {
            intake.setPower(1.0);
        } else if (gamepad2.left_bumper) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0.0);
        }

        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double heading = orientation.getYaw(AngleUnit.DEGREES);

        // Show flywheel and gate velocity on Driver Station telemetry.
        telemetry.addData("Yaw Rotation", "%.0f°", heading);
        telemetry.addData("Flywheel State", flywheelEnabled ? "ON" : "OFF");
        telemetry.addData("Flywheel Target Velocity", "%.0f ticks/s", targetVelocity);
        telemetry.addData("Flywheel Current Velocity", "%.0f / %.0f ticks/s", flywheel.getVelocity(), activeFlywheelVelocity);
        telemetry.addData("Gate Velocity", "%.0f ticks/s", gate.getVelocity());
        telemetry.update();
    }

    public boolean IsHiveScorable(Limelight3A limelight) {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            for (LLResultTypes.FiducialResult tag : fiducials) {
               double myTagPoseRoll = tag.getRobotPoseTargetSpace().getOrientation().getRoll();

                if (Math.abs(myTagPoseRoll) < 90) {
                    return true;
                }
            }
        }

        return false;
    }
}

