package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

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
    final static double VELOCITY_STEP = 25.0;
    final static double POWER_ITERATE_STEP = 10.0;
    private final double gateVelocity = 600.0;

    private double driveSpeed = 0.75;
    private double targetVelocity = 1150.0;
    private double intakePower = 0.55;
    private boolean flywheelEnabled = false;
    private boolean shooterDriving = false;

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevA = false;
    private boolean prevX1 = false;
    private boolean prevX2 = false;

    private boolean prevLt1 = false;
    private boolean prevRt1 = false;
    private boolean prevLt2 = false;
    private boolean prevRt2 = false;

    private ElapsedTime switchHighlightTimer = new ElapsedTime();
    private boolean hasSwitchedDrive = false;

    // Shooter PIDF Constants
    final static double F = 13.1920;
    final static double P = 300.0; // 43.2 -> 2.75 sec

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

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        // Initialize Limelight
        limelight.pipelineSwitch(0);
        limelight.start();

        //IMU Orientation (Update logo/usb direction if your hub is mounted differently)
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
            RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(parameters);

        imu.resetYaw();
    }

    @Override
    public void loop() {
        boolean previousDriveState = shooterDriving;

        if (gamepad1.x && !prevX1) {
            shooterDriving = false;
        }
        prevX1 = gamepad1.x;

        if (gamepad2.x && !prevX2) {
            shooterDriving = !shooterDriving;
        }
        prevX2 = gamepad2.x;

        if (shooterDriving != previousDriveState) {
            hasSwitchedDrive = true;
            switchHighlightTimer.reset();
            gamepad1.rumble(0.7, 0.7, 200);
            gamepad2.rumble(0.7, 0.7, 200);
        }

        boolean lt1 = gamepad1.left_trigger > 0.3;
        boolean rt1 = gamepad1.right_trigger > 0.3;
        if (lt1 && rt1 && (!prevLt1 || !prevRt1)) {
            driveSpeed = 0.75;
        } else {
            if (lt1 && !prevLt1) {
                driveSpeed = 0.35;
            }
            if (rt1 && !prevRt1) {
                driveSpeed = 1.0;
            }
        }
        prevLt1 = lt1;
        prevRt1 = rt1;

        boolean lt2 = gamepad2.left_trigger > 0.3;
        boolean rt2 = gamepad2.right_trigger > 0.3;
        if (lt2 && rt2 && (!prevLt2 || !prevRt2)) {
            driveSpeed = 0.75;
        } else {
            if (lt2 && !prevLt2) {
                driveSpeed = 0.35;
            }
            if (rt2 && !prevRt2) {
                driveSpeed = 0.85;
            }
        }
        prevLt2 = lt2;
        prevRt2 = rt2;

        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double heading = orientation.getYaw(AngleUnit.DEGREES);

        double y;
        double x;
        double rx;

        if (shooterDriving) {
            y = gamepad2.left_stick_y;
            x = -gamepad2.left_stick_x;
            rx = gamepad2.right_stick_x;
        } else {
            y = -gamepad1.left_stick_y;
            x = gamepad1.left_stick_x;
            rx = gamepad1.right_stick_x;
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        double frontLeftPower  = ((y + x + rx) / denominator) * driveSpeed;
        double backLeftPower   = ((y - x + rx) / denominator) * driveSpeed;
        double frontRightPower = ((y - x - rx) / denominator) * driveSpeed;
        double backRightPower  = ((y + x - rx) / denominator) * driveSpeed;

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);

        // MANUAL ADJUST (Fine tuning)
        if (gamepad2.dpad_up && !prevDpadUp) targetVelocity = Math.min(MAX_VELOCITY, targetVelocity + POWER_ITERATE_STEP);
        if (gamepad2.dpad_down && !prevDpadDown) targetVelocity = Math.max(0.0, targetVelocity - POWER_ITERATE_STEP);
        prevDpadUp = gamepad2.dpad_up;
        prevDpadDown = gamepad2.dpad_down;

        double activeFlywheelVelocity = flywheelEnabled ? targetVelocity : 0.0;

        // Shooter Toggle
        if (gamepad2.a && !prevA) flywheelEnabled = !flywheelEnabled;
        prevA = gamepad2.a;

        if (flywheelEnabled) {
            flywheel.setVelocity(activeFlywheelVelocity);
        } else {
            flywheel.setVelocity(0.0);
        }

        double velocityTolerance = 40.0;
        boolean isAtSpeed = Math.abs(flywheel.getVelocity() - targetVelocity) < velocityTolerance;

        // Gamepad 2: hold B to move the gate and let balls through.
        if (gamepad2.b) {
            gate.setVelocity(gateVelocity);
        } else {
            gate.setVelocity(0.0);
        }

        // Gamepad 2 intake.
        if (gamepad2.right_bumper) {
            intake.setPower(intakePower);
        } else if (gamepad2.left_bumper) {
            intake.setPower(-1*intakePower);
        } else {
            intake.setPower(0.0);
        }

        boolean recentSwitch = hasSwitchedDrive && switchHighlightTimer.seconds() < 2.0;
        String activeControllerLabel = shooterDriving ? "GAMEPAD 2" : "GAMEPAD 1";
        if (recentSwitch) {
            activeControllerLabel = shooterDriving
                ? ">>> SWITCHED TO GAMEPAD 2 (BACK = FRONT) <<<"
                : ">>> SWITCHED TO GAMEPAD 1 (FRONT = FRONT) <<<";
        }

        // Show flywheel and gate velocity on Driver Station telemetry.
        telemetry.addData("DRIVE CONTROLLER", activeControllerLabel);
        telemetry.addData("DRIVE MODE", shooterDriving ? "BACK = FRONT" : "FRONT = FRONT");
        telemetry.addData("DRIVE SPEED", "%.2f", driveSpeed);
        telemetry.addData(
            "DRIVE CONTROLS",
            shooterDriving
                ? "GP2 LSTICK(REV)/RSTICK | LT SLOW / RT FAST / LT+RT DEF | GP2 X TOGGLE | GP1 X RECLAIM"
                : "GP1 LSTICK/RSTICK | LT SLOW / RT FAST / LT+RT DEF | GP2 X SHOOTER DRIVE"
        );
        telemetry.addData("SHOOTER CONTROLS", "GP2 A TOGGLE | DPAD U/D VEL | B GATE | RB/LB INTAKE");
        telemetry.addData("YAW ROTATION", "%.0f°", heading);
        telemetry.addData("FLYWHEEL STATE", flywheelEnabled ? "ON" : "OFF");
        telemetry.addData("FLYWHEEL TARGET VELOCITY", "%.0f TICKS/S", targetVelocity);
        telemetry.addData("FLYWHEEL CURRENT VELOCITY", "%.0f / %.0f TICKS/S", flywheel.getVelocity(), activeFlywheelVelocity);
        telemetry.addData("GATE VELOCITY", "%.0f TICKS/S", gate.getVelocity());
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
