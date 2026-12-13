package org.firstinspires.ftc.teamcode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Autonomous(name = "Straight On", group = "Autonomous", preselectTeleOp = "TeleOp")
@Configurable
public class StraightOn extends OpMode {

    // Robot Time & Position Setups
    private TelemetryManager panelsTelemetry;
    public Follower follower;
    private Timer pathTimer;
    private int pathState;
    private boolean isShooting = false;
    private Paths paths;

    // DcMoterEx's
    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private DcMotor intake;
    private DcMotorEx flywheel, gate;

    // Velocity and Power Adjustments
    static final double F = 13.1920;
    static final double P = 300.0;
    static final double TARGET_SHOOTER_VELOCITY = 1150.0;
    static final double GATE_VELOCITY = 600.0;
    static final double INTAKE_POWER = 0.55;
    static final double SHOOT_DURATION_SEC = 2.0;

    // Poses
    static final Pose START_POSE = new Pose(56, 8, Math.toRadians(270));
    static final Pose PARK_POSE = new Pose(36.0, 12.0, Math.toRadians(0));
    static final Pose SHOOT_1_POSE = new Pose(52.75, 10.75, Math.toRadians(265));
    static final Pose ALIGN_1_START_POSE = new Pose(52.75, 10.75, Math.toRadians(0));
    static final Pose ALIGN_1_POSE = new Pose(10.75, 4.75, Math.toRadians(0));

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        leftFront = hardwareMap.get(DcMotorEx.class, "LF");
        rightFront = hardwareMap.get(DcMotorEx.class, "RF");
        leftBack = hardwareMap.get(DcMotorEx.class, "LB");
        rightBack = hardwareMap.get(DcMotorEx.class, "RB");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
        
        intake = hardwareMap.get(DcMotor.class, "intake");
        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        gate = hardwareMap.get(DcMotorEx.class, "agitator");

        intake.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.REVERSE);
        gate.setDirection(DcMotor.Direction.REVERSE);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        gate.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(START_POSE);

        paths = new Paths(follower);
        pathTimer = new Timer();
    }

    @Override
    public void loop() {
        follower.update();
        autonomousPathUpdate();

        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("Flywheel Vel", flywheel.getVelocity());
        panelsTelemetry.update(telemetry);
    }

    public void autonomousPathUpdate() {
        flywheel.setVelocity(TARGET_SHOOTER_VELOCITY);

        switch (pathState) {
            case 0: // Start -> Shoot 1
                follower.followPath(paths.ShootOne, true);
                setPathState(1);
                break;

            case 1: // Shoot for 2s, after waiting for arrival and reseting timer once.
                if (!follower.isBusy()) 
                {
                    if (!isShooting) 
                    {
                        pathTimer.resetTimer();
                        isShooting = true;
                    }
                    
                    gate.setVelocity(GATE_VELOCITY);

                    // Change up intake and path according to pathTimer
                    if (pathTimer.getElapsedTimeSeconds() > SHOOT_DURATION_SEC) 
                    {
                        gate.setVelocity(0.0);
                        intake.setPower(INTAKE_POWER);
                        follower.followPath(paths.AlignOne, true);
                        setPathState(2);
                    }
                }
                break;

            case 2: // Finish Align 1
                if (!follower.isBusy()) {
                    stopDrive();
                    setPathState(3);
                }
                break;
        }
    }

    // Cancel movement
    public void stopDrive() 
    {
        leftFront.setVelocity(0);
        leftBack.setVelocity(0);
        rightFront.setVelocity(0);
        rightBack.setVelocity(0);
    }

    // When changing path, not shooting
    public void setPathState(int pState) 
    {
        pathState = pState;
        pathTimer.resetTimer();
        isShooting = false;
    }

    public static class Paths 
    {
        public PathChain ShootOne, AlignOne;

        public Paths(Follower follower) 
        {
            ShootOne = follower.pathBuilder()
                    .addPath(new BezierLine(START_POSE, SHOOT_1_POSE))
                    .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(265))
                    .build();

            AlignOne = follower.pathBuilder()
                    .addPath(new BezierLine(ALIGN_1_START_POSE, ALIGN_1_POSE))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();
        }
    }
}
