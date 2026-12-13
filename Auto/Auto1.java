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

@Autonomous(name = "Auto 1", group = "Autonomous", preselectTeleOp = "TeleOp")
@Configurable
public class Auto1 extends OpMode {
    private TelemetryManager panelsTelemetry;
    public Follower follower;
    private Timer pathTimer;
    private int pathState;
    private boolean gateStarted = false;
    private Paths paths;

    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private DcMotorEx flywheel, gate;

    static final double F = 13.1920;
    static final double P = 300.0;
    static final double TARGET_SHOOTER_VELOCITY = 1110.0;
    static final double VELOCITY_TOLERANCE = 40.0;
    static final double MAX_SPINUP_WAIT_SEC = 1.5;
    static final double GATE_VELOCITY = 600.0;
    static final double SHOOT_DURATION_SEC = 3.0;

    static final Pose START_POSE = new Pose(58.50625872172113, 8.835411606679543, Math.toRadians(270));
    static final Pose SHOOT_1_POSE = new Pose(58.39316387106132, 18.95910607072247, Math.toRadians(270));
    static final Pose PARK_1_POSE = new Pose(23.188761063782774, 22.41211297109427, Math.toRadians(90));
    static final Pose PARK_2_POSE = new Pose(12.849353538089694, 90.47529960267902, Math.toRadians(0));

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

        flywheel = hardwareMap.get(DcMotorEx.class, "shooter");
        gate = hardwareMap.get(DcMotorEx.class, "agitator");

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

        boolean atSpeed = Math.abs(flywheel.getVelocity() - TARGET_SHOOTER_VELOCITY) < VELOCITY_TOLERANCE;
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("Flywheel At Speed", atSpeed);
        panelsTelemetry.debug("Flywheel Vel", flywheel.getVelocity());
        panelsTelemetry.debug("Gate Vel", gate.getVelocity());
        panelsTelemetry.update(telemetry);
    }

    public void autonomousPathUpdate() {
        flywheel.setVelocity(TARGET_SHOOTER_VELOCITY);

        switch (pathState) {
            case 0: // Start -> Shoot1
                gateStarted = false;
                follower.followPath(paths.ShootOne, true);
                setPathState(1);
                break;

            case 1: // Wait for flywheel at speed, then feed gate for ~3s before driving to Park
                if (!follower.isBusy()) {
                    stopDrive();
                    boolean atSpeed = Math.abs(flywheel.getVelocity() - TARGET_SHOOTER_VELOCITY) < VELOCITY_TOLERANCE;

                    if (!gateStarted) {
                        if (atSpeed || pathTimer.getElapsedTimeSeconds() > MAX_SPINUP_WAIT_SEC) {
                            gateStarted = true;
                            pathTimer.resetTimer();
                        }
                    } else {
                        gate.setVelocity(GATE_VELOCITY);
                        if (pathTimer.getElapsedTimeSeconds() > SHOOT_DURATION_SEC) {
                            gate.setVelocity(0.0);
                            gateStarted = false;
                            follower.followPath(paths.Park, true);
                            setPathState(2);
                        }
                    }
                }
                break;

            case 2: // Finish Park
                if (!follower.isBusy()) {
                    stopDrive();
                    setPathState(3);
                }
                break;
        }
    }

    public void stopDrive() {
        leftFront.setVelocity(0);
        leftBack.setVelocity(0);
        rightFront.setVelocity(0);
        rightBack.setVelocity(0);
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    public static class Paths {
        public PathChain ShootOne, Park;

        public Paths(Follower follower) {
            ShootOne = follower.pathBuilder()
                    .addPath(new BezierLine(START_POSE, SHOOT_1_POSE))
                    .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(270))
                    .build();

            Park = follower.pathBuilder()
                    .addPath(new BezierLine(SHOOT_1_POSE, PARK_1_POSE))
                    .setLinearHeadingInterpolation(Math.toRadians(270), Math.toRadians(90))
                    .addPath(new BezierLine(PARK_1_POSE, PARK_2_POSE))
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(0))
                    .build();
        }
    }
}
