package org.firstinspires.ftc.teamcode.vcsc.opmodes.test;

import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.SnakeColors;
import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.frontRampPos;
import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.rpmToTPS;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vcsc.external.goBildaPrism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.vcsc.opmodes.teleOp.TeleActions;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.currentAlliance;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.posesystems.PoseConstants;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.posesystems.PoseStorage;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.turret.FlywheelConstants;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.turret.odoAim;

@Configurable
@TeleOp
public class TeleOpOldValTest extends OpMode {
    private Follower follower;
    private odoAim OdoAim;

    private static TeleActions currentActionB;
    private static TeleActions previousActionB;

    private boolean heldShooting;

    private boolean rampToggle;
    private boolean rampWasLastPressed;

    private boolean rpmChange;
    private boolean rpmWasLastPressed;

    private boolean aimWasLastPressed;
    private boolean odoAimToggle;

    private boolean recalLastPressed;
    private boolean backspinLastPressed;
    private boolean intakeLastPressed;


    // Flywheel PIDF and other setup
    PIDFCoefficients flywheelPIDF = new PIDFCoefficients(p, i, d, f);
    public static double p = 36;
    public static double i = 1;
    public static double d = 28.5;
    public static double f = 23;
    public static double flywheelRPM = 3330;
    public static double hoodAnglePos = 0.01;

    private TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

    private Timer waitAfterStart;

    @Override
    public void init() {
        hardwareMap();

        follower = Constants.create(hardwareMap);
        OdoAim = new odoAim(hardwareMap, follower, currentAlliance.allianceColor, intake, telemetry);
        OdoAim.auto();

        if (PoseStorage.autoEnd != null) {
            follower.setPose(PoseStorage.autoEnd);
        } else {
            //if (currentAlliance.allianceColor == AllianceColor.RED) {
                follower.setPose(PoseConstants.p.of(58, 8, 90));
            /*} else {
                Pose pose = new Pose(58, 8, 90);
                Pose mirror = MirrorPose(pose);
                follower.setPose(mirror);
            }*/
        }

        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);

        currentActionB = TeleActions.IDLE;
        previousActionB = null;

        waitAfterStart = new Timer();

        SnakeColors(ledStick, currentAlliance.allianceColor);
    }

    @Override
    public void start() {
        frontRampPos(Shared.PosTypeRamp.UP, frontRamp);
        ballStop.setPosition(0.7);

        hoodAngle.setPosition(0.38);

        rampWasLastPressed = false;
        rampToggle = false;
        odoAimToggle = false;
        aimWasLastPressed = false;
        recalLastPressed = false;

        waitAfterStart.reset();
    }

    @Override
    public void loop() {
        // Driving ---------
        // Robot Centric
        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 1.2
        );

        follower.update();
        OdoAim.update();
        OdoAim.telemetry();
        // Driving ---------

        // Actions ---------
        switch (currentActionB) {
            case INTAKING:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                intake.setPower(-1);
                inner.setPower(-1);
                break;
            case BACKSPIN:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                intake.setPower(1);
                inner.setPower(-1);
                break;
            case SHOOTING:
                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);

                inner.setPower(-1);
                intake.setPower(-1);
                break;
            case IDLE:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                intake.setPower(0);
                inner.setPower(0);
                break;
        }
        // Actions ---------

        // Flywheel ---------
        // Turn on flywheel velocity on start
        flywheel.setVelocity(rpmToTPS(flywheelRPM));
        flywheelPIDF.p = p;
        flywheelPIDF.i = i;
        flywheelPIDF.d = d;
        flywheelPIDF.f = f;
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        // Flywheel ---------

        // Hood angles ---------
        // Hood Angle is updated by FlywheelConstants.loop();
        hoodAngle.setPosition(hoodAnglePos);
        // Hood angles ---------

        // Controls ---------
        if (gamepad1.left_bumper) {
            currentActionB = TeleActions.BACKSPIN;
        } else if (waitAfterStart.seconds() > 2) {
            currentActionB = TeleActions.INTAKING;
        }

        if (gamepad1.right_bumper) {
            currentActionB = TeleActions.INTAKING;
        }

        if (gamepad1.right_trigger > 0.56) {
            heldShooting = true;

            if (previousActionB == null) {
                previousActionB = currentActionB;
            }

            currentActionB = TeleActions.SHOOTING;
        } else {
            if (heldShooting) {
                heldShooting = false;
                currentActionB = previousActionB;
                previousActionB = null;
            }
        }

        if (gamepad1.y && !rampWasLastPressed) {
            rampToggle = !rampToggle;
        }
        rampWasLastPressed = gamepad1.y;
        if (rampToggle) {
            frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
        } else {
            frontRampPos(Shared.PosTypeRamp.UP, frontRamp);
        }

        if (gamepad1.dpad_up && !aimWasLastPressed) {
            odoAimToggle = !odoAimToggle;
        }
        aimWasLastPressed = gamepad1.dpad_up;
        if (odoAimToggle) {
            OdoAim.manual();
        } else {
            OdoAim.auto();
        }

        if (gamepad1.dpad_down && !recalLastPressed) {
            follower.setPose(PoseConstants.p.of(2, 61, 270));
        }
        recalLastPressed = gamepad1.dpad_down;

        /*if (gamepad1.a && !rpmWasLastPressed) {
            rpmChange = !rpmChange;
        }
        rpmWasLastPressed = gamepad1.a;
        if (rpmChange) {
            double snapshot = 0;
            if (snapshot != 0) {
                snapshot = flywheelRPM;
            }
            FlywheelConstants.flywheelRPM = snapshot + 50;
        } else {
            FlywheelConstants.defaults();
        }*/
        // Controls ---------

        // Telemetry ---------
        telemetry.addData("Current Action:", currentActionB);
        telemetry.addData("Flywheel Power:", flywheel.getPower());
        telemetry.addData("Flywheel Velocity:", (flywheel.getVelocity()/28)*60);
        telemetry.addData("Ramp Position:", frontRamp.getPosition());
        telemetry.addData("Hood Angle:", hoodAngle.getPosition());
        telemetry.addData("Alliance Color:", currentAlliance.allianceColor);
        telemetry.addData("Robot Heading:", follower.pose().heading());

        panelsTelemetry.update(telemetry);
        // Telemetry ---------
    }

    @Override
    public void stop() {
        SnakeColors(ledStick);
        PoseStorage.autoEnd = null;
    }

    // MAPPINGS ------------------------
    private DcMotorEx frontRight;
    private DcMotorEx frontLeft;
    private DcMotorEx backRight;
    private DcMotorEx backLeft;

    private DcMotorEx intake;
    private DcMotorEx inner;
    private DcMotorImplEx flywheel;
    private Servo ballStop;
    private Servo frontRamp;
    private Servo hoodAngle;

    private GoBildaPrismDriver ledStick;
    private GoBildaPinpointDriver pinpointDriver;

    private VoltageSensor voltageSensor;

    public void hardwareMap() {
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        inner = hardwareMap.get(DcMotorEx.class, "inner");

        ballStop = hardwareMap.get(Servo.class, "ballStop");
        frontRamp = hardwareMap.get(Servo.class, "frontRamp");
        hoodAngle = hardwareMap.get(Servo.class, "hoodAngle");

        ledStick = hardwareMap.get(GoBildaPrismDriver.class, "ledStick");
        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        flywheel = hardwareMap.get(DcMotorImplEx.class, "scrimFlywheel");

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
    }
    // MAPPINGS ------------------------
}
