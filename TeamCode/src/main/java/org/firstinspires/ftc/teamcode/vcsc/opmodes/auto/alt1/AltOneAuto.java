package org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.alt1;

import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.SnakeColors;
import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.frontRampPos;
import static org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared.rpmToTPS;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vcsc.external.goBildaPrism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.vcsc.opmodes.auto.AllAutoStates;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.Shared;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.AllianceColor;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.alliance.currentAlliance;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.posesystems.PoseConstants;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.posesystems.PoseStorage;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.turret.FlywheelConstants;
import org.firstinspires.ftc.teamcode.vcsc.subsystems.turret.odoAim;

/**
 * At end of the auto it has different path for shooting then parking
 */
public class AltOneAuto extends OpMode {
    // MAPPINGS ------------------------
    private DcMotorEx frontRight;
    private DcMotorEx frontLeft;
    private DcMotorEx backRight;
    private DcMotorEx backLeft;

    private DcMotorEx intake;
    private DcMotorEx inner;
    private DcMotorEx flywheel;

    /*private Servo turretRight;
    private Servo turretLeft;*/
    private Servo ballStop;
    private Servo frontRamp;
    private Servo hood;

    private GoBildaPrismDriver ledStick;
    private GoBildaPinpointDriver pinpointDriver;

    private Limelight3A limelight;

    private VoltageSensor voltageSensor;

    public void hardwareMap() {
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        inner = hardwareMap.get(DcMotorEx.class, "inner");

        /*turretRight = hardwareMap.get(Servo.class, "turretRight");
        turretLeft = hardwareMap.get(Servo.class, "turretleft");*/
        ballStop = hardwareMap.get(Servo.class, "ballStop");
        frontRamp = hardwareMap.get(Servo.class, "frontRamp");
        hood = hardwareMap.get(Servo.class, "hoodAngle");

        ledStick = hardwareMap.get(GoBildaPrismDriver.class, "ledStick");
        pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        flywheel = hardwareMap.get(DcMotorEx.class, "scrimFlywheel");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
    }
    // MAPPINGS ------------------------

    private Follower follower;
    private odoAim OdoAim;
    /**
     * Use limelight to detect if the bucket has tipped <p>
     * This is used for checking which bucket to shoot in second time
     */
    private boolean isTipped;

    private boolean alreadyChecked = false;

    private AllAutoStates currentState;

    private Timer pathTimer;
    private Timer matchTimer;

    PIDFCoefficients flywheelPIDF = new PIDFCoefficients(p, i, d, f);
    public static double p = 39.5;
    public static double i = 0;
    public static double d = 34;
    public static double f = 23;
    public static double flywheelRPM = 2950;

    private final Pose start = PoseConstants.p.of(58, 8, 90);
    private final Pose goToIntake = PoseConstants.p.of(-1, 9, 270);
    private final Pose goToIntakeControl1 = PoseConstants.p.of(5.2893, 62.7583, 0);
    private final Pose goToIntakeSegment1Start = PoseConstants.p.of(-1, 9, 90);
    private final Pose goToIntakeSegment1End = PoseConstants.p.of(-1, 9, 270);
    private final Pose goToIntakeSegment2Start = PoseConstants.p.of(-1, 9, 270);
    private final Pose goToIntakeSegment2End = PoseConstants.p.of(-1, 9, 270);
    private final Pose checkLimelight = PoseConstants.p.of(18, 48.9034, 270);
    private final Pose checkLimelightControl1 = PoseConstants.p.of(42.5865, 6.2738, 0);
    private final Pose checkLimelightSegment1Start = PoseConstants.p.of(18, 48.9034, 270);
    private final Pose checkLimelightSegment1End = PoseConstants.p.of(18, 48.9034, 270);
    private final Pose checkLimelightSegment2Start = PoseConstants.p.of(18, 48.9034, 270);
    private final Pose checkLimelightSegment2End = PoseConstants.p.of(18, 48.9034, 270);
    private final Pose shootTwoTipped = PoseConstants.p.of(46.6006, 119.5955, 90);
    private final Pose shootTwoTippedControl1 = PoseConstants.p.of(30.882, 87.8487, 0);
    private final Pose flowerGrab = PoseConstants.p.of(48.7, 129.75, 90);
    private final Pose goOtherFlower1 = PoseConstants.p.of(22, 48, -180);
    private final Pose goOtherFlower1Control1 = PoseConstants.p.of(26.79, 104.91, 0);
    private final Pose goFowardAfterFlower = PoseConstants.p.of(7, 52, -180);
    private final Pose shootTwoNoTipped = PoseConstants.p.of(57.2058, 8.0568, 90);
    private final Pose shootThreeTipStart = PoseConstants.p.of(9.6132, 49.1358, -180);
    private final Pose shootThreeTip = PoseConstants.p.of(34.7541, 127.8468, -45);
    private final Pose fullParkingTip = PoseConstants.p.of(6.7219, 120.4064, 0);

    private final Pose fullParkingTipControl1 = PoseConstants.p.of(33.6871, 98.4559, 0);
    private final Pose fullOfParkPathStart = PoseConstants.p.of(28.1865, 49.9137, 180);
    private final Pose fullOfParkPathEnd = PoseConstants.p.of(10.4471, 95.1985, 90);

    public Path flowerGrabEndOne() {
        return Paths.line(flowerGrab, shootTwoTipped).constant(flowerGrab);
    }

    public Path goOtherFlower1() {
        return Paths.curve(flowerGrab, goOtherFlower1Control1, goOtherFlower1).constant(goOtherFlower1);
    }

    public Path goFlowerOneNoTip() {
        return Paths.line(shootTwoNoTipped, goOtherFlower1).linear(shootTwoNoTipped, goOtherFlower1);
    }

    public Path shootThreeNoTip() {
        return Paths.line(goOtherFlower1, flowerGrab).linear(goOtherFlower1, flowerGrab);
    }

    public Path goFowardAfterFlower() {
        return Paths.line(goOtherFlower1, goFowardAfterFlower).constant(goFowardAfterFlower);
    }

    public Path goBackAfterFlower() {
        return Paths.line(goFowardAfterFlower, goOtherFlower1).constant(goFowardAfterFlower);
    }

    public Path goToIntake() {
        return Paths
                .curve(start, goToIntakeControl1, goToIntake)
                .heading(Interpolator.piecewise().until(0.5, Interpolator.linear(goToIntakeSegment1Start, goToIntakeSegment1End)).until(1, Interpolator.linear(goToIntakeSegment2Start, goToIntakeSegment2End)));
    }

    public Path checkLimelight() {
        return Paths
                .curve(goToIntake, checkLimelightControl1, checkLimelight)
                .heading(Interpolator.piecewise().until(0.5, Interpolator.linear(checkLimelightSegment1Start, checkLimelightSegment1End))
                        .until(1, Interpolator.linear(checkLimelightSegment2Start, checkLimelightSegment2End)))
                .with(Constants.foresightConfig.brakeAggression.at(0.5));
    }

    public Path shootTwoTipped() {
        return Paths.curve(checkLimelight, shootTwoTippedControl1, shootTwoTipped).constant(shootTwoTipped);
    }

    public Path flowerGrabOne() {
        return Paths.line(shootTwoTipped, flowerGrab).constant(flowerGrab);
    }

    // Not tipped path
    public Path shootTwoNoTipped() {
        return Paths.line(checkLimelight, shootTwoNoTipped).constant(shootTwoNoTipped);
    }


    public Path fullParkingNoTip() {
        return Paths.line(flowerGrab, fullParkingTip).linear(flowerGrab, fullParkingTip);
    }

    public Path shootThreeTip() {
        return Paths.line(shootThreeTipStart, shootThreeTip).linear(shootThreeTipStart, shootThreeTip);
    }

    public Path fullParkingTip() {
        return Paths.line(shootThreeTip, fullParkingTip).constant(fullParkingTip);
    }

    private int aprilTagIds;

    @Override
    public void init() {
        hardwareMap();
        follower = Constants.create(hardwareMap);
        follower.setPose(PoseConstants.p.of(58,8,90));

        OdoAim = new odoAim(hardwareMap, follower, currentAlliance.allianceColor, intake, telemetry);
        OdoAim.auto();

        pathTimer = new Timer();
        matchTimer = new Timer();

        currentState = AllAutoStates.startFlywheel;

        FlywheelConstants.setIsAuto(true);
        FlywheelConstants.defaults();

        Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

        isTipped = false;

        if (currentAlliance.allianceColor == AllianceColor.RED) {
            aprilTagIds = 34;
        } else {
            aprilTagIds = 42;
        }

        limelight.pipelineSwitch(1);
        limelight.start();

        PoseStorage.autoEnd = PoseConstants.p.of(58,8,90);

        SnakeColors(ledStick, currentAlliance.allianceColor);
    }

    @Override
    public void start() {
        pathTimer.reset();
        matchTimer.reset();

        hood.setPosition(0);

        frontRampPos(Shared.PosTypeRamp.UP, frontRamp);

        FlywheelConstants.defaults();

        OdoAim.startOfAutonomous();
    }

    @Override
    public void loop() {
        follower.update();
        OdoAim.update();
        OdoAim.telemetry();

        updatePathState();

        flywheelRPM = FlywheelConstants.flywheelRPM;
        flywheel.setVelocity(rpmToTPS(flywheelRPM));
        p = FlywheelConstants.p;
        i = FlywheelConstants.i;
        d = FlywheelConstants.d;
        f = FlywheelConstants.f;
        flywheelPIDF.p = p;
        flywheelPIDF.i = i;
        flywheelPIDF.d = d;
        flywheelPIDF.f = f;
        hood.setPosition(FlywheelConstants.hoodAnglePos);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);
        FlywheelConstants.loop(voltageSensor);

        telemetry.addData("Flywheel Velocity", flywheel.getVelocity());
        telemetry.addData("Match Timer", matchTimer.seconds());
        telemetry.addData("isTipped", isTipped);
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("isBusy", follower.isBusy());
        telemetry.addData("RobotHeading", follower.pose().heading());
    }

    public void updatePathState() {
        // State machine
        switch (currentState) {
            case startFlywheel:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                FlywheelConstants.defaults();

                if (pathTimer.seconds() > 2) {
                    intake.setPower(-1);
                    inner.setPower(-1);
                }

                if (pathTimer.seconds() > 2.5) {
                    Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);
                    currentState = AllAutoStates.startShootOne;
                    pathTimer.reset();
                }
                break;
            case startShootOne:
                intake.setPower(-1);
                inner.setPower(-1);

                FlywheelConstants.defaults();

                if (pathTimer.seconds() > 2) {
                    currentState = AllAutoStates.endShootOne;
                    pathTimer.reset();
                }
                break;
            case endShootOne:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                FlywheelConstants.defaults();

                inner.setPower(0);
                intake.setPower(1);

                if (pathTimer.seconds() > .2) {
                    currentState = AllAutoStates.goToIntaking;
                    pathTimer.reset();
                }
                break;
            case goToIntaking:
                intake.setPower(-1);
                inner.setPower(-1);

                follower.follow(goToIntake());

                if (pathTimer.seconds() > 3) {
                    currentState = AllAutoStates.limelightPath;
                    pathTimer.reset();
                }
                break;
            case limelightPath:
                follower.follow(checkLimelight());

                if (!follower.isBusy() || pathTimer.seconds() > 1) {
                    currentState = AllAutoStates.checkLimelight;
                    alreadyChecked = false;
                    pathTimer.reset();
                }
                break;
            case checkLimelight:
                isTipped = true;
                // temp limelight isnt working
                /*if (!alreadyChecked) {
                    LLResult result = limelight.getLatestResult();
                    isTipped = true;

                    for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                        int seenId = fiducial.getFiducialId();
                        telemetry.addData("Seen Id", seenId);

                        if (seenId == aprilTagIds) {
                            isTipped = false;
                            Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);
                        }
                    }
                    Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);
                    inner.setPower(0);
                    intake.setPower(0);
                    alreadyChecked = true;
                }*/

                if (pathTimer.seconds() > 0.1) {
                    if (isTipped) {
                        flowerPosFlywheel();
                        currentState = AllAutoStates.goToShootPosTwoTip;
                    } else {
                        currentState = AllAutoStates.goToShootPosTwoNoTip;
                    }
                    pathTimer.reset();
                }
                break;
            case goToShootPosTwoTip:
                inner.setPower(0);
                intake.setPower(0);

                follower.follow(shootTwoTipped());

                if (!follower.isBusy() || pathTimer.seconds() > 1) {
                    currentState = AllAutoStates.startShootTwoTip;
                    pathTimer.reset();
                }
                break;
            case goToShootPosTwoNoTip:
                inner.setPower(0);
                intake.setPower(0);

                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);
                follower.follow(shootTwoNoTipped());
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                if (!follower.isBusy() || pathTimer.seconds() > 4) {
                    currentState = AllAutoStates.startShootTwoNoTip;
                    Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);
                    pathTimer.reset();
                }
                break;
            case startShootTwoTip:
                if (pathTimer.seconds() > 2.5) {
                    inner.setPower(-1);
                    intake.setPower(-1);

                    Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);
                }
                if (pathTimer.seconds() > 3) {
                    currentState = AllAutoStates.endShootTwoTip;
                    pathTimer.reset();
                }
                break;
            case endShootTwoTip:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                inner.setPower(0);
                intake.setPower(0);

                if (pathTimer.seconds() > .5) {
                    currentState = AllAutoStates.getFromFlower;
                    pathTimer.reset();
                }
                break;
            case startShootTwoNoTip:
                if (pathTimer.seconds() > 2) {
                    inner.setPower(-1);
                    intake.setPower(-1);
                }

                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);

                if (pathTimer.seconds() > 4) {
                    currentState = AllAutoStates.endShootTwoNoTip;
                    pathTimer.reset();
                }
                break;
            case endShootTwoNoTip:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                inner.setPower(0);
                intake.setPower(0);

                if (pathTimer.seconds() > .5) {
                    currentState = AllAutoStates.getFromFlowerNoTip;
                    pathTimer.reset();
                }
                break;
            case getFromFlowerNoTip:
                flowerPosFlywheel();

                if (pathTimer.seconds() < 1.5) {
                    follower.follow(goFlowerOneNoTip());
                }

                intake.setPower(-1);
                inner.setPower(-1);

                frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);

                if (pathTimer.seconds() > 1.5) {
                    frontRampPos(Shared.PosTypeRamp.WIGGLE, frontRamp);
                    follower.follow(goFowardAfterFlower());
                }

                if (pathTimer.seconds() > 3) {
                    frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
                    follower.follow(goBackAfterFlower());
                }

                if (pathTimer.seconds() > 4) {
                    currentState = AllAutoStates.shootThreeStartTip;
                    pathTimer.reset();
                }
                break;
            case goToShootThreePosNoTip:
                follower.follow(shootThreeNoTip());

                if (pathTimer.seconds() > 1.8) {
                    currentState = AllAutoStates.shootThreeStartTip;
                    pathTimer.reset();
                }
                break;
            case shootThreeStartNoTip:
                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);

                if (pathTimer.seconds() > 2) {
                    currentState = AllAutoStates.shootThreeEndNoTip;
                    pathTimer.reset();
                }
                break;
            case shootThreeEndNoTip:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);
                frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
                if (pathTimer.seconds() > .5) {
                    currentState = AllAutoStates.grabFlowerTwoNoTip;
                    pathTimer.reset();
                }
                break;
            case grabFlowerTwoNoTip:
                intake.setPower(-1);
                inner.setPower(-1);

                frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);

                if (pathTimer.seconds() > 1) {
                    frontRampPos(Shared.PosTypeRamp.WIGGLE, frontRamp);
                    follower.follow(flowerGrabOne());
                }

                if (pathTimer.seconds() > 3) {
                    frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
                    follower.follow(flowerGrabEndOne());
                }

                if (pathTimer.seconds() > 3.5) {
                    currentState = AllAutoStates.goToFullParkingNoTip;
                    pathTimer.reset();
                }
                break;
            case getFromFlower:
                intake.setPower(-1);
                inner.setPower(-1);

                frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);

                if (pathTimer.seconds() > 1) {
                    frontRampPos(Shared.PosTypeRamp.WIGGLE, frontRamp);
                    follower.follow(flowerGrabOne());
                }

                if (pathTimer.seconds() > 3) {
                    frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
                    follower.follow(flowerGrabEndOne());
                }

                if (pathTimer.seconds() > 3.5) {
                    currentState = AllAutoStates.shootThreeStartTip;
                    pathTimer.reset();
                }
                break;
            case shootThreeStartTip:
                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);

                if (pathTimer.seconds() > 1.5) {
                    currentState = AllAutoStates.shootThreeEndTip;
                    pathTimer.reset();
                }
                break;
            case shootThreeEndTip:
                Shared.ballStop(Shared.StateOfStop.CLOSE, ballStop);

                if (pathTimer.seconds() > 0.5) {
                    currentState = AllAutoStates.goToFlowerTwo;
                    pathTimer.reset();
                }
                break;
            case goToFlowerTwo:
                frontRampPos(Shared.PosTypeRamp.UP, frontRamp);
                follower.follow(goOtherFlower1());

                if (!follower.isBusy() || pathTimer.seconds() > 1.5) {
                    currentState = AllAutoStates.grabFlowerTwo;
                    pathTimer.reset();
                }
                break;
            case grabFlowerTwo:
                frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);

                if (pathTimer.seconds() < 1.5) {
                    follower.follow(goFowardAfterFlower());
                }

                if (pathTimer.seconds() > 1.75) {
                    frontRampPos(Shared.PosTypeRamp.WIGGLE, frontRamp);
                }

                if (pathTimer.seconds() > 2.2) {
                    frontRampPos(Shared.PosTypeRamp.DOWN, frontRamp);
                    follower.follow(goBackAfterFlower());
                }

                if (pathTimer.seconds() > 3) {
                    follower.stop();
                    currentState = AllAutoStates.afterFlowerTwo;
                    pathTimer.reset();
                }
                break;
            case afterFlowerTwo:
                frontRampPos(Shared.PosTypeRamp.UP, frontRamp);
                intake.setPower(0);
                follower.follow(shootThreeTip());

                if (pathTimer.seconds() > 2) {
                    FlywheelConstants.defaults();
                    currentState = AllAutoStates.goToFullParkingTip;
                    pathTimer.reset();
                }
                break;
            case goToFullParkingTip:
                FlywheelConstants.defaults();
                FlywheelConstants.flywheelRPM = 3100;
                FlywheelConstants.hoodAnglePos = 0.03;
                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);
                intake.setPower(-1);
                inner.setPower(-1);

                if (pathTimer.seconds() > 3) {
                    currentState = AllAutoStates.end;
                    pathTimer.reset();
                }
                break;
            case goToFullParkingNoTip:
                follower.follow(fullParkingNoTip());

                intake.setPower(-1);
                inner.setPower(-1);
                Shared.ballStop(Shared.StateOfStop.OPEN, ballStop);

                if (pathTimer.seconds() > 5.5) {
                    currentState = AllAutoStates.end;
                    pathTimer.reset();
                }
                break;
            case end:
                follower.follow(fullParkingTip());

                flywheel.setPower(0);

                intake.setPower(0);
                inner.setPower(0);

                PoseStorage.autoEnd = follower.pose();

                break;
        }
    }

    @Override
    public void stop() {
        FlywheelConstants.defaults();
    }

    // red scoring infront of flower constants for flywheel
    public void flowerPosFlywheel() {
        FlywheelConstants.flywheelRPM = 2800;
        FlywheelConstants.hoodAnglePos = 0.0255;
    }
}