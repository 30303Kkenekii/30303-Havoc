package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.configurables.AutoConfig;
import org.firstinspires.ftc.teamcode.configurables.AutoPathPoints;
import org.firstinspires.ftc.teamcode.configurables.FieldConfig;
import org.firstinspires.ftc.teamcode.configurables.TurretConfig;
import org.firstinspires.ftc.teamcode.opmodes.Alliance.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * Full competition auto built from the AutoPath points (configurables/AutoPathPoints, live-editable
 * in Dashboard). Red mirrors every point exactly like BaseAuto.
 *
 * Sequence:
 *  1. Shoot the preload four (first shot does not wait for RPM unless AutoConfig.FIRST_SHOT_WAITS_FOR_RPM).
 *  2. driveToFlower with the intake on. When it finishes: flower arm DOWN, then jog back and forth
 *     intakeFlower <-> jogFlower, switching every AutoConfig.JOG_CYCLE_SEC, until the beam break says
 *     four (intake stops, flower stays down) or INTAKE_TIMEOUT_1 (intake keeps running until the end
 *     of driveToShoot, then stops). Shoot.
 *  3. Same for flower 2 (intakeFlower2 <-> jogFlower2, INTAKE_TIMEOUT_2). Shoot.
 *  4. driveToIntake: flower arm UP + intake on at the start. Then the slowdown jog (60% speed) back
 *     and forth between intakeSlowdownJog and a point BACK_Y_OFFSET lower in Y, with its own cycle
 *     time and timeout, until four or timeout. Intake stops either way.
 *  5. driveToShoot3Optional. If the hive tag is seen, shoot; otherwise skip the volley.
 *  6. Flower arm UP, then (optional) the partner-push paths.
 *
 * The robot pose is written to PoseStorage every loop and again on exit, so it survives an early stop.
 */
public abstract class BaseAuto extends LinearOpMode {

    private enum State {
        SHOOT_PRELOAD,
        DRIVE_TO_FLOWER, JOG_FLOWER_1, DRIVE_TO_SHOOT_1, SHOOT_1,
        DRIVE_TO_FLOWER_2, JOG_FLOWER_2, DRIVE_TO_SHOOT_2, SHOOT_2,
        DRIVE_TO_INTAKE, SLOWDOWN_JOG, DRIVE_TO_SHOOT_3, HIVE_CHECK, SHOOT_3,
        SET_UP_PARTNER_PUSH, PARTNER_PUSH,
        DONE
    }

    private enum JogResult { RUNNING, FULL, TIMEOUT }

    protected final Alliance alliance;
    protected final PoseFactory poseFactory;

    protected Follower follower;
    protected ShooterSubsystem shooter;
    protected IntakeSubsystem intake;
    protected TurretSubsystem turret;
    protected VisionSubsystem vision;

    private State state = State.SHOOT_PRELOAD;

    // Shooting
    private final ElapsedTime firingTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean shotBegun = false;
    private boolean isFeeding = false;

    // Jogging
    private final ElapsedTime jogTimer = new ElapsedTime();
    private final ElapsedTime cycleTimer = new ElapsedTime();
    private final ElapsedTime hiveTimer = new ElapsedTime();
    private Pose jogA;
    private Pose jogB;
    private boolean jogToA = true;
    private double jogCycleSec = 0.3;
    private double jogTimeoutSec = 3.0;
    private boolean jogSlow = false;
    private boolean jogLinearHeading = false;

    private boolean finished = false;

    // Points (rebuilt from AutoPathPoints, mirrored by poseFactory for Red)
    private Pose start;
    private Pose driveToFlower;
    private Pose intakeFlower;
    private Pose jogFlower;
    private Pose driveToShoot;
    private Pose driveToShootControl1, driveToShootControl2, driveToShootControl3;
    private Pose intakeFlower2;
    private Pose intakeFlower2Control1, intakeFlower2Control2;
    private Pose jogFlower2;
    private Pose driveToShoot2;
    private Pose driveToShoot2Control1, driveToShoot2Control2;
    private Pose driveToIntake;
    private Pose driveToIntakeControl1, driveToIntakeControl2, driveToIntakeControl3, driveToIntakeControl4;
    private Pose intakeSlowdownJog;
    private Pose intakeSlowdownJogBack;
    private Pose driveToShoot3Optional;
    private Pose driveToShoot3OptionalControl1, driveToShoot3OptionalControl2, driveToShoot3OptionalControl3;
    private Pose setUpPartnerPush;
    private Pose setUpPartnerPushControl1, setUpPartnerPushControl2, setUpPartnerPushControl3;
    private Pose partnerpushslowdown;

    public BaseAuto(Alliance alliance) {
        this.alliance = alliance;
        // Blue uses the standard frame; Red mirrors across both centerlines (72, 72)
        if (alliance == Alliance.BLUE) {
            this.poseFactory = PoseFactory.degrees();
        } else {
            this.poseFactory = PoseFactory.degrees().mirrorX(72.0).mirrorY(72.0);
        }
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        rebuildPoses();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap, alliance); // pivot UP, alliance tag pipeline

        TurretConfig.ENABLED = true;
        intake.setRaiseFlowerWhenFull(false); // Auto never lets the beam break move the flower arm
        shooter.spinUp();

        intake.flowerUp();
        while (!isStarted() && !isStopRequested()) {
            // Points can be edited in Dashboard during init
            rebuildPoses();
            follower.setPose(start);
            follower.update();

            intake.update(false);
            vision.update();
            telemetry.addData("Alliance", alliance);
            telemetry.addLine("AutoPath initialized. Flower Arm UP.");
            telemetry.addData("Start pose", "X: %.1f, Y: %.1f, H: %.1f", start.x(), start.y(), Math.toDegrees(start.heading()));
            VisionSubsystem.Tag initTag = vision.getBestTag();
            telemetry.addData("Tag", initTag != null ? String.format("ID %d, tx %.1f°", initTag.id, initTag.txDeg) : "none");
            telemetry.update();
        }

        if (isStopRequested()) {
            vision.stop();
            turret.stop();
            shooter.spinDown();
            intake.stop();
            return;
        }

        rebuildPoses();
        Constants.foresightConfig.maxPathSpeed.set(AutoConfig.MAX_PATH_SPEED);
        state = State.SHOOT_PRELOAD;

        try {
            while (opModeIsActive()) {
                follower.update();

                if (!finished) {
                    updateAimAndFlywheel();
                }
                intake.update(isFeeding);
                vision.setPivotDown(intake.isIntaking() && !isFeeding);
                vision.update();
                shooter.update();
                if (!finished) {
                    turret.update();
                    autonomousUpdate();
                }

                // Keep the end pose current every loop so an early stop never loses it
                PoseStorage.setPose(follower.pose());

                sendTelemetry();
            }
        } finally {
            PoseStorage.setPose(follower.pose());
            vision.stop();
            turret.stop();
            shooter.spinDown();
            intake.stop();
        }
    }

    // ==========================================
    // STATE MACHINE
    // ==========================================
    private void autonomousUpdate() {
        switch (state) {
            case SHOOT_PRELOAD:
                if (shootStep(true)) {
                    startIntakeDrive(Paths.line(follower.pose(), driveToFlower).linear(follower.pose(), driveToFlower));
                    state = State.DRIVE_TO_FLOWER;
                }
                break;

            // ---------------- Flower 1 ----------------
            case DRIVE_TO_FLOWER:
                if (!follower.isBusy()) {
                    intake.flowerDown();
                    beginJog(intakeFlower, jogFlower, AutoConfig.JOG_CYCLE_SEC, AutoConfig.INTAKE_TIMEOUT_1, false, false);
                    state = State.JOG_FLOWER_1;
                }
                break;

            case JOG_FLOWER_1:
                if (handleJog() != JogResult.RUNNING) {
                    // FULL: intake already stopped, flower stays down.
                    // TIMEOUT: intake keeps running until the end of driveToShoot.
                    startPath(Paths.curve(follower.pose(), driveToShootControl1, driveToShootControl2,
                            driveToShootControl3, driveToShoot).reverseTangent(), false);
                    state = State.DRIVE_TO_SHOOT_1;
                }
                break;

            case DRIVE_TO_SHOOT_1:
                if (!follower.isBusy()) {
                    intake.stop();
                    state = State.SHOOT_1;
                }
                break;

            case SHOOT_1:
                if (shootStep(false)) {
                    intake.flowerDown();
                    startIntakeDrive(Paths.curve(follower.pose(), intakeFlower2Control1, intakeFlower2Control2, intakeFlower2).tangent());
                    state = State.DRIVE_TO_FLOWER_2;
                }
                break;

            // ---------------- Flower 2 ----------------
            case DRIVE_TO_FLOWER_2:
                if (!follower.isBusy()) {
                    beginJog(intakeFlower2, jogFlower2, AutoConfig.JOG_CYCLE_SEC, AutoConfig.INTAKE_TIMEOUT_2, false, false);
                    state = State.JOG_FLOWER_2;
                }
                break;

            case JOG_FLOWER_2:
                if (handleJog() != JogResult.RUNNING) {
                    startPath(Paths.curve(follower.pose(), driveToShoot2Control1, driveToShoot2Control2,
                            driveToShoot2).reverseTangent(), false);
                    state = State.DRIVE_TO_SHOOT_2;
                }
                break;

            case DRIVE_TO_SHOOT_2:
                if (!follower.isBusy()) {
                    intake.stop();
                    state = State.SHOOT_2;
                }
                break;

            case SHOOT_2:
                if (shootStep(false)) {
                    // Flower arm up + intake on as soon as driveToIntake starts
                    intake.flowerUp();
                    startIntakeDrive(Paths.curve(follower.pose(), driveToIntakeControl1, driveToIntakeControl2,
                            driveToIntakeControl3, driveToIntakeControl4, driveToIntake).tangent());
                    state = State.DRIVE_TO_INTAKE;
                }
                break;

            // ---------------- Slowdown jog ----------------
            case DRIVE_TO_INTAKE:
                if (!follower.isBusy()) {
                    beginJog(intakeSlowdownJog, intakeSlowdownJogBack, AutoConfig.SLOWDOWN_JOG_CYCLE_SEC,
                            AutoConfig.SLOWDOWN_JOG_TIMEOUT, true, true);
                    state = State.SLOWDOWN_JOG;
                }
                break;

            case SLOWDOWN_JOG:
                if (handleJog() != JogResult.RUNNING) {
                    intake.stop(); // full or timeout: stop either way
                    startPath(Paths.curve(follower.pose(), driveToShoot3OptionalControl1, driveToShoot3OptionalControl2,
                            driveToShoot3OptionalControl3, driveToShoot3Optional).reverseTangent(), false);
                    state = State.DRIVE_TO_SHOOT_3;
                }
                break;

            case DRIVE_TO_SHOOT_3:
                if (!follower.isBusy()) {
                    intake.stop();
                    hiveTimer.reset();
                    state = State.HIVE_CHECK;
                }
                break;

            case HIVE_CHECK:
                if (!AutoConfig.REQUIRE_HIVE_FOR_LAST_VOLLEY || vision.hasTag()) {
                    state = State.SHOOT_3;
                } else if (hiveTimer.seconds() >= AutoConfig.HIVE_CHECK_SEC) {
                    finishAuto(); // no hive tag = all 8 made it: skip the volley (no penalties), go straight to the partner push
                }
                break;

            case SHOOT_3:
                if (shootStep(false)) {
                    finishAuto();
                }
                break;

            // ---------------- Finish ----------------
            case SET_UP_PARTNER_PUSH:
                if (!follower.isBusy()) {
                    Pose here = follower.pose();
                    startPath(Paths.line(here, partnerpushslowdown).constant(partnerpushslowdown), true);
                    state = State.PARTNER_PUSH;
                }
                break;

            case PARTNER_PUSH:
                if (!follower.isBusy()) {
                    state = State.DONE;
                }
                break;

            case DONE:
            default:
                PoseStorage.setPose(follower.pose());
                turret.stop();
                shooter.spinDown();
                intake.stop();
                finished = true;
                break;
        }
    }

    /** Last steps: flower arm up, then the partner-push paths (if enabled). */
    private void finishAuto() {
        intake.stop();
        intake.flowerUp();
        if (AutoConfig.RUN_PARTNER_PUSH) {
            startPath(Paths.curve(follower.pose(), setUpPartnerPushControl1, setUpPartnerPushControl2,
                    setUpPartnerPushControl3, setUpPartnerPush).constant(setUpPartnerPush), false);
            state = State.SET_UP_PARTNER_PUSH;
        } else {
            state = State.DONE;
        }
    }

    /** Starts a drive with the intake running and the beam-break sequence re-armed. */
    private void startIntakeDrive(Path path) {
        intake.resetAutoSequence();
        intake.intake();
        startPath(path, false);
    }

    private void startPath(Path path, boolean slowdown) {
        Constants.foresightConfig.maxPathSpeed.set(slowdown ? AutoConfig.SLOWDOWN_PATH_SPEED : AutoConfig.MAX_PATH_SPEED);
        follower.follow(path);
    }

    // ==========================================
    // JOGGING (back and forth between two points)
    // ==========================================
    private void beginJog(Pose a, Pose b, double cycleSec, double timeoutSec, boolean slow, boolean linearHeading) {
        jogA = a;
        jogB = b;
        jogCycleSec = Math.max(0.05, cycleSec);
        jogTimeoutSec = timeoutSec;
        jogSlow = slow;
        jogLinearHeading = linearHeading;
        jogToA = true;

        intake.resetAutoSequence();
        intake.intake();
        jogTimer.reset();
        cycleTimer.reset();
        startJogLeg();
    }

    /** Straight line from wherever the robot is right now to the current jog target. */
    private void startJogLeg() {
        Pose target = jogToA ? jogA : jogB;
        Pose here = follower.pose();
        Path leg = jogLinearHeading
                ? Paths.line(here, target).linear(here, target)
                : Paths.line(here, target).constant(target);
        startPath(leg, jogSlow);
    }

    private JogResult handleJog() {
        if (intake.isConfirmedFull()) {
            intake.stop();
            return JogResult.FULL;
        }
        if (jogTimer.seconds() >= jogTimeoutSec) {
            return JogResult.TIMEOUT;
        }
        if (cycleTimer.seconds() >= jogCycleSec) {
            cycleTimer.reset();
            jogToA = !jogToA;
            startJogLeg();
        }
        return JogResult.RUNNING;
    }

    // ==========================================
    // SHOOTING (same sensor checks as BaseAuto)
    // ==========================================
    /** Runs one volley; returns true on the loop it finishes. Call every loop while in a SHOOT state. */
    private boolean shootStep(boolean firstShot) {
        if (!shotBegun) {
            shotBegun = true;
            isFeeding = false;
            firingTimer.reset();
        }

        if (!isFeeding) {
            double t = firingTimer.seconds();
            boolean ready;
            if (firstShot && !AutoConfig.FIRST_SHOT_WAITS_FOR_RPM) {
                ready = t >= AutoConfig.FIRST_SHOT_DELAY;
            } else {
                double error = Math.abs(shooter.getTargetVelocity() - shooter.getCurrentVelocity());
                boolean isAtSpeed = error <= AutoConfig.RPM_TOLERANCE;
                boolean settled = t >= AutoConfig.DELAY_BEFORE_FIRE;
                boolean timedOut = t >= (AutoConfig.DELAY_BEFORE_FIRE + AutoConfig.MAX_SPINUP_WAIT);
                ready = (settled && isAtSpeed) || timedOut;
            }

            if (!ready) {
                shooter.closeGate();
                intake.stop();
                return false;
            }
            isFeeding = true;
            feedTimer.reset();
        }

        shooter.openGate();
        intake.intakeShooting();

        if (feedTimer.seconds() >= AutoConfig.SHOOT_TIME) {
            shooter.closeGate();
            intake.stop();
            isFeeding = false;
            shotBegun = false;
            return true;
        }
        return false;
    }

    // ==========================================
    // AIM + FLYWHEEL (nearest goal, per-alliance trims)
    // ==========================================
    private void updateAimAndFlywheel() {
        Pose currentPose = follower.pose();
        double rx = currentPose.x();
        double ry = currentPose.y();
        double rh = Math.toDegrees(currentPose.heading());

        // Goal 1 = lower goal, Goal 2 = upper goal (mirrored automatically for Red)
        double g1X = FieldConfig.goalX(alliance, false);
        double g1Y = FieldConfig.goalY(alliance, false);
        double g2X = FieldConfig.goalX(alliance, true);
        double g2Y = FieldConfig.goalY(alliance, true);

        double d1 = Math.hypot(g1X - rx, g1Y - ry);
        double d2 = Math.hypot(g2X - rx, g2Y - ry);

        boolean isGoal1Closer = d1 <= d2;
        double gx = isGoal1Closer ? g1X : g2X;
        double gy = isGoal1Closer ? g1Y : g2Y;
        double dist = isGoal1Closer ? d1 : d2;

        double turretTrim = AutoConfig.turretTrim(alliance, isGoal1Closer);
        double rpmTrim = AutoConfig.rpmTrim(alliance, isGoal1Closer);

        turret.aimAt(rx, ry, rh, gx, gy, turretTrim);
        shooter.setTargetVelocity(ShooterSubsystem.calculateVelocityFromDistance(dist) + rpmTrim);
    }

    // ==========================================
    // TELEMETRY
    // ==========================================
    private void sendTelemetry() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("State", state);
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f°",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        if (state == State.JOG_FLOWER_1 || state == State.JOG_FLOWER_2 || state == State.SLOWDOWN_JOG) {
            telemetry.addData("Jog", "%s  %.1f / %.1f s", jogToA ? "-> A" : "-> B", jogTimer.seconds(), jogTimeoutSec);
        }
        telemetry.addData("Flywheel Target / Actual", "%.0f / %.0f", shooter.getTargetVelocity(), shooter.getCurrentVelocity());
        telemetry.addData("Turret Angle", "%.1f°", turret.getCurrentAngle());
        telemetry.addData("Intake Full", intake.isConfirmedFull());
        telemetry.addData("Flower", intake.isFlowerDown() ? "DOWN" : "UP");
        VisionSubsystem.Tag tag = vision.getBestTag();
        telemetry.addData("Tag", tag != null ? String.format("ID %d, tx %.1f°", tag.id, tag.txDeg) : "none");
        telemetry.update();
    }

    // ==========================================
    // POINTS (mirrored for Red by poseFactory)
    // ==========================================
    private Pose pose(double x, double y, double headingDeg) { return poseFactory.of(x, y, headingDeg); }

    private void rebuildPoses() {
        start = pose(AutoPathPoints.START_X, AutoPathPoints.START_Y, AutoPathPoints.START_H);
        driveToFlower = pose(AutoPathPoints.DRIVE_TO_FLOWER_X, AutoPathPoints.DRIVE_TO_FLOWER_Y, AutoPathPoints.DRIVE_TO_FLOWER_H);
        intakeFlower = pose(AutoPathPoints.INTAKE_FLOWER_X, AutoPathPoints.INTAKE_FLOWER_Y, AutoPathPoints.INTAKE_FLOWER_H);
        jogFlower = pose(AutoPathPoints.JOG_FLOWER_X, AutoPathPoints.JOG_FLOWER_Y, AutoPathPoints.JOG_FLOWER_H);
        driveToShoot = pose(AutoPathPoints.DRIVE_TO_SHOOT_X, AutoPathPoints.DRIVE_TO_SHOOT_Y, AutoPathPoints.DRIVE_TO_SHOOT_H);
        driveToShootControl1 = pose(AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_1_X, AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_1_Y, 0);
        driveToShootControl2 = pose(AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_2_X, AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_2_Y, 0);
        driveToShootControl3 = pose(AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_3_X, AutoPathPoints.DRIVE_TO_SHOOT_CONTROL_3_Y, 0);
        intakeFlower2 = pose(AutoPathPoints.INTAKE_FLOWER_2_X, AutoPathPoints.INTAKE_FLOWER_2_Y, AutoPathPoints.INTAKE_FLOWER_2_H);
        intakeFlower2Control1 = pose(AutoPathPoints.INTAKE_FLOWER_2_CONTROL_1_X, AutoPathPoints.INTAKE_FLOWER_2_CONTROL_1_Y, 0);
        intakeFlower2Control2 = pose(AutoPathPoints.INTAKE_FLOWER_2_CONTROL_2_X, AutoPathPoints.INTAKE_FLOWER_2_CONTROL_2_Y, 0);
        jogFlower2 = pose(AutoPathPoints.JOG_FLOWER_2_X, AutoPathPoints.JOG_FLOWER_2_Y, AutoPathPoints.JOG_FLOWER_2_H);
        driveToShoot2 = pose(AutoPathPoints.DRIVE_TO_SHOOT_2_X, AutoPathPoints.DRIVE_TO_SHOOT_2_Y, AutoPathPoints.DRIVE_TO_SHOOT_2_H);
        driveToShoot2Control1 = pose(AutoPathPoints.DRIVE_TO_SHOOT_2_CONTROL_1_X, AutoPathPoints.DRIVE_TO_SHOOT_2_CONTROL_1_Y, 0);
        driveToShoot2Control2 = pose(AutoPathPoints.DRIVE_TO_SHOOT_2_CONTROL_2_X, AutoPathPoints.DRIVE_TO_SHOOT_2_CONTROL_2_Y, 0);
        driveToIntake = pose(AutoPathPoints.DRIVE_TO_INTAKE_X, AutoPathPoints.DRIVE_TO_INTAKE_Y, AutoPathPoints.DRIVE_TO_INTAKE_H);
        driveToIntakeControl1 = pose(AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_1_X, AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_1_Y, 0);
        driveToIntakeControl2 = pose(AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_2_X, AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_2_Y, 0);
        driveToIntakeControl3 = pose(AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_3_X, AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_3_Y, 0);
        driveToIntakeControl4 = pose(AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_4_X, AutoPathPoints.DRIVE_TO_INTAKE_CONTROL_4_Y, 0);
        intakeSlowdownJog = pose(AutoPathPoints.INTAKE_SLOWDOWN_JOG_X, AutoPathPoints.INTAKE_SLOWDOWN_JOG_Y, AutoPathPoints.INTAKE_SLOWDOWN_JOG_H);
        intakeSlowdownJogBack = pose(AutoPathPoints.INTAKE_SLOWDOWN_JOG_X,
                AutoPathPoints.INTAKE_SLOWDOWN_JOG_Y - AutoPathPoints.INTAKE_SLOWDOWN_JOG_BACK_Y_OFFSET,
                AutoPathPoints.INTAKE_SLOWDOWN_JOG_H);
        driveToShoot3Optional = pose(AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_X, AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_Y, AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_H);
        driveToShoot3OptionalControl1 = pose(AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_1_X, AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_1_Y, 0);
        driveToShoot3OptionalControl2 = pose(AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_2_X, AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_2_Y, 0);
        driveToShoot3OptionalControl3 = pose(AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_3_X, AutoPathPoints.DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_3_Y, 0);
        setUpPartnerPush = pose(AutoPathPoints.SET_UP_PARTNER_PUSH_X, AutoPathPoints.SET_UP_PARTNER_PUSH_Y, AutoPathPoints.SET_UP_PARTNER_PUSH_H);
        setUpPartnerPushControl1 = pose(AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_1_X, AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_1_Y, 0);
        setUpPartnerPushControl2 = pose(AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_2_X, AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_2_Y, 0);
        setUpPartnerPushControl3 = pose(AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_3_X, AutoPathPoints.SET_UP_PARTNER_PUSH_CONTROL_3_Y, 0);
        partnerpushslowdown = pose(AutoPathPoints.PARTNERPUSHSLOWDOWN_X, AutoPathPoints.PARTNERPUSHSLOWDOWN_Y, AutoPathPoints.PARTNERPUSHSLOWDOWN_H);
    }
}