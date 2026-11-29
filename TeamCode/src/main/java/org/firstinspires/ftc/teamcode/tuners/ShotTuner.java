package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LEDIndicator;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShotSolver;
import org.firstinspires.ftc.teamcode.configurables.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@Config
@TeleOp(name = "Shot Tuner", group = "Tuners")
public class ShotTuner extends LinearOpMode {

    // ==========================================
    // ALLIANCE & GOAL COORDINATES (Configurable)
    // ==========================================
    public static boolean IS_BLUE = true; // Toggle in Dashboard or with [Back] button

    // Blue Goals
    public static double BLUE_GOAL_1_X = 83.75;
    public static double BLUE_GOAL_1_Y = 57.75;
    public static double BLUE_GOAL_2_X = 83.75;
    public static double BLUE_GOAL_2_Y = 84.75;

    // Red Goals (Mirrored across 144" field)
    public static double RED_GOAL_1_X = 60.25;
    public static double RED_GOAL_1_Y = 86.25;
    public static double RED_GOAL_2_X = 60.25;
    public static double RED_GOAL_2_Y = 59.25;

    // ==========================================
    // TUNER SETTINGS
    // ==========================================
    public static double BASE_VELOCITY_TPS = 2220; // Starting flywheel speed
    public static int COARSE_STEP_TPS = 50;        // D-Pad trim step
    public static double TURRET_TRIM_STEP = 0.5;   // Bumper aim step

    // Shot table
    public static boolean CLEAR_TABLE = false;     // Tick in Dashboard to wipe the table (resets itself)
    public static int TABLE_ROWS_SHOWN = 0;        // Rows printed in telemetry (0 = all). Desmos lists always include every row.

    // Subsystems & Followers
    private Follower follower;
    private PoseFactory poseFactory;

    private IntakeSubsystem intake;
    private ShooterSubsystem shooter;
    private TurretSubsystem turret;
    private LEDIndicator led;
    private ShotSolver shotSolver;

    // Runtime adjustments
    private double currentTargetTps = BASE_VELOCITY_TPS;
    private double currentTurretTrim = 0.0;

    // Shot table: distance to goal vs. target flywheel TPS. Grows without limit, and is static so it
    // survives stopping/restarting this OpMode (until the Robot Controller app restarts). Every change
    // is also saved to /sdcard/FIRST/shot_table.csv on the Robot Controller phone / Control Hub.
    private static class DataPoint {
        final double dist, tps;
        DataPoint(double d, double v) { dist = d; tps = v; }
    }
    private static final List<DataPoint> TABLE = new ArrayList<>();
    private static final String TABLE_FILE_NAME = "shot_table.csv";
    private String fileStatus = "not saved yet";

    // Transfer gate hold (A toggles). While held, the gate is re-opened every loop, even after a shot.
    private boolean gateHeldOpen = false;

    // Button edge-detection trackers
    private boolean lastBack = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastOptions = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // 1. Initialize Pedro Pathing at DEFAULT Origin (6.625, 7.25, 0.0°)
        follower = Constants.create(hardwareMap);
        poseFactory = PoseFactory.degrees();
        Pose startPose = poseFactory.of(
                PoseStorage.DEFAULT_X,
                PoseStorage.DEFAULT_Y,
                PoseStorage.DEFAULT_HEADING
        );
        follower.setPose(startPose);
        follower.update();

        // 2. Initialize Subsystems & Coordinators
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        led = new LEDIndicator(hardwareMap);
        shotSolver = new ShotSolver(intake, shooter);

        TurretConfig.ENABLED = true;
        currentTargetTps = BASE_VELOCITY_TPS;

        telemetry.addLine("=== Shot & Distance Tuner Ready ===");
        telemetry.addLine("Controls:");
        telemetry.addLine(" - Drive: Right Stick (drive/strafe), Left Stick X (turn)");
        telemetry.addLine(" - [Back]: Toggle Alliance (Blue <-> Red)");
        telemetry.addLine(" - D-Pad Up / Down: Target TPS +/- 50");
        telemetry.addLine(" - Bumpers: Turret Trim +/- 0.5°");
        telemetry.addLine(" - Stick Buttons: Flywheel ON / OFF");
        telemetry.addLine(" - Right Trigger: Shoot Test Ball");
        telemetry.addLine(" - Left Trigger: Eject | [X]: Intake | [Y]: Stop intake");
        telemetry.addLine(" - [A]: Toggle transfer gate HELD OPEN");
        telemetry.addLine(" - [Options]: Save row (Distance, Target TPS) to the table");
        telemetry.addLine(" - [B]: Undo last row | Dashboard CLEAR_TABLE: wipe table");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // -----------------------------------------------------------
            // 1. Drivetrain Manual Driving (Pedro driveOrHold)
            // -----------------------------------------------------------
            ManualDrive.driveOrHold(
                    follower,
                    -gamepad1.right_stick_y,
                    -gamepad1.right_stick_x,
                    -gamepad1.left_stick_x
            );
            follower.update();

            // -----------------------------------------------------------
            // 2. Alliance Toggle ([Back] button or Dashboard)
            // -----------------------------------------------------------
            if (gamepad1.back && !lastBack) {
                IS_BLUE = !IS_BLUE;
            }
            lastBack = gamepad1.back;

            // -----------------------------------------------------------
            // 3. Pose & Nearest Goal Math
            // -----------------------------------------------------------
            Pose currentPose = follower.pose();
            double robotX = currentPose.x();
            double robotY = currentPose.y();
            double robotHeadingDeg = Math.toDegrees(currentPose.heading());

            // Active alliance goal coordinates
            double g1X = IS_BLUE ? BLUE_GOAL_1_X : RED_GOAL_1_X;
            double g1Y = IS_BLUE ? BLUE_GOAL_1_Y : RED_GOAL_1_Y;
            double g2X = IS_BLUE ? BLUE_GOAL_2_X : RED_GOAL_2_X;
            double g2Y = IS_BLUE ? BLUE_GOAL_2_Y : RED_GOAL_2_Y;

            // Compute distance to both goals and pick the NEAREST one
            double dist1 = Math.hypot(g1X - robotX, g1Y - robotY);
            double dist2 = Math.hypot(g2X - robotX, g2Y - robotY);

            boolean isGoal1Nearest = dist1 <= dist2;
            double targetGoalX = isGoal1Nearest ? g1X : g2X;
            double targetGoalY = isGoal1Nearest ? g1Y : g2Y;
            double distanceToGoal = isGoal1Nearest ? dist1 : dist2;

            // Vector angle to nearest goal
            double dx = targetGoalX - robotX;
            double dy = targetGoalY - robotY;
            double fieldAngleToGoal = Math.toDegrees(Math.atan2(dy, dx));

            double relativeAngle = fieldAngleToGoal - robotHeadingDeg;
            while (relativeAngle > 180.0) relativeAngle -= 360.0;
            while (relativeAngle < -180.0) relativeAngle += 360.0;

            // -----------------------------------------------------------
            // 4. Turret Trim Controls (Bumpers)
            // -----------------------------------------------------------
            if (gamepad1.right_bumper && !lastRightBumper) currentTurretTrim += TURRET_TRIM_STEP;
            if (gamepad1.left_bumper && !lastLeftBumper)   currentTurretTrim -= TURRET_TRIM_STEP;
            lastRightBumper = gamepad1.right_bumper;
            lastLeftBumper = gamepad1.left_bumper;

            double turretTargetAngle = -relativeAngle + currentTurretTrim;
            turret.setTargetAngle(turretTargetAngle);

            // -----------------------------------------------------------
            // 5. Flywheel Velocity Controls (D-Pad Up / Down)
            // -----------------------------------------------------------
            if (gamepad1.dpad_up && !lastDpadUp)     currentTargetTps += COARSE_STEP_TPS;
            if (gamepad1.dpad_down && !lastDpadDown) currentTargetTps = Math.max(0, currentTargetTps - COARSE_STEP_TPS);
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;

            if (gamepad1.right_stick_button) shooter.spinUp();
            if (gamepad1.left_stick_button)  shooter.spinDown();

            shooter.setTargetVelocity(currentTargetTps);

            // -----------------------------------------------------------
            // 6. Shooting & Intake Controls
            // -----------------------------------------------------------
            if (gamepad1.right_trigger > 0.3) shotSolver.startShoot();

            // Regular intake + auto gate sequence (same rules as TeleOp: hands off while a shot runs)
            if (!shotSolver.isBusy()) {
                if (gamepad1.left_trigger > 0.3)  intake.eject();
                else if (gamepad1.x)             intake.intake();
                else if (gamepad1.y)             intake.stop();

                if (intake.shouldOpenGate()) shooter.openGate();
            }

            // Transfer gate hold toggle ([A])
            if (gamepad1.a && !lastA) {
                gateHeldOpen = !gateHeldOpen;
                if (!gateHeldOpen && !shotSolver.isBusy()) shooter.closeGate();
            }
            lastA = gamepad1.a;

            // -----------------------------------------------------------
            // 7. Shot Table ([Options] saves a row, [B] undoes the last row)
            // -----------------------------------------------------------
            if (gamepad1.options && !lastOptions) {
                TABLE.add(new DataPoint(distanceToGoal, currentTargetTps));
                saveTableToFile();
            }
            lastOptions = gamepad1.options;

            if (gamepad1.b && !lastB && !TABLE.isEmpty()) {
                TABLE.remove(TABLE.size() - 1);
                saveTableToFile();
            }
            lastB = gamepad1.b;

            if (CLEAR_TABLE) {
                TABLE.clear();
                CLEAR_TABLE = false;
                saveTableToFile();
            }

            // -----------------------------------------------------------
            // 8. Run Subsystem Updates
            // -----------------------------------------------------------
            intake.update(shotSolver.isShooting());
            shooter.update();
            turret.update();
            shotSolver.update();

            // Keep the transfer gate open if it's being held (overrides the shot sequence's close)
            if (gateHeldOpen) shooter.openGate();

            // -----------------------------------------------------------
            // 9. Telemetry & Live Regression Math
            // -----------------------------------------------------------
            sendTelemetry(robotX, robotY, robotHeadingDeg, distanceToGoal, isGoal1Nearest ? 1 : 2, targetGoalX, targetGoalY);
        }

        turret.stop();
        shooter.spinDown();
    }

    /** Rewrites the whole CSV so undo / clear stay in sync with the table. */
    private void saveTableToFile() {
        try {
            File file = new File(AppUtil.FIRST_FOLDER, TABLE_FILE_NAME);
            try (FileWriter writer = new FileWriter(file, false)) {
                writer.write("distance_in,target_tps ");
                for (DataPoint p : TABLE) {
                    writer.write(String.format(Locale.US, "%.2f,%.0f ", p.dist, p.tps));
                }
            }
            fileStatus = "saved " + file.getPath();
        } catch (Exception e) {
            fileStatus = "SAVE FAILED: " + e.getMessage();
        }
    }

    private void sendTelemetry(double rx, double ry, double rh, double dist, int goalNum, double gx, double gy) {
        telemetry.addLine("========================================");
        telemetry.addData(">> DISTANCE TO GOAL <<", "%.2f INCHES", dist);
        telemetry.addData("Target Flywheel TPS", "%.0f TPS  (Actual: %.0f)", currentTargetTps, shooter.getCurrentVelocity());
        telemetry.addData("Turret Aim Trim", "%.1f° (Target: %.1f°, Actual: %.1f°)", currentTurretTrim, turret.getTargetAngle(), turret.getCurrentAngle());
        telemetry.addLine("========================================");

        telemetry.addData("Alliance", IS_BLUE ? "BLUE" : "RED");
        telemetry.addData("Tracking Nearest", "Goal %d at (%.1f, %.1f)", goalNum, gx, gy);
        telemetry.addData("Robot Position", "X: %.2f, Y: %.2f, H: %.1f°", rx, ry, rh);
        telemetry.addData("Flywheel Active", shooter.isFlywheelOn());

        telemetry.addData("Transfer Gate", gateHeldOpen ? "HELD OPEN (press A to release)"
                : (shooter.isGateOpen() ? "open (auto)" : "closed"));

        // ---- Shot table ----
        telemetry.addLine("----------------------------------------");
        telemetry.addData("Table Rows", "%d  ([Options] save, [B] undo)", TABLE.size());
        telemetry.addData("CSV File", fileStatus);

        if (TABLE.size() >= 2) {
            double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
            int n = TABLE.size();
            for (DataPoint p : TABLE) {
                sumX += p.dist;
                sumY += p.tps;
                sumXY += p.dist * p.tps;
                sumX2 += p.dist * p.dist;
            }
            double denom = n * sumX2 - sumX * sumX;
            if (Math.abs(denom) > 1e-9) {
                double slope = (n * sumXY - sumX * sumY) / denom;
                double intercept = (sumY - slope * sumX) / n;
                telemetry.addLine(String.format(Locale.US, "Linear Fit: TPS = (%.3f * Dist) + %.1f", slope, intercept));
            } else {
                telemetry.addLine("Linear Fit: need at least 2 different distances");
            }
        }

        if (!TABLE.isEmpty()) {
            StringBuilder xs = new StringBuilder();
            StringBuilder ys = new StringBuilder();
            for (int i = 0; i < TABLE.size(); i++) {
                if (i > 0) {
                    xs.append(",");
                    ys.append(",");
                }
                xs.append(String.format(Locale.US, "%.2f", TABLE.get(i).dist));
                ys.append(String.format(Locale.US, "%.0f", TABLE.get(i).tps));
            }

            // Each of these lines can be pasted straight into its own Desmos expression box
            telemetry.addLine("DESMOS lists (paste each line into its own expression):");
            telemetry.addLine("x_1=[" + xs + "]");
            telemetry.addLine("y_1=[" + ys + "]");
            telemetry.addLine("DESMOS linear regression:");
            telemetry.addLine("y_1~m*x_1+b");
            telemetry.addLine("DESMOS quartic regression (needs 5+ rows):");
            telemetry.addLine("y_1~a*x_1^4+b*x_1^3+c*x_1^2+d*x_1+e");

            // Same data as rows (distance<TAB>TPS) for pasting into a Desmos table
            telemetry.addLine("TABLE rows (Distance <TAB> Target TPS):");
            int firstRow = (TABLE_ROWS_SHOWN > 0) ? Math.max(0, TABLE.size() - TABLE_ROWS_SHOWN) : 0;
            for (int i = firstRow; i < TABLE.size(); i++) {
                telemetry.addLine(String.format(Locale.US, "%.2f	%.0f", TABLE.get(i).dist, TABLE.get(i).tps));
            }
        }

        telemetry.update();
    }
}