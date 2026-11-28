package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.configurables.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Holds the turret at what the code currently thinks is 0 degrees, so you can see how far off
 * it physically is.
 *
 * Workflow:
 * Hold zero degrees(middle) and offset the turret mechanically.
 *
 * Controls:
 *   X          Release motors (hand-turn the turret)
 *   B          Hold at 0 again
 *   D-Pad      Hold test angles: Up = 0, Left = -90, Right = +90, Down = -170
 *   Left Bumper   Set MIN_ANGLE_DEG to the current angle (+ LIMIT_MARGIN_DEG inward)
 *   Right Bumper  Set MAX_ANGLE_DEG to the current angle (- LIMIT_MARGIN_DEG inward)
 */
@Config
@TeleOp(name = "Turret Zero Holder", group = "Tuners")
public class TurretZeroHolder extends LinearOpMode {

    /** Backs the captured limits off the hard stops by this many degrees. */
    public static double LIMIT_MARGIN_DEG = 3.0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        TurretSubsystem turret = new TurretSubsystem(hardwareMap);

        telemetry.addLine("=== Turret Zero Holder ===");
        telemetry.addLine("Start: holds the code's 0 so you can see the error.");
        telemetry.addLine("X = release (hand-turn) | A = capture zero | B = hold 0");
        telemetry.addLine("D-Pad: Up 0, Left -90, Right +90, Down -170");
        telemetry.addLine("Bumpers: LB = set MIN limit, RB = set MAX limit");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean holding = true;
        turret.setTargetAngle(0.0);

        boolean lastA = false;
        boolean lastLeftBumper = false;
        boolean lastRightBumper = false;

        while (opModeIsActive()) {
            // --- Mode / target selection ---
            if (gamepad1.x) holding = false;
            if (gamepad1.b || gamepad1.dpad_up) { holding = true; turret.setTargetAngle(0.0); }
            if (gamepad1.dpad_left)  { holding = true; turret.setTargetAngle(-90.0); }
            if (gamepad1.dpad_right) { holding = true; turret.setTargetAngle(90.0); }
            if (gamepad1.dpad_down)  { holding = true; turret.setTargetAngle(-170.0); }

            // When released, ENABLED=false makes update() read the angle but send zero power
            TurretConfig.ENABLED = holding;
            turret.update();
            double angle = turret.getCurrentAngle();


            // --- Capture travel limits (edge-triggered) ---
            if (gamepad1.left_bumper && !lastLeftBumper) {
                TurretConfig.MIN_ANGLE_DEG = angle + LIMIT_MARGIN_DEG;
            }
            if (gamepad1.right_bumper && !lastRightBumper) {
                TurretConfig.MAX_ANGLE_DEG = angle - LIMIT_MARGIN_DEG;
            }
            lastLeftBumper = gamepad1.left_bumper;
            lastRightBumper = gamepad1.right_bumper;

            // --- Telemetry ---
            telemetry.addData("Mode", holding ? "HOLDING" : "RELEASED (hand-turn it)");
            telemetry.addData("Target", "%.1f°", turret.getTargetAngle());
            telemetry.addData("Corrected Angle", "%.2f°", angle);
            telemetry.addData("Power", "%.2f", turret.getPower());
            telemetry.addData("Active Sensor", turret.isLatchedToLeft() ? "LEFT (LATCHED)" : "RIGHT (PRIMARY)");

            telemetry.addLine("\n=== COPY-PASTE TO TurretConfig.java ===");

            telemetry.addLine(String.format("MIN_ANGLE_DEG = %.1f;", TurretConfig.MIN_ANGLE_DEG));
            telemetry.addLine(String.format("MAX_ANGLE_DEG = %.1f;", TurretConfig.MAX_ANGLE_DEG));
            telemetry.update();
        }

        TurretConfig.ENABLED = true;
        turret.stop();
    }
}