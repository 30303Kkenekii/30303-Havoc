package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.configurables.AutoConfig;
import org.firstinspires.ftc.teamcode.configurables.AutoPathPoints;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Step-through version of AutoPath for placing points.
 *
 *   X = run the NEXT path          (Dashboard edits to AutoPathPoints are picked up on every press)
 *   Y = go back to the PREVIOUS point (drives a straight line from where the robot is to that point)
 *   B = release: the drivetrain stops and floats so you can push the robot to a spot and read its
 *       pose from telemetry, then type that pose into AutoPathPoints in Dashboard.
 *
 * "Point N" = the end pose of path N. Point 0 = the start pose.
 * Paths named "slowdown" run at AutoConfig.SLOWDOWN_PATH_SPEED, everything else at MAX_PATH_SPEED.
 */
@Autonomous(name = "AutoPath Stepper", group = "Tuners")
public class AutoPathStepper extends LinearOpMode {

    private static final String[] STEP_NAMES = {
            "start",
            "driveToFlower", "intakeFlower", "jogFlower", "driveToShoot", "intakeFlower2", "jogFlower2",
            "driveToShoot2", "driveToIntake", "intakeSlowdownJog", "driveToShoot3Optional",
            "setUpPartnerPush", "partnerpushslowdown"
    };
    private static final boolean[] STEP_SLOW = {
            false, false, false, false, false, false, false, false, false, true, false, false, true
    };
    private static final String[] MOTOR_NAMES = {"frontLeft", "frontRight", "rearLeft", "rearRight"};

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private int point = 0;          // index of the point the robot is at / heading to
    private boolean released = false;
    private String status = "ready";
    private boolean lastX, lastY, lastB;

    private Pose start;
    private Pose driveToFlower;
    private Pose intakeFlower;
    private Pose jogFlower;
    private Pose driveToShoot;
    private Pose driveToShootControl1;
    private Pose driveToShootControl2;
    private Pose driveToShootControl3;
    private Pose intakeFlower2;
    private Pose intakeFlower2Control1;
    private Pose intakeFlower2Control2;
    private Pose jogFlower2;
    private Pose driveToShoot2;
    private Pose driveToShoot2Control1;
    private Pose driveToShoot2Control2;
    private Pose driveToIntake;
    private Pose driveToIntakeControl1;
    private Pose driveToIntakeControl2;
    private Pose driveToIntakeControl3;
    private Pose driveToIntakeControl4;
    private Pose intakeSlowdownJogStart;
    private Pose intakeSlowdownJog;
    private Pose driveToShoot3Optional;
    private Pose driveToShoot3OptionalControl1;
    private Pose driveToShoot3OptionalControl2;
    private Pose driveToShoot3OptionalControl3;
    private Pose setUpPartnerPush;
    private Pose setUpPartnerPushControl1;
    private Pose setUpPartnerPushControl2;
    private Pose setUpPartnerPushControl3;
    private Pose partnerpushslowdown;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        rebuildPoses();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("AutoPath Stepper ready. X = next path, Y = previous point, B = release.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean x = gamepad1.x, y = gamepad1.y, b = gamepad1.b;

            if (x && !lastX) goNext();
            if (y && !lastY) goPrevious();
            if (b && !lastB) release();
            lastX = x; lastY = y; lastB = b;

            follower.update();
            if (released) setDriveFloat();

            Pose pose = follower.pose();
            telemetry.addData("Status", status);
            telemetry.addData("Point", "%d: %s", point, STEP_NAMES[point]);
            telemetry.addData("Next path", point < 12 ? STEP_NAMES[point + 1] : "(none)");
            telemetry.addData("Following", follower.isBusy());
            telemetry.addLine(String.format("POSE  x=%.2f  y=%.2f  heading=%.2f", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            if (follower.isBusy()) telemetry.addData("Distance remaining", "%.2f", follower.distanceToEndpoint());
            telemetry.update();
        }
        follower.stop();
    }

    // ==========================================
    // CONTROLS
    // ==========================================
    private void goNext() {
        if (point >= 12) { status = "already at the last point"; return; }
        rebuildPoses();
        released = false;
        point++;
        startPath(buildPath(point), STEP_SLOW[point]);
        status = "running path " + point + " (" + STEP_NAMES[point] + ")";
    }

    private void goPrevious() {
        if (point <= 0) { status = "already at the start point"; return; }
        rebuildPoses();
        released = false;
        point--;
        // Straight line from wherever the robot is now to the previous point
        Pose here = follower.pose();
        Pose target = endPoseOf(point);
        startPath(Paths.line(here, target).linear(here, target), false);
        status = "returning to point " + point + " (" + STEP_NAMES[point] + ")";
    }

    private void release() {
        released = true;
        follower.stop();
        status = "RELEASED: push the robot, then copy the pose";
    }

    private void startPath(Path path, boolean slowdown) {
        Constants.foresightConfig.maxPathSpeed.set(slowdown ? AutoConfig.SLOWDOWN_PATH_SPEED : AutoConfig.MAX_PATH_SPEED);
        follower.follow(path);
    }

    /** Lets the drive motors coast so the robot can be pushed by hand. */
    private void setDriveFloat() {
        for (String name : MOTOR_NAMES) {
            hardwareMap.get(DcMotor.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    // ==========================================
    // POINTS (re-read from Dashboard on every press)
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
        intakeSlowdownJogStart = pose(AutoPathPoints.INTAKE_SLOWDOWN_JOG_START_X, AutoPathPoints.INTAKE_SLOWDOWN_JOG_START_Y, AutoPathPoints.INTAKE_SLOWDOWN_JOG_START_H);
        intakeSlowdownJog = pose(AutoPathPoints.INTAKE_SLOWDOWN_JOG_X, AutoPathPoints.INTAKE_SLOWDOWN_JOG_Y, AutoPathPoints.INTAKE_SLOWDOWN_JOG_H);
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

    private Pose endPoseOf(int index) {
        switch (index) {
            case 0:  return start;
            case 1:  return driveToFlower;
            case 2:  return intakeFlower;
            case 3:  return jogFlower;
            case 4:  return driveToShoot;
            case 5:  return intakeFlower2;
            case 6:  return jogFlower2;
            case 7:  return driveToShoot2;
            case 8:  return driveToIntake;
            case 9:  return intakeSlowdownJog;
            case 10: return driveToShoot3Optional;
            case 11: return setUpPartnerPush;
            default: return partnerpushslowdown;
        }
    }

    private Path buildPath(int index) {
        switch (index) {
            case 1:  return Paths.line(start, driveToFlower).linear(start, driveToFlower);
            case 2:  return Paths.line(driveToFlower, intakeFlower).constant(intakeFlower);
            case 3:  return Paths.line(intakeFlower, jogFlower).constant(jogFlower);
            case 4:  return Paths.curve(jogFlower, driveToShootControl1, driveToShootControl2, driveToShootControl3, driveToShoot).reverseTangent();
            case 5:  return Paths.curve(driveToShoot, intakeFlower2Control1, intakeFlower2Control2, intakeFlower2).tangent();
            case 6:  return Paths.line(intakeFlower2, jogFlower2).constant(jogFlower2);
            case 7:  return Paths.curve(jogFlower2, driveToShoot2Control1, driveToShoot2Control2, driveToShoot2).reverseTangent();
            case 8:  return Paths.curve(driveToShoot2, driveToIntakeControl1, driveToIntakeControl2, driveToIntakeControl3, driveToIntakeControl4, driveToIntake).tangent();
            case 9:  return Paths.line(intakeSlowdownJogStart, intakeSlowdownJog).linear(intakeSlowdownJogStart, intakeSlowdownJog);
            case 10: return Paths.curve(intakeSlowdownJog, driveToShoot3OptionalControl1, driveToShoot3OptionalControl2, driveToShoot3OptionalControl3, driveToShoot3Optional).reverseTangent();
            case 11: return Paths.curve(driveToShoot3Optional, setUpPartnerPushControl1, setUpPartnerPushControl2, setUpPartnerPushControl3, setUpPartnerPush).constant(setUpPartnerPush);
            default: return Paths.line(setUpPartnerPush, partnerpushslowdown).constant(partnerpushslowdown);
        }
    }
}