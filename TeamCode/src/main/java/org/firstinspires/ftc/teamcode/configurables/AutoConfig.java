package org.firstinspires.ftc.teamcode.configurables;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.opmodes.Alliance.Alliance;

/**
 * Every Dashboard-tunable value for Autonomous lives here.
 *
 * "Goal 1" = LOWER goal (Y < Y_SWITCH_LINE), "Goal 2" = UPPER goal (Y >= Y_SWITCH_LINE),
 * for both alliances. Auto always aims at whichever of the two goals is nearest the robot,
 * then applies that alliance + goal's own turret trim and RPM trim.
 */
@Config
public class AutoConfig {

    // ==========================================
    // 1. TIMINGS
    // ==========================================
    public static double DELAY_BEFORE_FIRE = 1.0;   // Settle time after arriving, before feeding
    public static double SHOOT_TIME = 0.60;         // How long the feed runs per volley
    public static double RPM_TOLERANCE = 20.0;      // "At speed" window (TPS)
    public static double MAX_SPINUP_WAIT = 2.0;     // Extra wait before feeding anyway

    public static double INTAKE_TIMEOUT_1 = 3.5;    // First intake leg
    public static double INTAKE_TIMEOUT_2 = 3.5;    // Second intake leg

    public static double MAX_PATH_SPEED = 1.00;     // Foresight max path speed (1.00 = 100%)
    public static double SLOWDOWN_PATH_SPEED = 0.60; // Paths named "slowdown" (fraction of max path speed)

    // --- First shot ---
    // false = the preload volley fires after FIRST_SHOT_DELAY without waiting for flywheel RPM.
    // true  = it waits for RPM (or the timeout) like every other volley.
    public static boolean FIRST_SHOT_WAITS_FOR_RPM = false;
    public static double FIRST_SHOT_DELAY = 0.30;   // Small pause so the turret can point (used when not waiting for RPM)

    // --- Flower jogging (back and forth between intakeFlower <-> jogFlower, and flower 2) ---
    // Each flower uses INTAKE_TIMEOUT_1 / INTAKE_TIMEOUT_2 above as its total time limit.
    public static double JOG_CYCLE_SEC = 0.30;      // Time on each leg before switching to the other point

    // --- Final slowdown jog (intakeSlowdownJog <-> point 3 in lower in Y), own timer + cycle ---
    public static double SLOWDOWN_JOG_CYCLE_SEC = 0.30;
    public static double SLOWDOWN_JOG_TIMEOUT = 3.0;

    // --- Last volley (reassurance) ---
    public static boolean REQUIRE_HIVE_FOR_LAST_VOLLEY = true; // true = skip shooting if no hive tag is seen
    public static double HIVE_CHECK_SEC = 0.30;                // How long to look for the tag after arriving

    // --- Finish ---
    public static boolean RUN_PARTNER_PUSH = true;  // Run setUpPartnerPush + partnerpushslowdown after the last volley

    // ==========================================
    // 2. BLUE ALLIANCE TRIMS
    // ==========================================
    public static double BLUE_GOAL1_TURRET_TRIM = 0.0;   // degrees
    public static double BLUE_GOAL1_RPM_TRIM = -100;     // TPS added to the curve
    public static double BLUE_GOAL2_TURRET_TRIM = 0.0;
    public static double BLUE_GOAL2_RPM_TRIM = -100;

    // ==========================================
    // 3. RED ALLIANCE TRIMS
    // (RPM defaults are the old "-100 general trim + 70 red-only trim" = -30)
    // ==========================================
    public static double RED_GOAL1_TURRET_TRIM = 0.0;
    public static double RED_GOAL1_RPM_TRIM = -30;
    public static double RED_GOAL2_TURRET_TRIM = 0.0;
    public static double RED_GOAL2_RPM_TRIM = -30;

    // ==========================================
    // Lookup helpers
    // ==========================================
    public static double turretTrim(Alliance alliance, boolean goal1) {
        if (alliance == Alliance.BLUE) {
            return goal1 ? BLUE_GOAL1_TURRET_TRIM : BLUE_GOAL2_TURRET_TRIM;
        }
        return goal1 ? RED_GOAL1_TURRET_TRIM : RED_GOAL2_TURRET_TRIM;
    }

    public static double rpmTrim(Alliance alliance, boolean goal1) {
        if (alliance == Alliance.BLUE) {
            return goal1 ? BLUE_GOAL1_RPM_TRIM : BLUE_GOAL2_RPM_TRIM;
        }
        return goal1 ? RED_GOAL1_RPM_TRIM : RED_GOAL2_RPM_TRIM;
    }
}