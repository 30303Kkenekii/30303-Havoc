package org.firstinspires.ftc.teamcode.configurables;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every AutoPath point, editable live in FTC Dashboard (Configuration > AutoPathPoints).
 * X / Y in inches, H = heading in degrees. Curve control points have no heading.
 * Edits apply the NEXT time you press X or Y in AutoPath Stepper, and when the real auto is Started. Copy final numbers back here and redeploy to keep them.
 */
@Config
public class AutoPathPoints {
    public static double START_X = 87.842;
    public static double START_Y = 133.7579;
    public static double START_H = 270;

    public static double DRIVE_TO_FLOWER_X = 117.0794;
    public static double DRIVE_TO_FLOWER_Y = 93.8004;
    public static double DRIVE_TO_FLOWER_H = 0;

    public static double INTAKE_FLOWER_X = 122;
    public static double INTAKE_FLOWER_Y = 93;
    public static double INTAKE_FLOWER_H = 0;

    public static double JOG_FLOWER_X = 125.8;
    public static double JOG_FLOWER_Y = 93;
    public static double JOG_FLOWER_H = 0;

    public static double DRIVE_TO_SHOOT_X = 81.4139;
    public static double DRIVE_TO_SHOOT_Y = 7.3113;
    public static double DRIVE_TO_SHOOT_H = 89.856;

    public static double DRIVE_TO_SHOOT_CONTROL_1_X = 96.5567;
    public static double DRIVE_TO_SHOOT_CONTROL_1_Y = 96.6657;

    public static double DRIVE_TO_SHOOT_CONTROL_2_X = 127.1392;
    public static double DRIVE_TO_SHOOT_CONTROL_2_Y = 17.4873;

    public static double DRIVE_TO_SHOOT_CONTROL_3_X = 81.4635;
    public static double DRIVE_TO_SHOOT_CONTROL_3_Y = 27.0461;

    public static double INTAKE_FLOWER_2_X = 93.5;
    public static double INTAKE_FLOWER_2_Y = 18;
    public static double INTAKE_FLOWER_2_H = 268.6;

    public static double INTAKE_FLOWER_2_CONTROL_1_X = 81.3577;
    public static double INTAKE_FLOWER_2_CONTROL_1_Y = 29.1229;

    public static double INTAKE_FLOWER_2_CONTROL_2_X = 95.3322;
    public static double INTAKE_FLOWER_2_CONTROL_2_Y = 29.6203;

    public static double JOG_FLOWER_2_X = 93.3;
    public static double JOG_FLOWER_2_Y = 13.5;
    public static double JOG_FLOWER_2_H = 268.6;

    public static double DRIVE_TO_SHOOT_2_X = 81.2445;
    public static double DRIVE_TO_SHOOT_2_Y = 8.019;
    public static double DRIVE_TO_SHOOT_2_H = 89.2127;

    public static double DRIVE_TO_SHOOT_2_CONTROL_1_X = 97.2524;
    public static double DRIVE_TO_SHOOT_2_CONTROL_1_Y = 31.366;

    public static double DRIVE_TO_SHOOT_2_CONTROL_2_X = 81.5335;
    public static double DRIVE_TO_SHOOT_2_CONTROL_2_Y = 29.0514;

    public static double DRIVE_TO_INTAKE_X = 131.5723;
    public static double DRIVE_TO_INTAKE_Y = 122.5172;
    public static double DRIVE_TO_INTAKE_H = 58.3834;

    public static double DRIVE_TO_INTAKE_CONTROL_1_X = 81.8926;
    public static double DRIVE_TO_INTAKE_CONTROL_1_Y = 28.3718;

    public static double DRIVE_TO_INTAKE_CONTROL_2_X = 119.7338;
    public static double DRIVE_TO_INTAKE_CONTROL_2_Y = 10.8298;

    public static double DRIVE_TO_INTAKE_CONTROL_3_X = 103.1019;
    public static double DRIVE_TO_INTAKE_CONTROL_3_Y = 68.749;

    public static double DRIVE_TO_INTAKE_CONTROL_4_X = 114.7722;
    public static double DRIVE_TO_INTAKE_CONTROL_4_Y = 95.2268;

    public static double INTAKE_SLOWDOWN_JOG_START_X = 131.5723;
    public static double INTAKE_SLOWDOWN_JOG_START_Y = 122.5172;
    public static double INTAKE_SLOWDOWN_JOG_START_H = 90;

    public static double INTAKE_SLOWDOWN_JOG_X = 135.3;
    public static double INTAKE_SLOWDOWN_JOG_Y = 129.6;
    public static double INTAKE_SLOWDOWN_JOG_H = 90;

    public static double DRIVE_TO_SHOOT_3_OPTIONAL_X = 81.6539;
    public static double DRIVE_TO_SHOOT_3_OPTIONAL_Y = 7.6959;
    public static double DRIVE_TO_SHOOT_3_OPTIONAL_H = 91.0777;

    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_1_X = 103.3181;
    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_1_Y = 68.7111;

    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_2_X = 118.4244;
    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_2_Y = 27.5724;

    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_3_X = 81.4069;
    public static double DRIVE_TO_SHOOT_3_OPTIONAL_CONTROL_3_Y = 20.8283;

    // Back-and-forth jog at the end of the auto: it alternates between the INTAKE_SLOWDOWN_JOG point
    // and a point this many inches LOWER in Y (same X and heading).
    public static double INTAKE_SLOWDOWN_JOG_BACK_Y_OFFSET = 3.0;

    public static double SET_UP_PARTNER_PUSH_X = 130.6813;
    public static double SET_UP_PARTNER_PUSH_Y = 79.5901;
    public static double SET_UP_PARTNER_PUSH_H = 90;

    public static double SET_UP_PARTNER_PUSH_CONTROL_1_X = 91.7988;
    public static double SET_UP_PARTNER_PUSH_CONTROL_1_Y = 13.6564;

    public static double SET_UP_PARTNER_PUSH_CONTROL_2_X = 118.9314;
    public static double SET_UP_PARTNER_PUSH_CONTROL_2_Y = 48.4369;

    public static double SET_UP_PARTNER_PUSH_CONTROL_3_X = 104.4561;
    public static double SET_UP_PARTNER_PUSH_CONTROL_3_Y = 86.2139;

    public static double PARTNERPUSHSLOWDOWN_X = 128.5362;
    public static double PARTNERPUSHSLOWDOWN_Y = 46.4956;
    public static double PARTNERPUSHSLOWDOWN_H = 89;
}