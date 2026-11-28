package org.firstinspires.ftc.teamcode.configurables;

import com.acmerobotics.dashboard.config.Config;

@Config
public class VisionConfig {

    // --- Limelight Pivot Servo Positions ---
    // PLACEHOLDERS: set these on the robot (carefully!) before running anything with vision enabled.
    public static double PIVOT_UP = 0.50;    // Tag-detection pose (not intaking, and while shooting)
    public static double PIVOT_DOWN = 0.20;  // Ball-detection pose (while intaking)

    // After the pivot moves or the pipeline switches, ignore detections for this long
    // (the camera is still moving / the old pipeline's last frame may still be coming in).
    public static double PIVOT_SETTLE_SEC = 0.35;

    // --- Limelight Pipelines ---
    // 1/2 = Red (up, down), 3/4 = Blue (up, down), 0 = balls.
    public static int BALL_PIPELINE = 0;
    public static int RED_UP_PIPELINE = 1;
    public static int RED_DOWN_PIPELINE = 2;
    public static int BLUE_UP_PIPELINE = 3;
    public static int BLUE_DOWN_PIPELINE = 4;

    // While the pivot is DOWN (intaking): true = BALL_PIPELINE (ball detection, not built yet),
    // false = the alliance's DOWN tag pipeline (2 for Red, 4 for Blue).
    public static boolean USE_BALL_PIPELINE_WHEN_DOWN = true;
}