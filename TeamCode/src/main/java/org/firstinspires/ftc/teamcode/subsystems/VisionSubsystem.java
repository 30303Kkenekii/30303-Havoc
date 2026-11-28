package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.configurables.VisionConfig;
import org.firstinspires.ftc.teamcode.opmodes.Alliance.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Limelight on a pivot.
 *
 *  - Pivot UP   (not intaking, and while shooting): AprilTag pipeline for the alliance (Red 1, Blue 3).
 *  - Pivot DOWN (intaking): ball pipeline (0). Ball detection is NOT built yet, so this just points
 *    the camera down and switches the pipeline.
 *
 * Tag detections are only reported while the pivot is up, the tag pipeline is active, and the camera
 * has settled after the last move/switch, so Auto can trust hasTag()/getTags() without extra checks.
 *
 * Call update() every loop. Call stop() when the OpMode ends.
 */
public class VisionSubsystem {

    /** One AprilTag the Limelight currently sees. Angles are degrees from the crosshair. */
    public static final class Tag {
        public final int id;
        public final double txDeg;  // + = tag is to the right of the camera center
        public final double tyDeg;  // + = tag is above the camera center

        Tag(int id, double txDeg, double tyDeg) {
            this.id = id;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
        }
    }

    private final Limelight3A limelight;
    private final Servo pivot;
    private final Alliance alliance;

    private boolean pivotDown = false;
    private int activePipeline = -1;

    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime sinceTagTimer = new ElapsedTime();
    private boolean everSawTag = false;

    private List<Tag> tags = Collections.emptyList();
    private Pose3D botpose = null;

    /** Moves the pivot UP, selects the alliance's tag pipeline, and starts polling the Limelight. */
    public VisionSubsystem(HardwareMap hwMap, Alliance alliance) {
        this.alliance = alliance;
        limelight = hwMap.get(Limelight3A.class, "limelight");
        pivot = hwMap.get(Servo.class, "limelightPivot");

        pivot.setPosition(VisionConfig.PIVOT_UP);
        selectPipeline(pipelineFor(false));
        limelight.start();
        settleTimer.reset();
    }

    // ==========================================
    // PIVOT / PIPELINE
    // ==========================================

    /** true = point down (intaking), false = point up (tag detection). */
    public void setPivotDown(boolean down) {
        if (down == pivotDown) return;
        pivotDown = down;
        pivot.setPosition(down ? VisionConfig.PIVOT_DOWN : VisionConfig.PIVOT_UP);
        settleTimer.reset();
        selectPipeline(pipelineFor(down));
    }

    public boolean isPivotDown() { return pivotDown; }
    public int getPipeline() { return activePipeline; }

    private int pipelineFor(boolean down) {
        if (down) {
            if (VisionConfig.USE_BALL_PIPELINE_WHEN_DOWN) return VisionConfig.BALL_PIPELINE;
            return alliance == Alliance.RED ? VisionConfig.RED_DOWN_PIPELINE : VisionConfig.BLUE_DOWN_PIPELINE;
        }
        return alliance == Alliance.RED ? VisionConfig.RED_UP_PIPELINE : VisionConfig.BLUE_UP_PIPELINE;
    }

    private void selectPipeline(int pipeline) {
        if (pipeline == activePipeline) return;
        limelight.pipelineSwitch(pipeline);
        activePipeline = pipeline;
        settleTimer.reset();
    }

    // ==========================================
    // DETECTION
    // ==========================================

    /** Reads the latest Limelight frame. Call once per loop. */
    public void update() {
        // Keep servo position / pipeline in sync with live Dashboard edits
        pivot.setPosition(pivotDown ? VisionConfig.PIVOT_DOWN : VisionConfig.PIVOT_UP);
        selectPipeline(pipelineFor(pivotDown));

        tags = Collections.emptyList();
        botpose = null;

        // Only trust tag data when pointing up, on a tag pipeline, and settled
        if (pivotDown && VisionConfig.USE_BALL_PIPELINE_WHEN_DOWN) return;
        if (settleTimer.seconds() < VisionConfig.PIVOT_SETTLE_SEC) return;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) return;

        List<Tag> found = new ArrayList<>();
        for (LLResultTypes.FiducialResult fr : fiducials) {
            found.add(new Tag(fr.getFiducialId(), fr.getTargetXDegrees(), fr.getTargetYDegrees()));
        }
        tags = found;
        botpose = result.getBotpose();

        sinceTagTimer.reset();
        everSawTag = true;
    }

    /** True if at least one AprilTag is currently visible (and trustworthy). */
    public boolean hasTag() { return !tags.isEmpty(); }

    /** Every tag currently visible. Empty list if none. */
    public List<Tag> getTags() { return tags; }

    public boolean seesTag(int id) { return getTag(id) != null; }

    /** The tag with this ID, or null if it isn't visible. */
    public Tag getTag(int id) {
        for (Tag t : tags) {
            if (t.id == id) return t;
        }
        return null;
    }

    /** The visible tag closest to the camera's center (smallest |tx|), or null if none. */
    public Tag getBestTag() {
        Tag best = null;
        for (Tag t : tags) {
            if (best == null || Math.abs(t.txDeg) < Math.abs(best.txDeg)) best = t;
        }
        return best;
    }

    /**
     * Limelight's field-space robot pose from the tags (meters, FTC field frame), or null if none.
     * Needs the BIOBUZZ field map loaded on the Limelight.
     */
    public Pose3D getBotpose() { return botpose; }

    /** Seconds since a tag was last seen (huge if never). */
    public double getSecondsSinceTag() {
        return everSawTag ? sinceTagTimer.seconds() : Double.MAX_VALUE;
    }

    public void stop() {
        limelight.stop();
    }
}