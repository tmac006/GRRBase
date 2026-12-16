package org.team340.robot.util;

import edu.wpi.first.epilogue.Logged;
import edu.wpi.first.epilogue.NotLogged;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import java.util.ArrayList;
import java.util.List;
import org.team340.lib.math.geometry.VisionMeasurement;

/**
 * Reads the robot's pose from a Meta Quest headset running QuestNav. Owned by the
 * swerve subsystem, which calls {@link #getUnreadMeasurements()} once per loop.
 * Follows the official guide: https://questnav.gg/docs/getting-started/robot-code
 */
@Logged
public final class Quest {

    // TODO (before using the Quest for odometry): measure the headset's mount on the robot.
    /** Transform from the robot's center to the headset, in meters and radians. */
    private static final Transform3d ROBOT_TO_QUEST = Transform3d.kZero;

    /** Trust in the headset's pose: X and Y in meters, heading in radians. Values from the official guide. */
    private static final Matrix<N3, N1> STD_DEVS = VecBuilder.fill(0.02, 0.02, Math.toRadians(5.0));

    private final QuestNav questNav = new QuestNav();

    // The robot's pose from the newest tracked frame. Logged to compare against odometry.
    private Pose2d robotPose = Pose2d.kZero;
    private boolean waitingForReset = false;
    // Until the headset is told where the robot is, its poses are in its own frame, not the field's.
    private boolean poseSet = false;

    /**
     * Create the Quest reader.
     */
    public Quest() {
        // The headset replies after it applies a pose reset. Command failures
        // are already reported to the Driver Station by the QuestNav library.
        questNav.onCommandSuccess(response -> {
            waitingForReset = false;
            poseSet = true;
        });
        questNav.onCommandFailure(response -> waitingForReset = false);
    }

    /**
     * Returns {@code true} if the headset is connected but hasn't been told the robot's pose yet.
     */
    public boolean needsRobotPose() {
        return questNav.isConnected() && !poseSet && !waitingForReset;
    }

    /**
     * Returns {@code true} if the headset is sending data.
     */
    public boolean isConnected() {
        return questNav.isConnected();
    }

    /**
     * Returns {@code true} if the headset is connected and tracking its position.
     */
    public boolean isTracking() {
        // isTracking() alone keeps its last value after the headset disconnects.
        return questNav.isConnected() && questNav.isTracking();
    }

    /**
     * Reads every new frame from the headset. Must be called once per loop, as it
     * also processes the headset's replies to pose resets.
     * @return Measurements of the robot's center, in blue origin relative field coordinates.
     *         Empty when the headset isn't connected, isn't tracking, or hasn't been told the robot's pose.
     */
    @NotLogged
    public VisionMeasurement[] getUnreadMeasurements() {
        // Decided before reading replies: frames that arrive with the reply to a reset may predate it.
        boolean usable = poseSet && !waitingForReset;
        questNav.commandPeriodic();

        // A headset that disconnects may have restarted and lost the pose it was given.
        if (!questNav.isConnected()) poseSet = false;

        List<VisionMeasurement> measurements = new ArrayList<>();
        for (PoseFrame frame : questNav.getAllUnreadPoseFrames()) {
            if (!frame.isTracking()) continue;

            robotPose = frame.questPose3d().transformBy(ROBOT_TO_QUEST.inverse()).toPose2d();
            if (usable) measurements.add(new VisionMeasurement(robotPose, frame.dataTimestamp(), STD_DEVS));
        }

        return measurements.toArray(VisionMeasurement[]::new);
    }

    /**
     * Tells the headset where the robot is, so the headset's pose matches the field.
     * Does nothing if the headset isn't connected, so a reset can't be applied late.
     * @param robotPose The robot's pose, in blue origin relative field coordinates.
     */
    public void setRobotPose(Pose2d robotPose) {
        if (!questNav.isConnected()) return;

        questNav.setPose(new Pose3d(robotPose).transformBy(ROBOT_TO_QUEST));
        waitingForReset = true;
    }
}
