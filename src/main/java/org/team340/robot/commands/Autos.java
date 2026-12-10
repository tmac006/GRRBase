package org.team340.robot.commands;

import static edu.wpi.first.wpilibj2.command.Commands.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.Supplier;
import org.team340.lib.math.geometry.ExtPose;
import org.team340.lib.tunable.TunableTable;
import org.team340.lib.tunable.Tunables;
import org.team340.lib.tunable.Tunables.TunableDouble;
import org.team340.lib.util.command.AutoChooser;
import org.team340.robot.Robot;
import org.team340.robot.subsystems.Swerve;

/**
 * The Autos class declares autonomous modes, and adds them
 * to the dashboard to be selected by the drive team.
 */
@SuppressWarnings("unused")
public final class Autos {

    // Default P-APF settings. Values match 340's 2026 robot.
    private static final TunableTable tunables = Tunables.getNested("autos");
    private static final TunableDouble velocity = tunables.value("velocity", 4.5);
    private static final TunableDouble deceleration = tunables.value("deceleration", 4.5);
    private static final TunableDouble endTolerance = tunables.value("endTolerance", 0.06);
    private static final TunableDouble endAngTolerance = tunables.value("endAngTolerance", Math.toRadians(6.0));

    // The start is arbitrary for now. In the shop, only the 2 meter move matters.
    private static final ExtPose driveForwardStart = new ExtPose(2.0, 4.0, Rotation2d.kZero);
    private static final ExtPose driveForwardEnd = new ExtPose(4.0, 4.0, Rotation2d.kZero);

    private final Swerve swerve;
    private final Routines routines;

    private final AutoChooser chooser;

    public Autos(Robot robot) {
        swerve = robot.swerve;
        routines = robot.routines;

        // Create the auto chooser
        chooser = new AutoChooser();

        // Add autonomous modes to the dashboard
        chooser.add("Drive Forward", driveForward());
    }

    /**
     * Drives 2 meters forward from a known start pose, then stops.
     */
    private Command driveForward() {
        return sequence(swerve.resetPose(driveForwardStart), apfDefaults(driveForwardEnd), swerve.stop(false));
    }

    /**
     * Drives to a goal using the default settings, stopping at the goal. For a waypoint the robot should
     * drive through without stopping, call {@code swerve.apfDrive()} with a high deceleration (13 to 16 m/s/s),
     * a loose end tolerance (0.4 m), and an angle tolerance of {@code 1e5}, like 340's 2026 autos.
     * @param goal A supplier that returns the target blue-origin relative pose.
     */
    private Command apfDefaults(Supplier<Pose2d> goal) {
        return swerve.apfDrive(goal, velocity, deceleration, endTolerance, endAngTolerance);
    }
}
