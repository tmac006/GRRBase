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

    // Placed where the 2026 field has no obstacles. In the shop, only the 2 meter move matters.
    private static final ExtPose driveForwardStart = new ExtPose(1.0, 2.5, Rotation2d.kZero);
    private static final ExtPose driveForwardEnd = new ExtPose(3.0, 2.5, Rotation2d.kZero);

    // The drive path of 340's 2026 "Double Swipe Right" auto (first swipe, "Moderate" depth).
    private static final ExtPose trenchStart = new ExtPose(4.4, 0.63, Rotation2d.fromDegrees(90.0));
    // 340 keeps the robot square in the TRENCH until it's past x = 5 meters.
    private static final ExtPose trenchExit = new ExtPose(5.5, 0.7, Rotation2d.fromDegrees(90.0));
    private static final ExtPose sweepStart = new ExtPose(7.5, 0.9, Rotation2d.fromDegrees(75.0));
    private static final ExtPose sweepEnd = new ExtPose(7.5, 3.6, Rotation2d.fromDegrees(105.0));
    private static final ExtPose returnStart = new ExtPose(6.2, 3.7, Rotation2d.fromDegrees(170.0));
    private static final ExtPose returnEnd = new ExtPose(6.2, 2.7, Rotation2d.fromDegrees(-90.0));
    private static final ExtPose preShoot = new ExtPose(3.0, 2.5, Rotation2d.fromDegrees(-90.0));
    private static final ExtPose shootPose = new ExtPose(3.0, 2.5, Rotation2d.fromDegrees(-129.0));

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
        chooser.add("Trench and Bump", trenchAndBump());
    }

    /**
     * Drives 2 meters forward from a known start pose, then stops.
     */
    private Command driveForward() {
        return sequence(swerve.resetPose(driveForwardStart), apfDefaults(driveForwardEnd), swerve.stop(false));
    }

    /**
     * Drives through the right TRENCH into the NEUTRAL ZONE, sweeps toward the middle of the field,
     * then comes back over the BUMP to a shooting spot. The drive path of 340's 2026 "Double Swipe
     * Right" auto, without the intake and shooter. Made to watch in sim, as it covers about 12 meters
     * at up to 4.5 m/s.
     */
    private Command trenchAndBump() {
        return sequence(
            swerve.resetPose(trenchStart),
            // Through the TRENCH to the NEUTRAL ZONE FUEL
            swerve.apfDrive(trenchExit, velocity, () -> 30.0, () -> 0.5, () -> 1e5),
            swerve.apfDrive(sweepStart, velocity, () -> 30.0, () -> 0.5, () -> 1e5),
            // Sweep along the FUEL. 340 intakes here.
            swerve.apfDrive(sweepEnd, () -> 2.8, () -> 16.0, () -> 0.4, () -> 1e5).withTimeout(3.75),
            // Turn back toward our ALLIANCE ZONE
            swerve.apfDrive(returnStart, velocity, () -> 20.0, () -> 0.25, () -> 1e5).withTimeout(4.0),
            swerve.apfDrive(returnEnd, velocity, () -> 16.0, () -> 0.4, () -> 1e5).withTimeout(5.0),
            // Over the BUMP at 340's bump speed, then turn to shoot
            swerve.apfDrive(preShoot, () -> 2.6, deceleration, () -> 0.75, () -> 1e5),
            apfDefaults(shootPose),
            swerve.stop(false)
        );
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
