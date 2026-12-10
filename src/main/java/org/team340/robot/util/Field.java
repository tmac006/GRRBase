package org.team340.robot.util;

import org.team340.lib.math.FieldInfo;
import org.team340.lib.math.PAPFController.LateralObstacle;
import org.team340.lib.math.PAPFController.LongitudinalObstacle;
import org.team340.lib.math.PAPFController.Obstacle;

/**
 * Locations on the field. Season specific, so update it for each game.
 */
public final class Field {

    // TODO (after the 2027 kickoff): add the game's field elements.
    /** Obstacles for the P-APF. Only the field walls for now. Values match 340's 2026 robot. */
    public static final Obstacle[] OBSTACLES = {
        new LongitudinalObstacle(0.0, 2.0, 0.5),
        new LongitudinalObstacle(FieldInfo.length(), 2.0, 0.5),
        new LateralObstacle(0.0, 2.0, 0.5),
        new LateralObstacle(FieldInfo.width(), 2.0, 0.5)
    };

    private Field() {
        throw new UnsupportedOperationException("This is a utility class!");
    }
}
