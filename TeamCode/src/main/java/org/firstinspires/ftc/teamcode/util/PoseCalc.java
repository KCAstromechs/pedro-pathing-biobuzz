package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public class PoseCalc {
    private final Pose shootingPos = new Pose(57.75, 90.25); // I'm 95% sure I got these poses correct
    private final Pose audiencePos = new Pose(57.75, 53.75);
    private Pose targetPos;
    private double distanceToTarget;

    public void update(Pose currentPos) {

        // Determine active target (doesn't check between 71 and 73 to avoid rapid position change/fluctuation near mid-field)
        if (currentPos.y() > 73.0) {
            targetPos = shootingPos;
        } else if (currentPos.y() < 71.0){
            targetPos = audiencePos;
        }

        // Calc distance to active target
        distanceToTarget = Math.hypot(
            currentPos.x() - targetPos.x(),
            currentPos.y() - targetPos.y()
        );
    }

    /**
     * @return distance to target in inches
     */
    public double getDistanceToTarget() {
        return distanceToTarget;
    }

    public Pose getTargetPos() {
        return targetPos;
    }
}