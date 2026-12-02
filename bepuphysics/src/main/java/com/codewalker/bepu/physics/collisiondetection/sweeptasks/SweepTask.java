package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

/**
 * Finds the time of impact between two moving shapes of a given type pair. Port of bepu's {@code SweepTask}. Velocities
 * are treated as constant over the sweep; angular motion is integrated as a constant rotation about each body's center.
 * Hit normals point from B to A and hit locations are relative to A's position at time zero.
 */
public abstract class SweepTask {
    protected int shapeTypeIndexA, shapeTypeIndexB;

    /** Creates an independent task for another worker (tasks keep scratch in fields). */
    public abstract SweepTask createWorkerCopy();

    public int shapeTypeIndexA() {
        return shapeTypeIndexA;
    }

    public int shapeTypeIndexB() {
        return shapeTypeIndexB;
    }

    /** Sweep of two convex children with local poses within their bodies (A's shape type is this task's A type). */
    protected abstract boolean preorderedTypeSweep(
            IShape a, RigidPose localPoseA, Quaternion orientationA, BodyVelocity velocityA,
            IShape b, RigidPose localPoseB, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
            float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount, SweepResult result);

    /**
     * Sweeps two shapes positioned at local poses within their bodies (used for compound children). The task flips the
     * pair if A's type is the task's B type.
     *
     * @param offsetB offset from body A's position to body B's position at time zero
     */
    public boolean sweep(IShape a, RigidPose localPoseA, Quaternion orientationA, BodyVelocity velocityA,
                         IShape b, RigidPose localPoseB, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                         float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount, SweepResult result) {
        if (a.typeId() == shapeTypeIndexA) {
            return preorderedTypeSweep(a, localPoseA, orientationA, velocityA, b, localPoseB, offsetB, orientationB, velocityB,
                    maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, result);
        }
        boolean intersected = preorderedTypeSweep(b, localPoseB, orientationB, velocityB, a, localPoseA, new Vector3().negate(offsetB), orientationA, velocityA,
                maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, result);
        // Normals point from B to A by convention; keep that convention for the caller's order.
        result.hitNormal.negate();
        result.hitLocation.add(offsetB);
        return intersected;
    }

    /** Top level sweep with the pair already in this task's type order. */
    protected abstract boolean preorderedTypeSweep(
            IShape a, Quaternion orientationA, BodyVelocity velocityA,
            IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
            float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
            boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result);

    /**
     * Sweeps two shapes (each at its body's position) over [0, maximumT].
     *
     * @param minimumProgression   minimum step of the root finder; intersections shorter than this may be skipped
     * @param convergenceThreshold width of the impact interval [t0, t1] at which the search stops
     * @param maximumIterationCount maximum number of root finder iterations
     * @param filter               decides which child pairs of compounds and meshes are swept
     * @return true if the shapes come into contact within [0, maximumT]
     */
    public boolean sweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                         IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                         float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                         SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        // Like bepu, pairs of the same type are flipped too (B's type equals the task's A type).
        boolean flipRequired = b.typeId() == shapeTypeIndexA;
        if (flipRequired) {
            boolean hit = preorderedTypeSweep(b, orientationB, velocityB, a, new Vector3().negate(offsetB), orientationA, velocityA,
                    maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, true, filter, shapes, sweepTasks, result);
            result.hitNormal.negate();
            result.hitLocation.add(offsetB);
            return hit;
        }
        return preorderedTypeSweep(a, orientationA, velocityA, b, offsetB, orientationB, velocityB,
                maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, false, filter, shapes, sweepTasks, result);
    }
}
