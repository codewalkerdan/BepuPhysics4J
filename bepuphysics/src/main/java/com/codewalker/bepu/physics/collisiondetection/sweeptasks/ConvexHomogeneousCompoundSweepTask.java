package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/**
 * Sweep of a convex against a mesh. Port of bepu's {@code ConvexHomogeneousCompoundSweepTask}; the earliest triangle hit
 * wins. Deviation: bepu passes the triangle index to the filter in the wrong slot (child A when unflipped); the port passes
 * it as the mesh's child index, as the other compound sweep tasks do.
 */
public final class ConvexHomogeneousCompoundSweepTask extends SweepTask {
    private final IntList overlaps = new IntList();
    private final Vector3 sweep = new Vector3(), min = new Vector3(), max = new Vector3();
    private final Triangle triangle = new Triangle();
    private final RigidPose childPose = new RigidPose();
    private final SweepResult candidate = new SweepResult();

    @Override
    public SweepTask createWorkerCopy() {
        return new ConvexHomogeneousCompoundSweepTask(shapeTypeIndexA);
    }

    public ConvexHomogeneousCompoundSweepTask(int convexType) {
        shapeTypeIndexA = convexType;
        shapeTypeIndexB = Mesh.ID;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                                          boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        Mesh mesh = (Mesh) b;
        result.t0 = Float.MAX_VALUE;
        result.t1 = Float.MAX_VALUE;
        result.hitLocation.setZero();
        result.hitNormal.setZero();
        SweepTask task = sweepTasks.getTask(shapeTypeIndexA, Triangle.ID);
        if (task != null) {
            SweepBounds.getLocalBoundingBoxForSweep((IConvexShape) a, orientationA, velocityA, offsetB, orientationB, velocityB, maximumT, sweep, min, max);
            overlaps.count = 0;
            mesh.findLocalOverlaps(min, max, sweep, SweepBounds.OVERLAP_QUERY_T, shapes, overlaps);
            RigidPose identity = RigidPose.identity();
            for (int i = 0; i < overlaps.count; ++i) {
                int childIndex = overlaps.get(i);
                if (filter.allowTest(flipRequired ? childIndex : 0, flipRequired ? 0 : childIndex)) {
                    mesh.getPosedLocalChild(childIndex, triangle, childPose.position);
                    childPose.orientation.set(0, 0, 0, 1);
                    if (task.sweep(a, identity, orientationA, velocityA, triangle, childPose, offsetB, orientationB, velocityB,
                            maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, candidate)) {
                        if (candidate.t1 < result.t1)
                            result.set(candidate);
                    }
                }
            }
        }
        return result.t1 < Float.MAX_VALUE;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, RigidPose localPoseA, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, RigidPose localPoseB, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount, SweepResult result) {
        throw new UnsupportedOperationException("Compounds can never be nested; this should never be called.");
    }
}
