package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.ICompoundShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/** Sweep of two Compounds/BigCompounds. Port of bepu's {@code CompoundPairSweepTask} (with its overlap finder); the earliest child pair hit wins. */
public final class CompoundPairSweepTask extends SweepTask {
    private final IntList overlaps = new IntList();
    private final Vector3 sweep = new Vector3(), min = new Vector3(), max = new Vector3();
    private final RigidPose childPoseA = new RigidPose(), childPoseB = new RigidPose();
    private final SweepResult candidate = new SweepResult();

    @Override
    public SweepTask createWorkerCopy() {
        return new CompoundPairSweepTask(shapeTypeIndexA, shapeTypeIndexB);
    }

    public CompoundPairSweepTask(int compoundTypeA, int compoundTypeB) {
        shapeTypeIndexA = compoundTypeA;
        shapeTypeIndexB = compoundTypeB;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                                          boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        ICompoundShape compoundA = (ICompoundShape) a, compoundB = (ICompoundShape) b;
        result.t0 = Float.MAX_VALUE;
        result.t1 = Float.MAX_VALUE;
        result.hitLocation.setZero();
        result.hitNormal.setZero();
        // Bepu finds the overlaps of every child of A first, then sweeps; interleaving gives the same results.
        for (int i = 0; i < compoundA.childCount(); ++i) {
            CompoundChild childA = compoundA.getChild(i);
            IShape childShapeA = shapes.getShape(childA.shapeIndex);
            SweepBounds.asPose(childA, childPoseA);
            SweepBounds.getLocalBoundingBoxForSweep((IConvexShape) childShapeA, childPoseA, orientationA, velocityA, offsetB, orientationB, velocityB, maximumT,
                    sweep, min, max);
            overlaps.count = 0;
            compoundB.findLocalOverlaps(min, max, sweep, SweepBounds.OVERLAP_QUERY_T, shapes, overlaps);
            for (int j = 0; j < overlaps.count; ++j) {
                int childIndexB = overlaps.get(j);
                CompoundChild childB = compoundB.getChild(childIndexB);
                IShape childShapeB = shapes.getShape(childB.shapeIndex);
                if (filter.allowTest(flipRequired ? childIndexB : i, flipRequired ? i : childIndexB)) {
                    SweepTask task = sweepTasks.getTask(childShapeA.typeId(), childShapeB.typeId());
                    if (task != null && task.sweep(childShapeA, childPoseA, orientationA, velocityA,
                            childShapeB, SweepBounds.asPose(childB, childPoseB), offsetB, orientationB, velocityB,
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
        throw new UnsupportedOperationException("Compounds cannot be nested; this should never be called.");
    }
}
