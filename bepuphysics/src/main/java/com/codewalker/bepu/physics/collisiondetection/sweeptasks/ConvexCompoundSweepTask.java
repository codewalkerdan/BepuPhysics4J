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

/** Sweep of a convex against a Compound or BigCompound. Port of bepu's {@code ConvexCompoundSweepTask}; the earliest child hit wins. */
public final class ConvexCompoundSweepTask extends SweepTask {
    private final IntList overlaps = new IntList();
    private final Vector3 sweep = new Vector3(), min = new Vector3(), max = new Vector3();
    private final RigidPose childPose = new RigidPose();
    private final SweepResult candidate = new SweepResult();

    @Override
    public SweepTask createWorkerCopy() {
        return new ConvexCompoundSweepTask(shapeTypeIndexA, shapeTypeIndexB);
    }

    public ConvexCompoundSweepTask(int convexType, int compoundType) {
        shapeTypeIndexA = convexType;
        shapeTypeIndexB = compoundType;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                                          boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        IConvexShape convex = (IConvexShape) a;
        ICompoundShape compound = (ICompoundShape) b;
        result.t0 = Float.MAX_VALUE;
        result.t1 = Float.MAX_VALUE;
        result.hitLocation.setZero();
        result.hitNormal.setZero();
        SweepBounds.getLocalBoundingBoxForSweep(convex, orientationA, velocityA, offsetB, orientationB, velocityB, maximumT, sweep, min, max);
        overlaps.count = 0;
        compound.findLocalOverlaps(min, max, sweep, SweepBounds.OVERLAP_QUERY_T, shapes, overlaps);
        RigidPose identity = RigidPose.identity();
        for (int i = 0; i < overlaps.count; ++i) {
            int compoundChildIndex = overlaps.get(i);
            if (filter.allowTest(flipRequired ? compoundChildIndex : 0, flipRequired ? 0 : compoundChildIndex)) {
                CompoundChild child = compound.getChild(compoundChildIndex);
                IShape childShape = shapes.getShape(child.shapeIndex);
                SweepTask task = sweepTasks.getTask(shapeTypeIndexA, childShape.typeId());
                if (task != null && task.sweep(convex, identity, orientationA, velocityA,
                        childShape, SweepBounds.asPose(child, childPose), offsetB, orientationB, velocityB,
                        maximumT, minimumProgression, convergenceThreshold, maximumIterationCount, candidate)) {
                    if (candidate.t1 < result.t1)
                        result.set(candidate);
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
