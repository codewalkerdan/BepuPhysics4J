package com.codewalker.bepu.physics.collisiondetection.sweeptasks;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.ICompoundShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

/** Sweep of a Compound/BigCompound against a mesh. Port of bepu's {@code CompoundHomogeneousCompoundSweepTask}; the earliest hit wins. */
public final class CompoundHomogeneousCompoundSweepTask extends SweepTask {
    private final IntList overlaps = new IntList();
    private final Vector3 sweep = new Vector3(), min = new Vector3(), max = new Vector3();
    private final RigidPose childPoseA = new RigidPose(), childPoseB = new RigidPose();
    private final Triangle triangle = new Triangle();
    private final SweepResult candidate = new SweepResult();

    @Override
    public SweepTask createWorkerCopy() {
        return new CompoundHomogeneousCompoundSweepTask(shapeTypeIndexA);
    }

    public CompoundHomogeneousCompoundSweepTask(int compoundType) {
        shapeTypeIndexA = compoundType;
        shapeTypeIndexB = Mesh.ID;
    }

    @Override
    protected boolean preorderedTypeSweep(IShape a, Quaternion orientationA, BodyVelocity velocityA,
                                          IShape b, Vector3 offsetB, Quaternion orientationB, BodyVelocity velocityB,
                                          float maximumT, float minimumProgression, float convergenceThreshold, int maximumIterationCount,
                                          boolean flipRequired, SweepFilter filter, Shapes shapes, SweepTaskRegistry sweepTasks, SweepResult result) {
        ICompoundShape compoundA = (ICompoundShape) a;
        Mesh mesh = (Mesh) b;
        result.t0 = Float.MAX_VALUE;
        result.t1 = Float.MAX_VALUE;
        result.hitLocation.setZero();
        result.hitNormal.setZero();
        for (int i = 0; i < compoundA.childCount(); ++i) {
            CompoundChild childA = compoundA.getChild(i);
            IShape childShapeA = shapes.getShape(childA.shapeIndex);
            SweepBounds.asPose(childA, childPoseA);
            SweepBounds.getLocalBoundingBoxForSweep((IConvexShape) childShapeA, childPoseA, orientationA, velocityA, offsetB, orientationB, velocityB, maximumT,
                    sweep, min, max);
            overlaps.count = 0;
            mesh.findLocalOverlaps(min, max, sweep, SweepBounds.OVERLAP_QUERY_T, shapes, overlaps);
            for (int j = 0; j < overlaps.count; ++j) {
                int triangleIndex = overlaps.get(j);
                if (filter.allowTest(flipRequired ? triangleIndex : i, flipRequired ? i : triangleIndex)) {
                    mesh.getPosedLocalChild(triangleIndex, triangle, childPoseB.position);
                    childPoseB.orientation.set(0, 0, 0, 1);
                    SweepTask task = sweepTasks.getTask(childShapeA.typeId(), Triangle.ID);
                    if (task.sweep(childShapeA, childPoseA, orientationA, velocityA, triangle, childPoseB, offsetB, orientationB, velocityB,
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
        throw new UnsupportedOperationException("Compounds and meshes can never be nested; this should never be called.");
    }
}
