package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.PoseIntegration;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IBoundsQueryableCompound;
import com.codewalker.bepu.physics.collidables.ICompoundShape;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import com.codewalker.bepu.utilities.collections.IntList;

import java.util.ArrayList;

/**
 * Collision testing for pairs involving compounds and meshes. Replaces bepu's compound collision tasks
 * (ConvexCompoundCollisionTask, CompoundPairCollisionTask), their overlap finders (ConvexCompoundOverlapFinder,
 * CompoundPairOverlapFinder, MeshPairOverlapFinder) and continuations (NonconvexReduction, MeshReduction,
 * CompoundMeshReduction), executed immediately instead of through the CollisionBatcher:
 * <ol>
 * <li>The pair is put in bepu's task order (lower shape type first, so convex before Compound before BigCompound before Mesh).</li>
 * <li>Each child of the task's A (or A itself if convex) is bounded in B's local space, expanded by the relative motion
 * over the frame (bepu's BoundingBoxHelpers.ExpandLocalBoundingBoxes), and B's overlapping children are found.</li>
 * <li>Every overlapping child pair is tested with the convex testers in the pair's original order and passed through
 * the child callbacks.</li>
 * <li>Mesh children get boundary smoothing ({@link MeshReduction}), once per child of A, and the child manifolds are
 * combined by {@link NonconvexReduction}.</li>
 * </ol>
 * Deviations: triangles of untested child pairs (rejected by the child callback) are still loaded for the mesh
 * reduction (bepu leaves them uninitialized), and the bounds expansion for B's rotation passes its arguments in the
 * intended order (bepu's ExpandLocalBoundingBoxes swaps dt and the radii, which clamps the expansion to dt).
 */
public final class CompoundCollisions {
    /** Child pair callbacks (the narrow phase forwards them to {@link INarrowPhaseCallbacks}). Child indices are in the pair's original order. */
    public interface ChildCallbacks {
        /** Whether to test the child pair at all. Port of ICollisionCallbacks.AllowCollisionTesting. */
        boolean allowChild(int childIndexA, int childIndexB);

        /** Lets the callback modify the child manifold; returning false discards its contacts. Port of OnChildPairCompleted. */
        boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold manifold);
    }

    public static final ChildCallbacks ALLOW_ALL = new ChildCallbacks() {
        @Override
        public boolean allowChild(int childIndexA, int childIndexB) {
            return true;
        }

        @Override
        public boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold manifold) {
            return true;
        }
    };

    /**
     * Test hook: reorders the overlaps found for one child of the task's A (0 for a convex A). Bepu visits tree
     * overlaps in an order that depends on its binned tree builder, and the mesh reduction depends on that order, so
     * the reference comparison replays bepu's order. Null in normal use.
     */
    interface OverlapOrder {
        void reorder(int taskChildIndexA, IntList overlaps);
    }

    OverlapOrder overlapOrder;

    /** Bepu packs child indices into 20 bits; pairs with more child overlaps than this are truncated. */
    static final int EXCLUSIVE_MAXIMUM_CHILD_INDEX = 1 << 20;

    private final CollisionTaskRegistry registry;
    private final Shapes shapes;
    private final NonconvexReduction reduction = new NonconvexReduction();
    private final ConvexContactManifold convexResult = new ConvexContactManifold();
    private final NonconvexContactManifold nonconvexResult = new NonconvexContactManifold();
    /** Triangle of each reduction child when B (in task order) is a mesh, indexed like the reduction's children. */
    private final ArrayList<Triangle> childTriangles = new ArrayList<>();
    private Triangle[] triangleArray = new Triangle[0];
    private final Triangle childTriangleA = new Triangle();
    private final IntList overlaps = new IntList(16);

    // Scratch.
    private final Vector3 taskOffsetB = new Vector3(), taskRelativeLinearVelocityA = new Vector3();
    private final Quaternion taskOrientationA = new Quaternion(), taskOrientationB = new Quaternion();
    private final Quaternion inverseOrientationB = new Quaternion(), localOrientationA = new Quaternion(), localChildOrientationA = new Quaternion();
    private final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), localPositionA = new Vector3(), localRelativeLinearVelocityA = new Vector3();
    private final Vector3 min = new Vector3(), max = new Vector3();
    private final Vector3 childPositionA = new Vector3(), childPositionB = new Vector3(), childOffset = new Vector3();
    private final Quaternion childOrientationA = new Quaternion(), childOrientationB = new Quaternion();
    private final Matrix3x3 meshOrientation = new Matrix3x3();

    public CompoundCollisions(CollisionTaskRegistry registry, Shapes shapes) {
        this.registry = registry;
        this.shapes = shapes;
    }

    /** True if the pair needs this class rather than a convex tester. */
    public static boolean involvesCompound(IShape a, IShape b) {
        return a instanceof IBoundsQueryableCompound || b instanceof IBoundsQueryableCompound;
    }

    /**
     * Tests a pair where at least one shape is a compound or mesh. The returned manifold (a {@link ConvexContactManifold}
     * when a single child pair has contacts, a {@link NonconvexContactManifold} otherwise) is owned by this object and
     * valid until the next call.
     *
     * @param relativeLinearVelocityA linear velocity of A minus that of B
     * @param maximumExpansion        cap on the bounds expansion from motion (the speculative margin, unless continuous)
     */
    public IContactManifold test(IShape a, IShape b, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB,
                                 Vector3 relativeLinearVelocityA, Vector3 angularVelocityA, Vector3 angularVelocityB, float dt, float maximumExpansion,
                                 ChildCallbacks callbacks) {
        // Bepu's registry runs the task with the lower shape type as A, flipping the pair if needed.
        boolean flip = a.typeId() > b.typeId();
        IShape taskA = flip ? b : a, taskB = flip ? a : b;
        if (flip) {
            taskOffsetB.set(offsetB).negate();
            taskOrientationA.set(orientationB);
            taskOrientationB.set(orientationA);
            taskRelativeLinearVelocityA.set(relativeLinearVelocityA).negate();
        } else {
            taskOffsetB.set(offsetB);
            taskOrientationA.set(orientationA);
            taskOrientationB.set(orientationB);
            taskRelativeLinearVelocityA.set(relativeLinearVelocityA);
        }
        Vector3 taskAngularVelocityA = flip ? angularVelocityB : angularVelocityA;
        Vector3 taskAngularVelocityB = flip ? angularVelocityA : angularVelocityB;
        IBoundsQueryableCompound compoundB = (IBoundsQueryableCompound) taskB;
        Mesh meshB = taskB instanceof Mesh m ? m : null;
        // The mesh is collidable B of the child manifolds when the pair wasn't flipped.
        boolean requiresFlip = !flip;
        if (meshB != null)
            Matrix3x3.createFromQuaternion(taskOrientationB, meshOrientation);

        Quaternion.conjugate(taskOrientationB, inverseOrientationB);
        Quaternion.concatenate(taskOrientationA, inverseOrientationB, localOrientationA);
        Quaternion.transform(taskOffsetB, inverseOrientationB, localOffsetB);
        Quaternion.transform(taskRelativeLinearVelocityA, inverseOrientationB, localRelativeLinearVelocityA);

        reduction.reset();
        childTriangles.clear();
        if (taskA instanceof IConvexShape convexA) {
            // Port of ConvexCompoundOverlapFinder + ConvexCompoundCollisionTask.
            convexA.computeBounds(localOrientationA, min, max);
            localPositionA.set(localOffsetB).negate();
            expandLocalBoundingBoxes(min, max, 0, localPositionA, localRelativeLinearVelocityA, taskAngularVelocityA, taskAngularVelocityB, dt,
                    convexA.maximumRadius(), convexA.maximumAngularExpansion(), maximumExpansion);
            overlaps.clear();
            compoundB.findLocalOverlaps(min, max, shapes, overlaps);
            if (overlapOrder != null)
                overlapOrder.reorder(0, overlaps);
            int overlapCount = Math.min(overlaps.count, EXCLUSIVE_MAXIMUM_CHILD_INDEX - 1);
            childPositionA.setZero();
            for (int j = 0; j < overlapCount; ++j)
                testChildPair(convexA, 0, childPositionA, taskOrientationA, compoundB, overlaps.get(j), flip, speculativeMargin, callbacks);
            if (meshB != null && reduction.childCount() > 0)
                MeshReduction.reduceManifolds(triangles(), reduction, 0, reduction.childCount(), requiresFlip, min, max, meshOrientation, meshB);
        } else {
            // Port of CompoundPairOverlapFinder/MeshPairOverlapFinder + CompoundPairCollisionTask: one query per child of A.
            IBoundsQueryableCompound compoundA = (IBoundsQueryableCompound) taskA;
            Mesh meshA = taskA instanceof Mesh m ? m : null;
            Vector3 childMin = new Vector3(), childMax = new Vector3();
            int totalChildCount = 0;
            for (int i = 0; i < compoundA.childCount() && totalChildCount < EXCLUSIVE_MAXIMUM_CHILD_INDEX; ++i) {
                IConvexShape childShapeA;
                float radiusA;
                if (meshA != null) {
                    childShapeA = meshA.getLocalChild(i, childTriangleA);
                    childPositionA.setZero();
                    childOrientationA.set(taskOrientationA);
                    childShapeA.computeBounds(localOrientationA, childMin, childMax);
                    localPositionA.set(localOffsetB).negate();
                    // (Bepu's MeshPairOverlapFinder uses the distance between the meshes as A's lever arm.)
                    radiusA = localPositionA.length();
                } else {
                    CompoundChild child = ((ICompoundShape) compoundA).getChild(i);
                    childShapeA = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
                    CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, taskOrientationA, childPositionA, childOrientationA);
                    Quaternion.concatenate(child.localOrientation, localOrientationA, localChildOrientationA);
                    Quaternion.transform(child.localPosition, localOrientationA, localOffsetA);
                    childShapeA.computeBounds(localChildOrientationA, childMin, childMax);
                    localPositionA.sub(localOffsetA, localOffsetB);
                    radiusA = localOffsetA.length();
                }
                expandLocalBoundingBoxes(childMin, childMax, radiusA, localPositionA, localRelativeLinearVelocityA, taskAngularVelocityA, taskAngularVelocityB, dt,
                        childShapeA.maximumRadius(), childShapeA.maximumAngularExpansion(), maximumExpansion);
                overlaps.clear();
                compoundB.findLocalOverlaps(childMin, childMax, shapes, overlaps);
                if (overlapOrder != null)
                    overlapOrder.reorder(i, overlaps);
                if (overlaps.count == 0)
                    continue;
                int regionStart = reduction.childCount();
                int overlapCount = Math.min(overlaps.count, EXCLUSIVE_MAXIMUM_CHILD_INDEX - totalChildCount);
                for (int j = 0; j < overlapCount; ++j)
                    testChildPair(childShapeA, i, childPositionA, childOrientationA, compoundB, overlaps.get(j), flip, speculativeMargin, callbacks);
                totalChildCount += overlapCount;
                if (meshB != null)
                    MeshReduction.reduceManifolds(triangles(), reduction, regionStart, reduction.childCount() - regionStart, requiresFlip, childMin, childMax, meshOrientation, meshB);
            }
        }
        return reduction.flush(offsetB, convexResult, nonconvexResult);
    }

    private Triangle[] triangles() {
        if (triangleArray.length < childTriangles.size())
            triangleArray = new Triangle[Math.max(childTriangles.size(), triangleArray.length * 2)];
        for (int i = 0; i < childTriangles.size(); ++i)
            triangleArray[i] = childTriangles.get(i);
        return triangleArray;
    }

    private final ArrayList<Triangle> trianglePool = new ArrayList<>();

    private Triangle allocateTriangle() {
        int index = childTriangles.size();
        if (index == trianglePool.size())
            trianglePool.add(new Triangle());
        Triangle triangle = trianglePool.get(index);
        childTriangles.add(triangle);
        return triangle;
    }

    /**
     * Tests task child A (pose relative to the task's A) against child {@code childIndexB} of the task's B, recording the
     * result as a reduction child in the pair's original order.
     */
    private void testChildPair(IConvexShape shapeA, int childIndexA, Vector3 positionA, Quaternion orientationA,
                               IBoundsQueryableCompound compoundB, int childIndexB, boolean flip, float speculativeMargin, ChildCallbacks callbacks) {
        IConvexShape shapeB;
        if (compoundB instanceof Mesh mesh) {
            shapeB = mesh.getLocalChild(childIndexB, allocateTriangle());
            childPositionB.setZero();
            childOrientationB.set(taskOrientationB);
        } else {
            CompoundChild child = ((ICompoundShape) compoundB).getChild(childIndexB);
            shapeB = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
            CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, taskOrientationB, childPositionB, childOrientationB);
        }
        NonconvexReduction.Child result = reduction.allocate();
        int originalChildA = flip ? childIndexB : childIndexA;
        int originalChildB = flip ? childIndexA : childIndexB;
        result.childIndexA = originalChildA;
        result.childIndexB = originalChildB;
        if (flip) {
            result.offsetA.set(childPositionB);
            result.offsetB.set(positionA);
        } else {
            result.offsetA.set(positionA);
            result.offsetB.set(childPositionB);
        }
        if (!callbacks.allowChild(originalChildA, originalChildB))
            return;
        // Offset from task child A to task child B.
        childOffset.set(taskOffsetB).add(childPositionB).sub(positionA);
        boolean tested;
        if (flip) {
            childOffset.negate();
            tested = registry.test(shapeB, shapeA, speculativeMargin, childOffset, childOrientationB, orientationA, result.manifold);
        } else {
            tested = registry.test(shapeA, shapeB, speculativeMargin, childOffset, orientationA, childOrientationB, result.manifold);
        }
        if (!tested)
            result.manifold.count = 0;
        else if (!callbacks.configureChild(originalChildA, originalChildB, result.manifold))
            result.manifold.count = 0;
    }

    /**
     * Port of BoundingBoxHelpers.ExpandLocalBoundingBoxes (scalar): expands A's bounds (in B's local space, relative to
     * A's position) by the motion over dt and translates them to A's local position.
     */
    static void expandLocalBoundingBoxes(Vector3 min, Vector3 max, float radiusA, Vector3 localPositionA, Vector3 localRelativeLinearVelocityA,
                                         Vector3 angularVelocityA, Vector3 angularVelocityB, float dt,
                                         float maximumRadius, float maximumAngularExpansion, float maximumAllowedExpansion) {
        float angularExpansion = PoseIntegration.getAngularBoundsExpansion(angularVelocityA.length(), dt, maximumRadius + radiusA, maximumAngularExpansion + radiusA);
        float dx = localRelativeLinearVelocityA.x * dt, dy = localRelativeLinearVelocityA.y * dt, dz = localRelativeLinearVelocityA.z * dt;
        float minX = Math.min(0, dx) - angularExpansion, minY = Math.min(0, dy) - angularExpansion, minZ = Math.min(0, dz) - angularExpansion;
        float maxX = Math.max(0, dx) + angularExpansion, maxY = Math.max(0, dy) + angularExpansion, maxZ = Math.max(0, dz) + angularExpansion;
        float angularSpeedBSquared = angularVelocityB.lengthSquared();
        if (angularSpeedBSquared > 0) {
            // B's rotation sweeps A's local position (and A's extent) around B's center.
            float radiusB = localPositionA.length();
            float linearSpeed = localRelativeLinearVelocityA.length();
            float worstCaseRadius = linearSpeed * dt + radiusB;
            float angularExpansionB = PoseIntegration.getAngularBoundsExpansion((float) Math.sqrt(angularSpeedBSquared), dt,
                    maximumRadius + worstCaseRadius, maximumAngularExpansion + worstCaseRadius);
            minX -= angularExpansionB;
            minY -= angularExpansionB;
            minZ -= angularExpansionB;
            maxX += angularExpansionB;
            maxY += angularExpansionB;
            maxZ += angularExpansionB;
        }
        maxX = Math.min(maximumAllowedExpansion, maxX);
        maxY = Math.min(maximumAllowedExpansion, maxY);
        maxZ = Math.min(maximumAllowedExpansion, maxZ);
        minX = Math.max(-maximumAllowedExpansion, minX);
        minY = Math.max(-maximumAllowedExpansion, minY);
        minZ = Math.max(-maximumAllowedExpansion, minZ);
        min.set(min.x + minX + localPositionA.x, min.y + minY + localPositionA.y, min.z + minZ + localPositionA.z);
        max.set(max.x + maxX + localPositionA.x, max.y + maxY + localPositionA.y, max.z + maxZ + localPositionA.z);
    }
}
