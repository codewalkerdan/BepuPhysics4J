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

    /** Bepu packs child indices into 20 bits; pairs with more child overlaps than this are truncated. */
    static final int EXCLUSIVE_MAXIMUM_CHILD_INDEX = 1 << 20;

    private final CollisionTaskRegistry registry;
    private final Shapes shapes;
    private final NonconvexReduction reduction = new NonconvexReduction();
    private final MeshReduction meshReduction = new MeshReduction();
    private final ConvexContactManifold convexResult = new ConvexContactManifold();
    private final NonconvexContactManifold nonconvexResult = new NonconvexContactManifold();
    /** Triangle of each reduction child when B (in task order) is a mesh, indexed like the reduction's children. */
    private final ArrayList<Triangle> childTriangles = new ArrayList<>();
    private Triangle[] triangleArray = new Triangle[0];
    private final IntList overlaps = new IntList(16);

    // Scratch.
    private final Vector3 taskOffsetB = new Vector3(), taskRelativeLinearVelocityA = new Vector3();
    private final Quaternion taskOrientationA = new Quaternion(), taskOrientationB = new Quaternion();
    private final Quaternion inverseOrientationB = new Quaternion(), localOrientationA = new Quaternion(), localChildOrientationA = new Quaternion();
    private final Vector3 localOffsetB = new Vector3(), localOffsetA = new Vector3(), localPositionA = new Vector3(), localRelativeLinearVelocityA = new Vector3();
    private final Vector3 childPositionB = new Vector3(), childOffset = new Vector3();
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
        int childCount = beginPair(a, b, speculativeMargin, offsetB, orientationA, orientationB, relativeLinearVelocityA, angularVelocityA,
                angularVelocityB, dt, maximumExpansion);
        for (int i = 0; i < childCount; ++i)
            testChild(this, i, callbacks);
        return finishPair(offsetB);
    }

    /** One child of the task's A (or A itself if convex) and the range of child pairs found for it. */
    private static final class Region {
        IConvexShape shapeA;
        int childIndexA;
        final Vector3 positionA = new Vector3();
        final Quaternion orientationA = new Quaternion();
        final Triangle meshTriangleA = new Triangle();
        /** Bounds of B's query, used by the mesh reduction. */
        final Vector3 min = new Vector3(), max = new Vector3();
        int start, count;
    }

    private final ArrayList<Region> regions = new ArrayList<>();
    private int regionCount;
    // Per child pair (indexed like the reduction's children): B's child shape, its orientation and the region of A.
    private IConvexShape[] childShapesB = new IConvexShape[16];
    private final ArrayList<Quaternion> childOrientationsB = new ArrayList<>();
    private int[] childRegions = new int[16];
    // State of the pair between beginPair and finishPair.
    private boolean flip, requiresFlip;
    private float speculativeMargin;
    private Mesh meshB;

    private Region allocateRegion() {
        if (regionCount == regions.size())
            regions.add(new Region());
        return regions.get(regionCount++);
    }

    /**
     * First phase of {@link #test}: puts the pair in task order, finds the overlapping child pairs and prepares a
     * reduction slot for each. Returns the number of child pairs; test each with {@link #testChild} (in any order, from
     * any thread, through any CompoundCollisions) and then call {@link #finishPair}.
     */
    public int beginPair(IShape a, IShape b, float speculativeMargin, Vector3 offsetB, Quaternion orientationA, Quaternion orientationB,
                         Vector3 relativeLinearVelocityA, Vector3 angularVelocityA, Vector3 angularVelocityB, float dt, float maximumExpansion) {
        // Bepu's registry runs the task with the lower shape type as A, flipping the pair if needed.
        boolean flip = a.typeId() > b.typeId();
        this.flip = flip;
        this.speculativeMargin = speculativeMargin;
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
        meshB = taskB instanceof Mesh m ? m : null;
        // The mesh is collidable B of the child manifolds when the pair wasn't flipped.
        requiresFlip = !flip;
        if (meshB != null)
            Matrix3x3.createFromQuaternion(taskOrientationB, meshOrientation);

        Quaternion.conjugate(taskOrientationB, inverseOrientationB);
        Quaternion.concatenate(taskOrientationA, inverseOrientationB, localOrientationA);
        Quaternion.transform(taskOffsetB, inverseOrientationB, localOffsetB);
        Quaternion.transform(taskRelativeLinearVelocityA, inverseOrientationB, localRelativeLinearVelocityA);

        reduction.reset();
        childTriangles.clear();
        regionCount = 0;
        if (taskA instanceof IConvexShape convexA) {
            // Port of ConvexCompoundOverlapFinder + ConvexCompoundCollisionTask.
            Region region = allocateRegion();
            convexA.computeBounds(localOrientationA, region.min, region.max);
            localPositionA.set(localOffsetB).negate();
            expandLocalBoundingBoxes(region.min, region.max, 0, localPositionA, localRelativeLinearVelocityA, taskAngularVelocityA, taskAngularVelocityB, dt,
                    convexA.maximumRadius(), convexA.maximumAngularExpansion(), maximumExpansion);
            overlaps.clear();
            compoundB.findLocalOverlaps(region.min, region.max, shapes, overlaps);
            region.shapeA = convexA;
            region.childIndexA = 0;
            region.positionA.setZero();
            region.orientationA.set(taskOrientationA);
            region.start = 0;
            region.count = Math.min(overlaps.count, EXCLUSIVE_MAXIMUM_CHILD_INDEX - 1);
            for (int j = 0; j < region.count; ++j)
                prepareChildPair(region, 0, compoundB, overlaps.get(j));
        } else {
            // Port of CompoundPairOverlapFinder/MeshPairOverlapFinder + CompoundPairCollisionTask: one query per child of A.
            IBoundsQueryableCompound compoundA = (IBoundsQueryableCompound) taskA;
            Mesh meshA = taskA instanceof Mesh m ? m : null;
            int totalChildCount = 0;
            for (int i = 0; i < compoundA.childCount() && totalChildCount < EXCLUSIVE_MAXIMUM_CHILD_INDEX; ++i) {
                Region region = allocateRegion();
                IConvexShape childShapeA;
                float radiusA;
                if (meshA != null) {
                    childShapeA = meshA.getLocalChild(i, region.meshTriangleA);
                    region.positionA.setZero();
                    region.orientationA.set(taskOrientationA);
                    childShapeA.computeBounds(localOrientationA, region.min, region.max);
                    localPositionA.set(localOffsetB).negate();
                    // (Bepu's MeshPairOverlapFinder uses the distance between the meshes as A's lever arm.)
                    radiusA = localPositionA.length();
                } else {
                    CompoundChild child = ((ICompoundShape) compoundA).getChild(i);
                    childShapeA = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
                    CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, taskOrientationA, region.positionA, region.orientationA);
                    Quaternion.concatenate(child.localOrientation, localOrientationA, localChildOrientationA);
                    Quaternion.transform(child.localPosition, localOrientationA, localOffsetA);
                    childShapeA.computeBounds(localChildOrientationA, region.min, region.max);
                    localPositionA.sub(localOffsetA, localOffsetB);
                    radiusA = localOffsetA.length();
                }
                expandLocalBoundingBoxes(region.min, region.max, radiusA, localPositionA, localRelativeLinearVelocityA, taskAngularVelocityA, taskAngularVelocityB, dt,
                        childShapeA.maximumRadius(), childShapeA.maximumAngularExpansion(), maximumExpansion);
                overlaps.clear();
                compoundB.findLocalOverlaps(region.min, region.max, shapes, overlaps);
                if (overlaps.count == 0) {
                    --regionCount;
                    continue;
                }
                region.shapeA = childShapeA;
                region.childIndexA = i;
                region.start = reduction.childCount();
                region.count = Math.min(overlaps.count, EXCLUSIVE_MAXIMUM_CHILD_INDEX - totalChildCount);
                for (int j = 0; j < region.count; ++j)
                    prepareChildPair(region, regionCount - 1, compoundB, overlaps.get(j));
                totalChildCount += region.count;
            }
        }
        return reduction.childCount();
    }

    /** Sets up the reduction slot of the child pair (region's A child, child {@code childIndexB} of the task's B). */
    private void prepareChildPair(Region region, int regionIndex, IBoundsQueryableCompound compoundB, int childIndexB) {
        int index = reduction.childCount();
        if (index == childShapesB.length) {
            childShapesB = java.util.Arrays.copyOf(childShapesB, index * 2);
            childRegions = java.util.Arrays.copyOf(childRegions, index * 2);
        }
        if (index == childOrientationsB.size())
            childOrientationsB.add(new Quaternion());
        Quaternion orientationB = childOrientationsB.get(index);
        IConvexShape shapeB;
        if (compoundB instanceof Mesh mesh) {
            shapeB = mesh.getLocalChild(childIndexB, allocateTriangle());
            childPositionB.setZero();
            orientationB.set(taskOrientationB);
        } else {
            CompoundChild child = ((ICompoundShape) compoundB).getChild(childIndexB);
            shapeB = (IConvexShape) shapes.getShape(child.shapeIndex.type(), child.shapeIndex.index());
            CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, taskOrientationB, childPositionB, orientationB);
        }
        childShapesB[index] = shapeB;
        childRegions[index] = regionIndex;
        NonconvexReduction.Child result = reduction.allocate();
        result.childIndexA = flip ? childIndexB : region.childIndexA;
        result.childIndexB = flip ? region.childIndexA : childIndexB;
        if (flip) {
            result.offsetA.set(childPositionB);
            result.offsetB.set(region.positionA);
        } else {
            result.offsetA.set(region.positionA);
            result.offsetB.set(childPositionB);
        }
    }

    /**
     * Tests child pair {@code index} of {@code owner}'s current pair, writing its manifold into the owner's reduction
     * slot. Uses this object's testers and scratch, so several workers (each with its own CompoundCollisions) can test
     * different children of one pair at once.
     */
    public void testChild(CompoundCollisions owner, int index, ChildCallbacks callbacks) {
        NonconvexReduction.Child result = owner.reduction.get(index);
        if (!callbacks.allowChild(result.childIndexA, result.childIndexB))
            return;
        Region region = owner.regions.get(owner.childRegions[index]);
        IConvexShape shapeA = region.shapeA, shapeB = owner.childShapesB[index];
        Quaternion orientationB = owner.childOrientationsB.get(index);
        Vector3 positionB = owner.flip ? result.offsetA : result.offsetB;
        // Offset from task child A to task child B.
        childOffset.set(owner.taskOffsetB).add(positionB).sub(region.positionA);
        boolean tested;
        if (owner.flip) {
            childOffset.negate();
            tested = registry.test(shapeB, shapeA, owner.speculativeMargin, childOffset, orientationB, region.orientationA, result.manifold);
        } else {
            tested = registry.test(shapeA, shapeB, owner.speculativeMargin, childOffset, region.orientationA, orientationB, result.manifold);
        }
        if (!tested)
            result.manifold.count = 0;
        else if (!callbacks.configureChild(result.childIndexA, result.childIndexB, result.manifold))
            result.manifold.count = 0;
    }

    /** Last phase of {@link #test}: mesh boundary smoothing per region, then the nonconvex reduction. */
    public IContactManifold finishPair(Vector3 offsetB) {
        if (meshB != null) {
            Triangle[] triangles = triangles();
            for (int i = 0; i < regionCount; ++i) {
                Region region = regions.get(i);
                if (region.count > 0)
                    meshReduction.reduceManifolds(triangles, reduction, region.start, region.count, requiresFlip, region.min, region.max, meshOrientation, meshB);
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
