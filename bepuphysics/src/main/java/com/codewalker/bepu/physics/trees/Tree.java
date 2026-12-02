package com.codewalker.bepu.physics.trees;

import com.codewalker.bepu.utilities.BoundingBox;
import com.codewalker.bepu.utilities.Vector3;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Arrays;

/**
 * Binary bounding volume hierarchy. Port of BepuPhysics.Trees.Tree (Tree.cs, Tree_Add.cs, Tree_Remove.cs, Tree_Refit.cs,
 * Tree_SelfQueries.cs, Tree_IntertreeQueries.cs, Tree_RayCast.cs, Tree_VolumeQuery.cs).
 * <p>
 * Memory layout: instead of an array of {@code Node} structs, node data is stored in flat primitive arrays.
 * For node {@code n} and child slot {@code c} (0 = A, 1 = B), the child slot is {@code s = n * 2 + c} and
 * <ul>
 *   <li>{@code bounds[s * 6 + 0..2]} = min, {@code bounds[s * 6 + 3..5]} = max</li>
 *   <li>{@code childIndex[s]} = node index if >= 0, or encoded leaf index ({@code -1 - leafIndex}) if negative</li>
 *   <li>{@code childLeafCount[s]} = number of leaves beneath the child</li>
 * </ul>
 * Leaves are packed exactly like bepu's {@code Leaf}: {@code (nodeIndex & 0x7FFFFFFF) | (childIndex << 31)}.
 * <p>
 * Also ported (single threaded): the binned builder ({@link #binnedBuild}), {@code Refine2} ({@link #refine2}) and
 * {@code Refit2WithCacheOptimization}. Not yet ported: sweep builder, the older BinnedRefine/RefitAndRefine path,
 * multithreaded builds/refinement/queries, serialization.
 */
public final class Tree {
    public float[] bounds;
    public int[] childIndex;
    public int[] childLeafCount;
    public int[] parents;
    public int[] indexInParent;
    public int[] leaves;
    public int nodeCount;
    public int leafCount;

    public Tree() {
        this(4096);
    }

    public Tree(int initialLeafCapacity) {
        if (initialLeafCapacity <= 0)
            throw new IllegalArgumentException("Initial leaf capacity must be positive.");
        bounds = new float[0];
        childIndex = new int[0];
        childLeafCount = new int[0];
        parents = new int[0];
        indexInParent = new int[0];
        leaves = new int[0];
        resize(initialLeafCapacity);
        initializeRoot();
    }

    public static int encode(int index) {
        return -1 - index;
    }

    public static int leafNodeIndex(int packedLeaf) {
        return packedLeaf & 0x7FFFFFFF;
    }

    public static int leafChildIndex(int packedLeaf) {
        return packedLeaf >>> 31;
    }

    public static int packLeaf(int nodeIndex, int childIndex) {
        return (nodeIndex & 0x7FFFFFFF) | (childIndex << 31);
    }

    private void initializeRoot() {
        nodeCount = 1;
        parents[0] = -1;
        indexInParent[0] = -1;
    }

    public void resize(int targetLeafSlotCount) {
        int leafCapacity = Math.max(Math.max(leafCount, targetLeafSlotCount), 1);
        int nodeCapacity = Math.max(Math.max(nodeCount, leafCapacity - 1), 1);
        if (leaves.length != leafCapacity)
            leaves = Arrays.copyOf(leaves, leafCapacity);
        if (parents.length != nodeCapacity) {
            parents = Arrays.copyOf(parents, nodeCapacity);
            indexInParent = Arrays.copyOf(indexInParent, nodeCapacity);
            bounds = Arrays.copyOf(bounds, nodeCapacity * 12);
            childIndex = Arrays.copyOf(childIndex, nodeCapacity * 2);
            childLeafCount = Arrays.copyOf(childLeafCount, nodeCapacity * 2);
        }
    }

    public void clear() {
        leafCount = 0;
        initializeRoot();
    }

    private int allocateNode() {
        return nodeCount++;
    }

    private int addLeaf(int nodeIndex, int childIndex) {
        leaves[leafCount] = packLeaf(nodeIndex, childIndex);
        return leafCount++;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Bounds helpers
    // ---------------------------------------------------------------------------------------------------------------

    private void setSlotBounds(int slot, float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
        int b = slot * 6;
        bounds[b] = minX;
        bounds[b + 1] = minY;
        bounds[b + 2] = minZ;
        bounds[b + 3] = maxX;
        bounds[b + 4] = maxY;
        bounds[b + 5] = maxZ;
    }

    private void copySlot(int sourceSlot, int targetSlot) {
        System.arraycopy(bounds, sourceSlot * 6, bounds, targetSlot * 6, 6);
        childIndex[targetSlot] = childIndex[sourceSlot];
        childLeafCount[targetSlot] = childLeafCount[sourceSlot];
    }

    /** Writes the merged bounds of node {@code nodeIndex}'s two children into {@code targetSlot}. */
    private void mergeNodeChildrenInto(int nodeIndex, int targetSlot) {
        int a = nodeIndex * 12;
        int b = a + 6;
        int t = targetSlot * 6;
        bounds[t] = Math.min(bounds[a], bounds[b]);
        bounds[t + 1] = Math.min(bounds[a + 1], bounds[b + 1]);
        bounds[t + 2] = Math.min(bounds[a + 2], bounds[b + 2]);
        bounds[t + 3] = Math.max(bounds[a + 3], bounds[b + 3]);
        bounds[t + 4] = Math.max(bounds[a + 4], bounds[b + 4]);
        bounds[t + 5] = Math.max(bounds[a + 5], bounds[b + 5]);
    }

    private static float metric(float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
        float x = maxX - minX, y = maxY - minY, z = maxZ - minZ;
        return x * y + y * z + x * z;
    }

    private float slotMetric(int slot) {
        int b = slot * 6;
        return metric(bounds[b], bounds[b + 1], bounds[b + 2], bounds[b + 3], bounds[b + 4], bounds[b + 5]);
    }

    private float mergedSlotMetric(int slotA, int slotB) {
        int a = slotA * 6, b = slotB * 6;
        return metric(Math.min(bounds[a], bounds[b]), Math.min(bounds[a + 1], bounds[b + 1]), Math.min(bounds[a + 2], bounds[b + 2]),
                Math.max(bounds[a + 3], bounds[b + 3]), Math.max(bounds[a + 4], bounds[b + 4]), Math.max(bounds[a + 5], bounds[b + 5]));
    }

    private boolean slotsIntersect(int slotA, int slotB) {
        int a = slotA * 6, b = slotB * 6;
        return bounds[a + 3] >= bounds[b] && bounds[a + 4] >= bounds[b + 1] && bounds[a + 5] >= bounds[b + 2]
                && bounds[b + 3] >= bounds[a] && bounds[b + 4] >= bounds[a + 1] && bounds[b + 5] >= bounds[a + 2];
    }

    private static boolean slotsIntersect(Tree treeA, int slotA, Tree treeB, int slotB) {
        float[] ba = treeA.bounds, bb = treeB.bounds;
        int a = slotA * 6, b = slotB * 6;
        return ba[a + 3] >= bb[b] && ba[a + 4] >= bb[b + 1] && ba[a + 5] >= bb[b + 2]
                && bb[b + 3] >= ba[a] && bb[b + 4] >= ba[a + 1] && bb[b + 5] >= ba[a + 2];
    }

    private boolean slotIntersects(int slot, float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
        int a = slot * 6;
        return bounds[a + 3] >= minX && bounds[a + 4] >= minY && bounds[a + 5] >= minZ
                && maxX >= bounds[a] && maxY >= bounds[a + 1] && maxZ >= bounds[a + 2];
    }

    /** Gets the bounds of the given leaf. */
    /** Moves every node's bounds by the offset (as Mesh.Recenter does to bepu's tree nodes). */
    public void translate(Vector3 offset) {
        int slots = Math.min(bounds.length / 6, Math.max(1, nodeCount) * 2);
        for (int slot = 0; slot < slots; ++slot) {
            int b = slot * 6;
            bounds[b] += offset.x;
            bounds[b + 1] += offset.y;
            bounds[b + 2] += offset.z;
            bounds[b + 3] += offset.x;
            bounds[b + 4] += offset.y;
            bounds[b + 5] += offset.z;
        }
    }

    public void getLeafBounds(int leafIndex, Vector3 min, Vector3 max) {
        int leaf = leaves[leafIndex];
        int b = (leafNodeIndex(leaf) * 2 + leafChildIndex(leaf)) * 6;
        min.set(bounds[b], bounds[b + 1], bounds[b + 2]);
        max.set(bounds[b + 3], bounds[b + 4], bounds[b + 5]);
    }

    /** Sets the bounds of a leaf without refitting the parents. Call {@link #refit()} or {@link #refitForNodeBoundsChange(int)} after. */
    public void setLeafBoundsWithoutRefit(int leafIndex, Vector3 min, Vector3 max) {
        int leaf = leaves[leafIndex];
        setSlotBounds(leafNodeIndex(leaf) * 2 + leafChildIndex(leaf), min.x, min.y, min.z, max.x, max.y, max.z);
    }

    /** Sets the bounds of a leaf and refits all of its ancestors. */
    public void updateBounds(int leafIndex, Vector3 min, Vector3 max) {
        setLeafBoundsWithoutRefit(leafIndex, min, max);
        refitForNodeBoundsChange(leafNodeIndex(leaves[leafIndex]));
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Add
    // ---------------------------------------------------------------------------------------------------------------

    /**
     * Adds a leaf, then tries tree rotations from the new leaf's node up to the root (bepu's default {@code Add}).
     * Returns the leaf index.
     */
    public int add(BoundingBox box) {
        return add(box.min, box.max, true);
    }

    public int add(Vector3 min, Vector3 max) {
        return add(min, max, true);
    }

    /** Adds a leaf without any rotations (bepu's {@code AddWithoutRefinement}). */
    public int addWithoutRefinement(Vector3 min, Vector3 max) {
        return add(min, max, false);
    }

    /** Port of bepu's {@code Tree.Add<TShouldRotate>} (Tree_Add.cs). */
    private int add(Vector3 min, Vector3 max, boolean rotateBottomUp) {
        if (leaves.length == leafCount) {
            resize(Math.max(leafCount * 2, leafCount + 1));
        }
        if (leafCount < 2) {
            // The root is partial.
            int slot = leafCount; // node 0, child leafCount
            setSlotBounds(slot, min.x, min.y, min.z, max.x, max.y, max.z);
            int leafIndex = addLeaf(0, leafCount);
            childIndex[slot] = encode(leafIndex);
            childLeafCount[slot] = 1;
            return leafIndex;
        }
        if (parents.length <= nodeCount) {
            resize(leaves.length);
        }
        int nodeIndex = 0;
        int newNodeIndex = allocateNode();
        // The new leaf always goes into child A of a new node, so the leaf can be added up front.
        int newLeafIndex = addLeaf(newNodeIndex, 0);
        while (true) {
            int slotA = nodeIndex * 2, slotB = slotA + 1;
            int a = slotA * 6, b = slotB * 6;
            float aMinX = Math.min(min.x, bounds[a]), aMinY = Math.min(min.y, bounds[a + 1]), aMinZ = Math.min(min.z, bounds[a + 2]);
            float aMaxX = Math.max(max.x, bounds[a + 3]), aMaxY = Math.max(max.y, bounds[a + 4]), aMaxZ = Math.max(max.z, bounds[a + 5]);
            float bMinX = Math.min(min.x, bounds[b]), bMinY = Math.min(min.y, bounds[b + 1]), bMinZ = Math.min(min.z, bounds[b + 2]);
            float bMaxX = Math.max(max.x, bounds[b + 3]), bMaxY = Math.max(max.y, bounds[b + 4]), bMaxZ = Math.max(max.z, bounds[b + 5]);
            // Choose the child whose estimated cost (bounds metric times leaf count) grows less; ties go to fewer leaves.
            int leafCountA = childLeafCount[slotA], leafCountB = childLeafCount[slotB];
            float increaseA = metric(aMinX, aMinY, aMinZ, aMaxX, aMaxY, aMaxZ) * (leafCountA + 1) - slotMetric(slotA) * leafCountA;
            float increaseB = metric(bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ) * (leafCountB + 1) - slotMetric(slotB) * leafCountB;
            boolean useA = increaseA == increaseB ? leafCountA < leafCountB : increaseA < increaseB;
            int chosenSlot = useA ? slotA : slotB;
            if (childLeafCount[chosenSlot] == 1) {
                // The merge target is a leaf: a new internal node takes its place.
                parents[newNodeIndex] = nodeIndex;
                indexInParent[newNodeIndex] = useA ? 0 : 1;
                int newSlotA = newNodeIndex * 2;
                setSlotBounds(newSlotA, min.x, min.y, min.z, max.x, max.y, max.z);
                childLeafCount[newSlotA] = 1;
                childIndex[newSlotA] = encode(newLeafIndex);
                copySlot(chosenSlot, newSlotA + 1);
                leaves[encode(childIndex[chosenSlot])] = packLeaf(newNodeIndex, 1);
                if (useA)
                    setSlotBounds(chosenSlot, aMinX, aMinY, aMinZ, aMaxX, aMaxY, aMaxZ);
                else
                    setSlotBounds(chosenSlot, bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ);
                childLeafCount[chosenSlot] = 2;
                childIndex[chosenSlot] = newNodeIndex;
                break;
            } else {
                if (useA)
                    setSlotBounds(chosenSlot, aMinX, aMinY, aMinZ, aMaxX, aMaxY, aMaxZ);
                else
                    setSlotBounds(chosenSlot, bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ);
                childLeafCount[chosenSlot]++;
                nodeIndex = childIndex[chosenSlot];
            }
        }
        if (rotateBottomUp) {
            int parentIndex = leafNodeIndex(leaves[newLeafIndex]);
            while (parentIndex >= 0) {
                tryRotateNode(parentIndex);
                parentIndex = parents[parentIndex];
            }
        }
        return newLeafIndex;
    }

    private void setParent(int childIdx, int parent, int slotInParent) {
        if (childIdx < 0)
            leaves[encode(childIdx)] = packLeaf(parent, slotInParent);
        else {
            parents[childIdx] = parent;
            indexInParent[childIdx] = slotInParent;
        }
    }

    private float estimateCost(int slot) {
        return slotMetric(slot) * childLeafCount[slot];
    }

    private final float[] rotationUp = new float[6], rotationShift = new float[6];

    /** Port of bepu's {@code TryRotateNode}: a left or right rotation if it lowers the leaf count weighted cost. */
    private void tryRotateNode(int rotationRootIndex) {
        int rootA = rotationRootIndex * 2, rootB = rootA + 1;
        float costA = estimateCost(rootA);
        float costB = estimateCost(rootB);
        float originalCost = costA + costB;
        float leftRotationCostChange = 0;
        boolean leftUsesA = false;
        float rightRotationCostChange = 0;
        boolean rightUsesA = false;
        if (childIndex[rootA] >= 0) {
            // Right rotation: root.B merges with the better of A's children; the other takes root.A's place.
            int aA = childIndex[rootA] * 2, aB = aA + 1;
            float costAA = estimateCost(aA);
            float costAB = estimateCost(aB);
            float costAAB = mergedSlotMetric(aA, rootB) * (childLeafCount[aA] + childLeafCount[rootB]) + costAB;
            float costABB = mergedSlotMetric(aB, rootB) * (childLeafCount[aB] + childLeafCount[rootB]) + costAA;
            rightUsesA = costAAB < costABB;
            rightRotationCostChange = Math.min(costAAB, costABB) - originalCost;
        }
        if (childIndex[rootB] >= 0) {
            // Left rotation: root.A merges with the better of B's children; the other takes root.B's place.
            int bA = childIndex[rootB] * 2, bB = bA + 1;
            float costBA = estimateCost(bA);
            float costBB = estimateCost(bB);
            float costBAA = mergedSlotMetric(bA, rootA) * (childLeafCount[bA] + childLeafCount[rootA]) + costBB;
            float costBBA = mergedSlotMetric(bB, rootA) * (childLeafCount[bB] + childLeafCount[rootA]) + costBA;
            leftUsesA = costBAA < costBBA;
            leftRotationCostChange = Math.min(costBAA, costBBA) - originalCost;
        }
        if (Math.min(leftRotationCostChange, rightRotationCostChange) < 0) {
            if (leftRotationCostChange < rightRotationCostChange) {
                int nodeToReplace = childIndex[rootB];
                int replaceA = nodeToReplace * 2, replaceB = replaceA + 1;
                int upSlot = leftUsesA ? replaceB : replaceA;
                int shiftSlot = leftUsesA ? replaceA : replaceB;
                System.arraycopy(bounds, upSlot * 6, rotationUp, 0, 6);
                int upIndex = childIndex[upSlot], upLeafCount = childLeafCount[upSlot];
                System.arraycopy(bounds, shiftSlot * 6, rotationShift, 0, 6);
                int shiftIndex = childIndex[shiftSlot], shiftLeafCount = childLeafCount[shiftSlot];
                // nodeToReplace.A = root.A; nodeToReplace.B = childToShiftLeft.
                copySlot(rootA, replaceA);
                System.arraycopy(rotationShift, 0, bounds, replaceB * 6, 6);
                childIndex[replaceB] = shiftIndex;
                childLeafCount[replaceB] = shiftLeafCount;
                mergeNodeChildrenInto(nodeToReplace, rootA);
                childIndex[rootA] = nodeToReplace;
                childLeafCount[rootA] = childLeafCount[replaceA] + childLeafCount[replaceB];
                System.arraycopy(rotationUp, 0, bounds, rootB * 6, 6);
                childIndex[rootB] = upIndex;
                childLeafCount[rootB] = upLeafCount;
                parents[nodeToReplace] = rotationRootIndex;
                indexInParent[nodeToReplace] = 0;
                setParent(upIndex, rotationRootIndex, 1);
                setParent(childIndex[replaceA], nodeToReplace, 0);
                setParent(childIndex[replaceB], nodeToReplace, 1);
            } else {
                int nodeToReplace = childIndex[rootA];
                int replaceA = nodeToReplace * 2, replaceB = replaceA + 1;
                int upSlot = rightUsesA ? replaceB : replaceA;
                int shiftSlot = rightUsesA ? replaceA : replaceB;
                System.arraycopy(bounds, upSlot * 6, rotationUp, 0, 6);
                int upIndex = childIndex[upSlot], upLeafCount = childLeafCount[upSlot];
                System.arraycopy(bounds, shiftSlot * 6, rotationShift, 0, 6);
                int shiftIndex = childIndex[shiftSlot], shiftLeafCount = childLeafCount[shiftSlot];
                // nodeToReplace.A = childToShiftRight; nodeToReplace.B = root.B.
                System.arraycopy(rotationShift, 0, bounds, replaceA * 6, 6);
                childIndex[replaceA] = shiftIndex;
                childLeafCount[replaceA] = shiftLeafCount;
                copySlot(rootB, replaceB);
                mergeNodeChildrenInto(nodeToReplace, rootB);
                childIndex[rootB] = nodeToReplace;
                childLeafCount[rootB] = childLeafCount[replaceA] + childLeafCount[replaceB];
                System.arraycopy(rotationUp, 0, bounds, rootA * 6, 6);
                childIndex[rootA] = upIndex;
                childLeafCount[rootA] = upLeafCount;
                parents[nodeToReplace] = rotationRootIndex;
                indexInParent[nodeToReplace] = 1;
                setParent(upIndex, rotationRootIndex, 0);
                setParent(childIndex[replaceA], nodeToReplace, 0);
                setParent(childIndex[replaceB], nodeToReplace, 1);
            }
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Remove
    // ---------------------------------------------------------------------------------------------------------------

    private void removeNodeAt(int nodeIndex) {
        --nodeCount;
        if (nodeIndex < nodeCount) {
            // Move the last node into the removed slot.
            System.arraycopy(bounds, nodeCount * 12, bounds, nodeIndex * 12, 12);
            childIndex[nodeIndex * 2] = childIndex[nodeCount * 2];
            childIndex[nodeIndex * 2 + 1] = childIndex[nodeCount * 2 + 1];
            childLeafCount[nodeIndex * 2] = childLeafCount[nodeCount * 2];
            childLeafCount[nodeIndex * 2 + 1] = childLeafCount[nodeCount * 2 + 1];
            parents[nodeIndex] = parents[nodeCount];
            indexInParent[nodeIndex] = indexInParent[nodeCount];
            childIndex[parents[nodeIndex] * 2 + indexInParent[nodeIndex]] = nodeIndex;
            for (int i = 0; i < 2; ++i) {
                int child = childIndex[nodeIndex * 2 + i];
                if (child >= 0)
                    parents[child] = nodeIndex;
                else
                    leaves[encode(child)] = packLeaf(nodeIndex, i);
            }
        }
    }

    private void refitForRemoval(int nodeIndex) {
        while (parents[nodeIndex] >= 0) {
            int parent = parents[nodeIndex];
            int slotInParent = parent * 2 + indexInParent[nodeIndex];
            mergeNodeChildrenInto(nodeIndex, slotInParent);
            --childLeafCount[slotInParent];
            nodeIndex = parent;
        }
    }

    /**
     * Removes a leaf. If the last leaf was moved into the removed slot, returns the former index of the moved leaf
     * (which is now at {@code leafIndex}); otherwise returns -1.
     */
    public int removeAt(int leafIndex) {
        if (leafIndex < 0 || leafIndex >= leafCount)
            throw new IndexOutOfBoundsException("Leaf index must be a valid index in the tree's leaf array.");
        int leaf = leaves[leafIndex];
        --leafCount;
        if (leafIndex < leafCount) {
            int lastLeaf = leaves[leafCount];
            leaves[leafIndex] = lastLeaf;
            childIndex[leafNodeIndex(lastLeaf) * 2 + leafChildIndex(lastLeaf)] = encode(leafIndex);
        }
        int nodeIndex = leafNodeIndex(leaf);
        int survivingChildIndexInNode = leafChildIndex(leaf) ^ 1;
        int survivingSlot = nodeIndex * 2 + survivingChildIndexInNode;
        int parent = parents[nodeIndex];
        if (parent >= 0) {
            int slotInParent = parent * 2 + indexInParent[nodeIndex];
            copySlot(survivingSlot, slotInParent);
            int survivingIndex = childIndex[survivingSlot];
            if (survivingIndex < 0) {
                leaves[encode(survivingIndex)] = packLeaf(parent, indexInParent[nodeIndex]);
            } else {
                parents[survivingIndex] = parent;
                indexInParent[survivingIndex] = indexInParent[nodeIndex];
            }
            refitForRemoval(parent);
            removeNodeAt(nodeIndex);
        } else {
            if (leafCount > 0) {
                int survivingIndex = childIndex[survivingSlot];
                if (survivingIndex >= 0) {
                    int pulledNodeIndex = survivingIndex;
                    System.arraycopy(bounds, pulledNodeIndex * 12, bounds, 0, 12);
                    childIndex[0] = childIndex[pulledNodeIndex * 2];
                    childIndex[1] = childIndex[pulledNodeIndex * 2 + 1];
                    childLeafCount[0] = childLeafCount[pulledNodeIndex * 2];
                    childLeafCount[1] = childLeafCount[pulledNodeIndex * 2 + 1];
                    parents[0] = -1;
                    indexInParent[0] = -1;
                    for (int i = 0; i < 2; ++i) {
                        int child = childIndex[i];
                        if (child >= 0)
                            parents[child] = 0;
                        else
                            leaves[encode(child)] = packLeaf(0, i);
                    }
                    removeNodeAt(pulledNodeIndex);
                } else if (survivingChildIndexInNode > 0) {
                    copySlot(1, 0);
                    leaves[encode(survivingIndex)] = packLeaf(0, 0);
                }
            }
        }
        return leafIndex < leafCount ? leafCount : -1;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Refit
    // ---------------------------------------------------------------------------------------------------------------

    public void refitForNodeBoundsChange(int nodeIndex) {
        while (parents[nodeIndex] >= 0) {
            int parent = parents[nodeIndex];
            mergeNodeChildrenInto(nodeIndex, parent * 2 + indexInParent[nodeIndex]);
            nodeIndex = parent;
        }
    }

    private void refit(int nodeIndex) {
        int slotA = nodeIndex * 2, slotB = slotA + 1;
        int a = childIndex[slotA];
        if (a >= 0) {
            refit(a);
            mergeNodeChildrenInto(a, slotA);
        }
        int b = childIndex[slotB];
        if (b >= 0) {
            refit(b);
            mergeNodeChildrenInto(b, slotB);
        }
    }

    /** Recomputes all internal node bounds from the leaf bounds. */
    public void refit() {
        if (leafCount <= 2)
            return;
        refit(0);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Self queries
    // ---------------------------------------------------------------------------------------------------------------

    /** Receives overlapping leaf index pairs. */
    @FunctionalInterface
    public interface OverlapHandler {
        void handle(int indexA, int indexB);
    }

    private void dispatchTestForLeaf(int leafIndex, int leafSlotTree, Tree leafTree, int nodeIndex, OverlapHandler results) {
        if (nodeIndex < 0) {
            results.handle(leafIndex, encode(nodeIndex));
        } else {
            testLeafAgainstNode(leafIndex, leafSlotTree, leafTree, nodeIndex, results);
        }
    }

    private void testLeafAgainstNode(int leafIndex, int leafSlot, Tree leafTree, int nodeIndex, OverlapHandler results) {
        int slotA = nodeIndex * 2, slotB = slotA + 1;
        int bIndex = childIndex[slotB];
        boolean aIntersects = slotsIntersect(leafTree, leafSlot, this, slotA);
        boolean bIntersects = slotsIntersect(leafTree, leafSlot, this, slotB);
        if (aIntersects)
            dispatchTestForLeaf(leafIndex, leafSlot, leafTree, childIndex[slotA], results);
        if (bIntersects)
            dispatchTestForLeaf(leafIndex, leafSlot, leafTree, bIndex, results);
    }

    private void dispatchTestForNodes(int slotA, int slotB, OverlapHandler results) {
        int a = childIndex[slotA], b = childIndex[slotB];
        if (a >= 0) {
            if (b >= 0) {
                getOverlapsBetweenDifferentNodes(a, b, results);
            } else {
                // Leaf B against node A; note the handler order: (leaf B, leaves under A) as in bepu.
                testLeafAgainstNode(encode(b), slotB, this, a, results);
            }
        } else if (b >= 0) {
            testLeafAgainstNode(encode(a), slotA, this, b, results);
        } else {
            results.handle(encode(a), encode(b));
        }
    }

    private void getOverlapsBetweenDifferentNodes(int nodeA, int nodeB, OverlapHandler results) {
        int aa = nodeA * 2, ab = aa + 1, ba = nodeB * 2, bb = ba + 1;
        boolean aaIntersects = slotsIntersect(aa, ba);
        boolean abIntersects = slotsIntersect(aa, bb);
        boolean baIntersects = slotsIntersect(ab, ba);
        boolean bbIntersects = slotsIntersect(ab, bb);
        if (aaIntersects) dispatchTestForNodes(aa, ba, results);
        if (abIntersects) dispatchTestForNodes(aa, bb, results);
        if (baIntersects) dispatchTestForNodes(ab, ba, results);
        if (bbIntersects) dispatchTestForNodes(ab, bb, results);
    }

    private void getOverlapsInNode(int nodeIndex, OverlapHandler results) {
        int slotA = nodeIndex * 2, slotB = slotA + 1;
        boolean ab = slotsIntersect(slotA, slotB);
        if (childIndex[slotA] >= 0)
            getOverlapsInNode(childIndex[slotA], results);
        if (childIndex[slotB] >= 0)
            getOverlapsInNode(childIndex[slotB], results);
        if (ab)
            dispatchTestForNodes(slotA, slotB, results);
    }

    /** Reports all pairs of overlapping leaves within the tree. */
    public void getSelfOverlaps(OverlapHandler results) {
        if (leafCount < 2)
            return;
        getOverlapsInNode(0, results);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Intertree queries (this = tree A, other = tree B). Handler receives (leafA, leafB).
    // ---------------------------------------------------------------------------------------------------------------

    private void interDispatchNodeAgainstLeaf(int leafIndexB, int leafSlotB, Tree treeB, int nodeIndexA, OverlapHandler results) {
        if (nodeIndexA < 0) {
            results.handle(encode(nodeIndexA), leafIndexB);
        } else {
            interTestNodeAgainstLeaf(nodeIndexA, leafIndexB, leafSlotB, treeB, results);
        }
    }

    private void interTestNodeAgainstLeaf(int nodeIndexA, int leafIndexB, int leafSlotB, Tree treeB, OverlapHandler results) {
        int slotA = nodeIndexA * 2, slotB = slotA + 1;
        int bIndex = childIndex[slotB];
        boolean aIntersects = slotsIntersect(treeB, leafSlotB, this, slotA);
        boolean bIntersects = slotsIntersect(treeB, leafSlotB, this, slotB);
        if (aIntersects) interDispatchNodeAgainstLeaf(leafIndexB, leafSlotB, treeB, childIndex[slotA], results);
        if (bIntersects) interDispatchNodeAgainstLeaf(leafIndexB, leafSlotB, treeB, bIndex, results);
    }

    private void interDispatchLeafAgainstNode(int leafIndexA, int leafSlotA, int nodeIndexB, Tree treeB, OverlapHandler results) {
        if (nodeIndexB < 0) {
            results.handle(leafIndexA, encode(nodeIndexB));
        } else {
            interTestLeafAgainstNode(leafIndexA, leafSlotA, nodeIndexB, treeB, results);
        }
    }

    private void interTestLeafAgainstNode(int leafIndexA, int leafSlotA, int nodeIndexB, Tree treeB, OverlapHandler results) {
        int slotA = nodeIndexB * 2, slotB = slotA + 1;
        int bIndex = treeB.childIndex[slotB];
        boolean aIntersects = slotsIntersect(this, leafSlotA, treeB, slotA);
        boolean bIntersects = slotsIntersect(this, leafSlotA, treeB, slotB);
        if (aIntersects) interDispatchLeafAgainstNode(leafIndexA, leafSlotA, treeB.childIndex[slotA], treeB, results);
        if (bIntersects) interDispatchLeafAgainstNode(leafIndexA, leafSlotA, bIndex, treeB, results);
    }

    private void interDispatchTestForNodes(int slotA, int slotB, Tree treeB, OverlapHandler results) {
        int a = childIndex[slotA], b = treeB.childIndex[slotB];
        if (a >= 0) {
            if (b >= 0) {
                interGetOverlapsBetweenDifferentNodes(a, b, treeB, results);
            } else {
                interTestNodeAgainstLeaf(a, encode(b), slotB, treeB, results);
            }
        } else if (b >= 0) {
            interTestLeafAgainstNode(encode(a), slotA, b, treeB, results);
        } else {
            results.handle(encode(a), encode(b));
        }
    }

    private void interGetOverlapsBetweenDifferentNodes(int nodeA, int nodeB, Tree treeB, OverlapHandler results) {
        int aa = nodeA * 2, ab = aa + 1, ba = nodeB * 2, bb = ba + 1;
        boolean aaIntersects = slotsIntersect(this, aa, treeB, ba);
        boolean abIntersects = slotsIntersect(this, aa, treeB, bb);
        boolean baIntersects = slotsIntersect(this, ab, treeB, ba);
        boolean bbIntersects = slotsIntersect(this, ab, treeB, bb);
        if (aaIntersects) interDispatchTestForNodes(aa, ba, treeB, results);
        if (abIntersects) interDispatchTestForNodes(aa, bb, treeB, results);
        if (baIntersects) interDispatchTestForNodes(ab, ba, treeB, results);
        if (bbIntersects) interDispatchTestForNodes(ab, bb, treeB, results);
    }

    /** Reports all overlapping pairs between leaves of this tree (first index) and leaves of treeB (second index). */
    public void getOverlaps(Tree treeB, OverlapHandler results) {
        if (leafCount == 0 || treeB.leafCount == 0)
            return;
        if (leafCount == 1 && treeB.leafCount >= 2) {
            if (slotsIntersect(this, 0, treeB, 0)) interDispatchTestForNodes(0, 0, treeB, results);
            if (slotsIntersect(this, 0, treeB, 1)) interDispatchTestForNodes(0, 1, treeB, results);
            return;
        }
        if (leafCount >= 2 && treeB.leafCount == 1) {
            if (slotsIntersect(this, 0, treeB, 0)) interDispatchTestForNodes(0, 0, treeB, results);
            if (slotsIntersect(this, 1, treeB, 0)) interDispatchTestForNodes(1, 0, treeB, results);
            return;
        }
        if (leafCount == 1 && treeB.leafCount == 1) {
            if (slotsIntersect(this, 0, treeB, 0)) results.handle(0, 0);
            return;
        }
        interGetOverlapsBetweenDifferentNodes(0, 0, treeB, results);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Overlap queries split into jobs for multithreading. The collection walks the top of the same recursion as the
    // queries above, in the same order, and emits a job wherever the remaining work is small enough.
    // ---------------------------------------------------------------------------------------------------------------

    private int nodeLeafCount(int nodeIndex) {
        return childLeafCount[nodeIndex * 2] + childLeafCount[nodeIndex * 2 + 1];
    }

    /**
     * Appends jobs that together report {@link #getSelfOverlaps}'s pairs in its order. Subtrees (or node pairs) with at
     * most {@code targetLeafCount} leaves become single jobs.
     */
    public void collectSelfOverlapJobs(OverlapJobs jobs, int targetLeafCount) {
        if (leafCount < 2)
            return;
        if (leafCount <= targetLeafCount) {
            jobs.add(OverlapJobs.SELF_ALL, this, null, 0, 0, 0);
            return;
        }
        collectInNode(0, jobs, targetLeafCount);
    }

    private void collectInNode(int nodeIndex, OverlapJobs jobs, int target) {
        if (nodeLeafCount(nodeIndex) <= target) {
            jobs.add(OverlapJobs.SELF_NODE, this, null, nodeIndex, 0, 0);
            return;
        }
        int slotA = nodeIndex * 2, slotB = slotA + 1;
        boolean ab = slotsIntersect(slotA, slotB);
        if (childIndex[slotA] >= 0)
            collectInNode(childIndex[slotA], jobs, target);
        if (childIndex[slotB] >= 0)
            collectInNode(childIndex[slotB], jobs, target);
        if (ab)
            collectDispatchForNodes(slotA, slotB, jobs, target);
    }

    private void collectDispatchForNodes(int slotA, int slotB, OverlapJobs jobs, int target) {
        int a = childIndex[slotA], b = childIndex[slotB];
        if (a >= 0) {
            if (b >= 0)
                collectBetweenDifferentNodes(a, b, jobs, target);
            else
                jobs.add(OverlapJobs.SELF_LEAF_NODE, this, null, encode(b), slotB, a);
        } else if (b >= 0) {
            jobs.add(OverlapJobs.SELF_LEAF_NODE, this, null, encode(a), slotA, b);
        } else {
            jobs.add(OverlapJobs.PAIR, this, null, encode(a), encode(b), 0);
        }
    }

    private void collectBetweenDifferentNodes(int nodeA, int nodeB, OverlapJobs jobs, int target) {
        if (nodeLeafCount(nodeA) + nodeLeafCount(nodeB) <= target) {
            jobs.add(OverlapJobs.SELF_DIFFERENT, this, null, nodeA, nodeB, 0);
            return;
        }
        int aa = nodeA * 2, ab = aa + 1, ba = nodeB * 2, bb = ba + 1;
        boolean aaIntersects = slotsIntersect(aa, ba);
        boolean abIntersects = slotsIntersect(aa, bb);
        boolean baIntersects = slotsIntersect(ab, ba);
        boolean bbIntersects = slotsIntersect(ab, bb);
        if (aaIntersects) collectDispatchForNodes(aa, ba, jobs, target);
        if (abIntersects) collectDispatchForNodes(aa, bb, jobs, target);
        if (baIntersects) collectDispatchForNodes(ab, ba, jobs, target);
        if (bbIntersects) collectDispatchForNodes(ab, bb, jobs, target);
    }

    /** Appends jobs that together report {@link #getOverlaps(Tree, OverlapHandler)}'s pairs in its order. */
    public void collectOverlapJobs(Tree treeB, OverlapJobs jobs, int targetLeafCount) {
        if (leafCount == 0 || treeB.leafCount == 0)
            return;
        if (leafCount < 2 || treeB.leafCount < 2 || leafCount + treeB.leafCount <= targetLeafCount) {
            jobs.add(OverlapJobs.INTER_ALL, this, treeB, 0, 0, 0);
            return;
        }
        collectInterBetweenDifferentNodes(0, 0, treeB, jobs, targetLeafCount);
    }

    private void collectInterBetweenDifferentNodes(int nodeA, int nodeB, Tree treeB, OverlapJobs jobs, int target) {
        if (nodeLeafCount(nodeA) + treeB.nodeLeafCount(nodeB) <= target) {
            jobs.add(OverlapJobs.INTER_DIFFERENT, this, treeB, nodeA, nodeB, 0);
            return;
        }
        int aa = nodeA * 2, ab = aa + 1, ba = nodeB * 2, bb = ba + 1;
        boolean aaIntersects = slotsIntersect(this, aa, treeB, ba);
        boolean abIntersects = slotsIntersect(this, aa, treeB, bb);
        boolean baIntersects = slotsIntersect(this, ab, treeB, ba);
        boolean bbIntersects = slotsIntersect(this, ab, treeB, bb);
        if (aaIntersects) collectInterDispatchForNodes(aa, ba, treeB, jobs, target);
        if (abIntersects) collectInterDispatchForNodes(aa, bb, treeB, jobs, target);
        if (baIntersects) collectInterDispatchForNodes(ab, ba, treeB, jobs, target);
        if (bbIntersects) collectInterDispatchForNodes(ab, bb, treeB, jobs, target);
    }

    private void collectInterDispatchForNodes(int slotA, int slotB, Tree treeB, OverlapJobs jobs, int target) {
        int a = childIndex[slotA], b = treeB.childIndex[slotB];
        if (a >= 0) {
            if (b >= 0)
                collectInterBetweenDifferentNodes(a, b, treeB, jobs, target);
            else
                jobs.add(OverlapJobs.INTER_NODE_LEAF, this, treeB, a, encode(b), slotB);
        } else if (b >= 0) {
            jobs.add(OverlapJobs.INTER_LEAF_NODE, this, treeB, encode(a), slotA, b);
        } else {
            jobs.add(OverlapJobs.PAIR, this, treeB, encode(a), encode(b), 0);
        }
    }

    void executeOverlapJob(int type, int a, int b, int c, Tree treeB, OverlapHandler results) {
        switch (type) {
            case OverlapJobs.SELF_ALL -> getSelfOverlaps(results);
            case OverlapJobs.SELF_NODE -> getOverlapsInNode(a, results);
            case OverlapJobs.SELF_DIFFERENT -> getOverlapsBetweenDifferentNodes(a, b, results);
            case OverlapJobs.SELF_LEAF_NODE -> testLeafAgainstNode(a, b, this, c, results);
            case OverlapJobs.PAIR -> results.handle(a, b);
            case OverlapJobs.INTER_ALL -> getOverlaps(treeB, results);
            case OverlapJobs.INTER_DIFFERENT -> interGetOverlapsBetweenDifferentNodes(a, b, treeB, results);
            case OverlapJobs.INTER_NODE_LEAF -> interTestNodeAgainstLeaf(a, b, c, treeB, results);
            case OverlapJobs.INTER_LEAF_NODE -> interTestLeafAgainstNode(a, b, c, treeB, results);
            default -> throw new IllegalStateException("Unknown overlap job type " + type);
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Volume and ray queries
    // ---------------------------------------------------------------------------------------------------------------

    /** Receives leaf indices. */
    @FunctionalInterface
    public interface LeafEnumerator {
        void loopBody(int leafIndex);
    }

    /** Reports every leaf whose bounds overlap the given bounds. Safe to call from several threads at once. */
    public void getOverlaps(Vector3 min, Vector3 max, LeafEnumerator enumerator) {
        if (leafCount == 0)
            return;
        float minX = min.x, minY = min.y, minZ = min.z, maxX = max.x, maxY = max.y, maxZ = max.z;
        if (leafCount == 1) {
            if (slotIntersects(0, minX, minY, minZ, maxX, maxY, maxZ))
                enumerator.loopBody(0);
            return;
        }
        // Same traversal as bepu's GetOverlaps: descend into A first and stack B, so leaves are reported in bepu's order.
        int stackEnd = 0;
        int nodeIndex = 0;
        TraversalStacks stacks = TraversalStacks.get();
        int[] stack = stacks.acquire();
        try {
            while (true) {
                if (nodeIndex < 0) {
                    enumerator.loopBody(encode(nodeIndex));
                    if (stackEnd == 0)
                        break;
                    nodeIndex = stack[--stackEnd];
                } else {
                    int slotA = nodeIndex * 2;
                    boolean aIntersected = slotIntersects(slotA, minX, minY, minZ, maxX, maxY, maxZ);
                    boolean bIntersected = slotIntersects(slotA + 1, minX, minY, minZ, maxX, maxY, maxZ);
                    if (aIntersected) {
                        if (bIntersected) {
                            if (stackEnd == stack.length)
                                stack = Arrays.copyOf(stack, stack.length * 2);
                            stack[stackEnd++] = childIndex[slotA + 1];
                        }
                        nodeIndex = childIndex[slotA];
                    } else if (bIntersected) {
                        nodeIndex = childIndex[slotA + 1];
                    } else {
                        if (stackEnd == 0)
                            break;
                        nodeIndex = stack[--stackEnd];
                    }
                }
            }
        } finally {
            stacks.release(stack);
        }
    }

    /** Handles leaves hit by a ray. May reduce {@code maximumT[0]} to shorten the ray. */
    @FunctionalInterface
    public interface RayLeafTester {
        void testLeaf(int leafIndex, float[] maximumT);
    }

    private boolean rayIntersectsSlot(int slot, float ox, float oy, float oz, float invDx, float invDy, float invDz, float maximumT) {
        int b = slot * 6;
        float t0x = (bounds[b] - ox) * invDx, t1x = (bounds[b + 3] - ox) * invDx;
        float t0y = (bounds[b + 1] - oy) * invDy, t1y = (bounds[b + 4] - oy) * invDy;
        float t0z = (bounds[b + 2] - oz) * invDz, t1z = (bounds[b + 5] - oz) * invDz;
        float tExit = Math.min(Math.max(t0x, t1x), Math.min(Math.max(t0y, t1y), Math.max(t0z, t1z)));
        float tEntry = Math.max(Math.min(t0x, t1x), Math.max(Math.min(t0y, t1y), Math.min(t0z, t1z)));
        return tEntry <= tExit && tExit >= 0 && tEntry <= maximumT;
    }

    /**
     * Casts a ray against the tree's leaf bounds. {@code maximumT[0]} holds the current maximum and may be lowered by the tester.
     */
    /**
     * Per thread traversal stacks for {@link #rayCast}, one per nesting depth: a leaf tester may ray cast another tree
     * (a mesh or big compound inside the simulation's tree) on the same thread.
     */
    private static final class RayStacks {
        int[][] stacks = new int[4][];
        int depth;
    }

    private static final ThreadLocal<RayStacks> RAY_STACKS = ThreadLocal.withInitial(RayStacks::new);

    public void rayCast(Vector3 origin, Vector3 direction, float[] maximumT, RayLeafTester tester) {
        if (leafCount == 0)
            return;
        float invDx = direction.x < 0 ? Math.min(-1e-15f, direction.x) : Math.max(1e-15f, direction.x);
        float invDy = direction.y < 0 ? Math.min(-1e-15f, direction.y) : Math.max(1e-15f, direction.y);
        float invDz = direction.z < 0 ? Math.min(-1e-15f, direction.z) : Math.max(1e-15f, direction.z);
        invDx = 1f / invDx;
        invDy = 1f / invDy;
        invDz = 1f / invDz;
        float ox = origin.x, oy = origin.y, oz = origin.z;
        if (leafCount == 1) {
            if (rayIntersectsSlot(0, ox, oy, oz, invDx, invDy, invDz, maximumT[0]))
                tester.testLeaf(0, maximumT);
            return;
        }
        RayStacks stacks = RAY_STACKS.get();
        int level = stacks.depth++;
        try {
            rayCastNodes(stacks, level, ox, oy, oz, invDx, invDy, invDz, maximumT, tester);
        } finally {
            stacks.depth = level;
        }
    }

    private void rayCastNodes(RayStacks stacks, int level, float ox, float oy, float oz, float invDx, float invDy, float invDz, float[] maximumT, RayLeafTester tester) {
        if (level == stacks.stacks.length)
            stacks.stacks = Arrays.copyOf(stacks.stacks, level * 2);
        int[] stack = stacks.stacks[level];
        int minimum = Math.max(16, 2 * (32 - Integer.numberOfLeadingZeros(leafCount)) + 8);
        if (stack == null || stack.length < minimum)
            stacks.stacks[level] = stack = new int[minimum];
        int stackCount = 0;
        stack[stackCount++] = 0;
        while (stackCount > 0) {
            int nodeIndex = stack[--stackCount];
            for (int c = 0; c < 2; ++c) {
                int slot = nodeIndex * 2 + c;
                if (rayIntersectsSlot(slot, ox, oy, oz, invDx, invDy, invDz, maximumT[0])) {
                    int child = childIndex[slot];
                    if (child < 0) {
                        tester.testLeaf(encode(child), maximumT);
                    } else {
                        if (stackCount == stack.length)
                            stacks.stacks[level] = stack = Arrays.copyOf(stack, stack.length * 2);
                        stack[stackCount++] = child;
                    }
                }
            }
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Sweeps (Tree_Sweep.cs, TreeRay, Tree.Intersects)
    // ---------------------------------------------------------------------------------------------------------------

    /** Receives the leaves whose bounds a swept box touches. Port of bepu's {@code ISweepLeafTester}. */
    @FunctionalInterface
    public interface SweepLeafTester {
        /** {@code maximumT[0]} holds the sweep's current maximum and may be lowered to shorten the sweep. */
        void testLeaf(int leafIndex, float[] maximumT);
    }

    /**
     * Port of bepu's {@code TreeRay}: the inverse direction (near zero components clamped to 1e-15 with the sign kept),
     * the origin scaled by it, and the maximum t.
     */
    public static final class TreeRay {
        public float inverseDirectionX, inverseDirectionY, inverseDirectionZ;
        public float originOverDirectionX, originOverDirectionY, originOverDirectionZ;
        public final float[] maximumT = new float[1];

        /** Port of {@code TreeRay.CreateFrom}. */
        public TreeRay set(float originX, float originY, float originZ, Vector3 direction, float maximumT) {
            inverseDirectionX = (direction.x < 0 ? -1 : 1) / Math.max(1e-15f, Math.abs(direction.x));
            inverseDirectionY = (direction.y < 0 ? -1 : 1) / Math.max(1e-15f, Math.abs(direction.y));
            inverseDirectionZ = (direction.z < 0 ? -1 : 1) / Math.max(1e-15f, Math.abs(direction.z));
            this.maximumT[0] = maximumT;
            originOverDirectionX = originX * inverseDirectionX;
            originOverDirectionY = originY * inverseDirectionY;
            originOverDirectionZ = originZ * inverseDirectionZ;
            return this;
        }

        /** Entry t of the last successful {@link #intersects} call. */
        public float t;

        /**
         * Port of bepu's {@code Tree.Intersects(min, max, TreeRay*, out t)}: true if the ray hits the box within
         * [0, maximumT]; the entry time (clamped to zero) goes to {@link #t}.
         */
        public boolean intersects(float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
            float t0x = minX * inverseDirectionX - originOverDirectionX, t1x = maxX * inverseDirectionX - originOverDirectionX;
            float t0y = minY * inverseDirectionY - originOverDirectionY, t1y = maxY * inverseDirectionY - originOverDirectionY;
            float t0z = minZ * inverseDirectionZ - originOverDirectionZ, t1z = maxZ * inverseDirectionZ - originOverDirectionZ;
            float earliestExit = Math.min(Math.min(maximumT[0], Math.max(t0x, t1x)), Math.min(Math.max(t0y, t1y), Math.max(t0z, t1z)));
            t = Math.max(Math.max(Math.min(t0x, t1x), 0), Math.max(Math.min(t0y, t1y), Math.min(t0z, t1z)));
            return t <= earliestExit;
        }
    }

    private boolean sweepIntersectsSlot(int slot, float ex, float ey, float ez, TreeRay ray) {
        int b = slot * 6;
        return ray.intersects(bounds[b] - ex, bounds[b + 1] - ey, bounds[b + 2] - ez, bounds[b + 3] + ex, bounds[b + 4] + ey, bounds[b + 5] + ez);
    }

    /**
     * Sweeps the box [min, max] along {@code direction} up to {@code maximumT} and reports every leaf whose bounds it
     * touches, nearer node first. Port of bepu's {@code Tree.Sweep} (the box becomes a ray from its center against
     * leaf bounds expanded by its half extents).
     */
    public void sweep(Vector3 min, Vector3 max, Vector3 direction, float maximumT, SweepLeafTester tester) {
        // ConvertBoxToCentroidWithExtent.
        float halfMinX = 0.5f * min.x, halfMinY = 0.5f * min.y, halfMinZ = 0.5f * min.z;
        float halfMaxX = 0.5f * max.x, halfMaxY = 0.5f * max.y, halfMaxZ = 0.5f * max.z;
        float ex = halfMaxX - halfMinX, ey = halfMaxY - halfMinY, ez = halfMaxZ - halfMinZ;
        TreeRay ray = new TreeRay().set(halfMaxX + halfMinX, halfMaxY + halfMinY, halfMaxZ + halfMinZ, direction, maximumT);
        sweep(ex, ey, ez, ray, tester);
    }

    /**
     * Sweeps a box with half extents (ex, ey, ez) along a prepared ray whose origin is the box center. The ray's maximum
     * t is shared with the tester (and survives the call), so one ray can be swept through several trees like bepu's
     * {@code BroadPhase.Sweep} does.
     */
    public void sweep(float ex, float ey, float ez, TreeRay ray, SweepLeafTester tester) {
        if (leafCount == 0)
            return;
        if (leafCount == 1) {
            if (sweepIntersectsSlot(0, ex, ey, ez, ray))
                tester.testLeaf(0, ray.maximumT);
            return;
        }
        int stackEnd = 0;
        int nodeIndex = 0;
        TraversalStacks stacks = TraversalStacks.get();
        int[] stack = stacks.acquire();
        try {
            while (true) {
                if (nodeIndex < 0) {
                    tester.testLeaf(encode(nodeIndex), ray.maximumT);
                    if (stackEnd == 0)
                        break;
                    nodeIndex = stack[--stackEnd];
                } else {
                    int slotA = nodeIndex * 2, slotB = slotA + 1;
                    boolean aIntersected = sweepIntersectsSlot(slotA, ex, ey, ez, ray);
                    float tA = ray.t;
                    boolean bIntersected = sweepIntersectsSlot(slotB, ex, ey, ez, ray);
                    float tB = ray.t;
                    if (aIntersected) {
                        if (bIntersected) {
                            // Visit the earlier intersection first.
                            if (stackEnd == stack.length)
                                stack = Arrays.copyOf(stack, stack.length * 2);
                            if (tA < tB) {
                                nodeIndex = childIndex[slotA];
                                stack[stackEnd++] = childIndex[slotB];
                            } else {
                                nodeIndex = childIndex[slotB];
                                stack[stackEnd++] = childIndex[slotA];
                            }
                        } else {
                            nodeIndex = childIndex[slotA];
                        }
                    } else if (bIntersected) {
                        nodeIndex = childIndex[slotB];
                    } else {
                        if (stackEnd == 0)
                            break;
                        nodeIndex = stack[--stackEnd];
                    }
                }
            }
        } finally {
            stacks.release(stack);
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Binned build, refinement and cache optimizing refit (Tree_BinnedBuilder.cs, Tree_Refine2.cs, Tree_Refit2.cs)
    // ---------------------------------------------------------------------------------------------------------------

    private BinnedBuilder builder;

    private BinnedBuilder builder() {
        if (builder == null)
            builder = new BinnedBuilder();
        return builder;
    }

    /**
     * Replaces the tree's contents with a binned build over {@code count} leaves, leaf {@code i} having the bounds
     * {@code leafBounds[i * 6 .. i * 6 + 5]} (min xyz, max xyz). Port of bepu's {@code Tree.BinnedBuild} as used by
     * {@code Mesh} and {@code BigCompound} (single threaded, default tuning), giving the same topology as bepu.
     */
    public void binnedBuild(float[] leafBounds, int count) {
        if (count < 0 || leafBounds.length < count * 6)
            throw new IllegalArgumentException("The bounds array must hold six floats per leaf.");
        leafCount = 0;
        initializeRoot();
        if (count == 0)
            return;
        resize(Math.max(leaves.length, count));
        leafCount = count;
        nodeCount = Math.max(1, count - 1);
        BinnedBuilder b = builder();
        b.ensureSubtreeCapacity(count);
        System.arraycopy(leafBounds, 0, b.subtreeBounds, 0, count * 6);
        for (int i = 0; i < count; ++i) {
            b.subtreeIndices[i] = encode(i);
            b.subtreeLeafCounts[i] = 1;
        }
        b.targetBounds = bounds;
        b.targetChildIndices = childIndex;
        b.targetChildLeafCounts = childLeafCount;
        b.targetParents = parents;
        b.targetIndexInParent = indexInParent;
        b.targetLeaves = leaves;
        b.build(count);
        releaseBuilderTargets(b);
    }

    private static void releaseBuilderTargets(BinnedBuilder b) {
        b.targetBounds = null;
        b.targetChildIndices = null;
        b.targetChildLeafCounts = null;
        b.targetParents = null;
        b.targetIndexInParent = null;
        b.targetLeaves = null;
    }

    /** Marks internal nodes handed to a root refinement as fixed subtrees (bepu's flagForRootRefinementSubtree). */
    private static final int FLAG_FOR_ROOT_REFINEMENT_SUBTREE = 1 << 30;

    // Refinement scratch, reused between calls.
    private int[] subtreeRefinementTargets = new int[0];
    private int subtreeRefinementTargetCount;
    private int[] refinementNodeIndices = new int[0];
    private int refinementNodeCount;
    private float[] refinementBounds = new float[0];
    private int[] refinementChildIndex = new int[0];
    private int[] refinementChildLeafCount = new int[0];
    private int[] refinementStack = new int[0];
    private int[] refinementStackBudgets = new int[0];
    private int[] heapIndices = new int[0];
    private float[] heapCosts = new float[0];
    private int heapCount;
    private int refinementSubtreeCount;
    private int findStartIndex;

    /**
     * Incrementally improves the tree. Port of bepu's single threaded {@code Tree.Refine2}: optionally rebuilds a
     * treelet of about {@code rootRefinementSize} subtrees at the root, then rebuilds up to
     * {@code subtreeRefinementCount} subtrees of about {@code subtreeRefinementSize} leaves, walking the leaves from
     * {@code subtreeRefinementStartIndex} so successive calls cover the whole tree. Leaf indices never change.
     *
     * @return the start index for the next call (bepu's {@code ref subtreeRefinementStartIndex})
     */
    public int refine2(int rootRefinementSize, int subtreeRefinementStartIndex, int subtreeRefinementCount, int subtreeRefinementSize, boolean usePriorityQueue) {
        if (leafCount <= 2)
            return subtreeRefinementStartIndex;
        rootRefinementSize = Math.min(rootRefinementSize, leafCount);
        subtreeRefinementSize = Math.min(subtreeRefinementSize, leafCount);
        subtreeRefinementCount = Math.max(0, subtreeRefinementCount);
        if (subtreeRefinementTargets.length < subtreeRefinementCount)
            subtreeRefinementTargets = new int[subtreeRefinementCount];
        subtreeRefinementTargetCount = 0;
        int nextStartIndex = findSubtreeRefinementTargets(subtreeRefinementSize, subtreeRefinementCount, subtreeRefinementStartIndex);

        int scratchNodeCapacity = Math.max(Math.max(rootRefinementSize, subtreeRefinementSize), 2);
        ensureRefinementScratch(scratchNodeCapacity);
        BinnedBuilder b = builder();
        if (rootRefinementSize > 0) {
            b.ensureSubtreeCapacity(rootRefinementSize + 1);
            refinementNodeCount = 0;
            refinementSubtreeCount = 0;
            if (usePriorityQueue)
                collectSubtreesForRootRefinementWithPriorityQueue(rootRefinementSize, subtreeRefinementSize);
            else
                collectSubtreesForRootRefinement(rootRefinementSize, subtreeRefinementSize);
            assert refinementNodeCount == refinementSubtreeCount - 1;
            buildRefinement(b, refinementSubtreeCount);
            reifyRefinement(true);
        }
        b.ensureSubtreeCapacity(subtreeRefinementSize);
        for (int i = 0; i < subtreeRefinementTargetCount; ++i) {
            refinementNodeCount = 0;
            refinementSubtreeCount = 0;
            collectSubtreesForSubtreeRefinement(subtreeRefinementTargets[i]);
            buildRefinement(b, refinementSubtreeCount);
            reifyRefinement(false);
        }
        return nextStartIndex;
    }

    private void ensureRefinementScratch(int nodeCapacity) {
        if (refinementNodeIndices.length < nodeCapacity + 1) {
            int n = nodeCapacity + 1;
            refinementNodeIndices = Arrays.copyOf(refinementNodeIndices, n);
            refinementBounds = new float[n * 12];
            refinementChildIndex = new int[n * 2];
            refinementChildLeafCount = new int[n * 2];
            refinementStack = new int[n + 1];
            refinementStackBudgets = new int[n + 1];
            heapIndices = new int[n + 2];
            heapCosts = new float[n + 2];
        }
    }

    private void buildRefinement(BinnedBuilder b, int subtreeCount) {
        b.targetBounds = refinementBounds;
        b.targetChildIndices = refinementChildIndex;
        b.targetChildLeafCounts = refinementChildLeafCount;
        b.targetParents = null;
        b.targetIndexInParent = null;
        b.targetLeaves = null;
        b.build(subtreeCount);
        releaseBuilderTargets(b);
    }

    /** Appends a slot of this tree to the builder's subtrees, optionally flagging it as a fixed subtree. */
    private void addRefinementSubtree(int slot, boolean flag) {
        BinnedBuilder b = builder;
        int i = refinementSubtreeCount++;
        b.ensureSubtreeCapacity(refinementSubtreeCount);
        System.arraycopy(bounds, slot * 6, b.subtreeBounds, i * 6, 6);
        b.subtreeIndices[i] = flag ? childIndex[slot] | FLAG_FOR_ROOT_REFINEMENT_SUBTREE : childIndex[slot];
        b.subtreeLeafCounts[i] = childLeafCount[slot];
    }

    private void addRefinementNode(int nodeIndex) {
        if (refinementNodeCount == refinementNodeIndices.length)
            ensureRefinementScratch(refinementNodeIndices.length * 2);
        refinementNodeIndices[refinementNodeCount++] = nodeIndex;
    }

    /**
     * Writes the refinement's nodes back to their real indices, remapping internal children from refinement space and
     * updating leaf and parent references (ReifyRootRefinement / ReifySubtreeRefinement).
     */
    private void reifyRefinement(boolean rootRefinement) {
        int[] nodeIndices = refinementNodeIndices;
        for (int i = 0; i < refinementNodeCount; ++i) {
            int realNodeIndex = nodeIndices[i];
            for (int c = 0; c < 2; ++c) {
                int index = refinementChildIndex[i * 2 + c];
                if (index < 0) {
                    leaves[encode(index)] = packLeaf(realNodeIndex, c);
                } else {
                    if (!rootRefinement || index < FLAG_FOR_ROOT_REFINEMENT_SUBTREE)
                        index = nodeIndices[index];
                    else
                        index &= ~FLAG_FOR_ROOT_REFINEMENT_SUBTREE;
                    parents[index] = realNodeIndex;
                    indexInParent[index] = c;
                }
                int slot = realNodeIndex * 2 + c;
                System.arraycopy(refinementBounds, (i * 2 + c) * 6, bounds, slot * 6, 6);
                childIndex[slot] = index;
                childLeafCount[slot] = refinementChildLeafCount[i * 2 + c];
            }
        }
    }

    private int findSubtreeRefinementTargets(int subtreeRefinementSize, int targetCount, int startIndex) {
        // The start index can be out of range if the tree changed since the last call; wrap it.
        if (startIndex >= leafCount || startIndex < 0)
            startIndex = 0;
        int initialStart = startIndex;
        findStartIndex = startIndex;
        findSubtreeRefinementTargets(0, 0, subtreeRefinementSize, targetCount, leafCount);
        if (findStartIndex >= leafCount && subtreeRefinementTargetCount < targetCount) {
            // Hit the end of the tree; wrap around and continue up to where this call started.
            findStartIndex = 0;
            findSubtreeRefinementTargets(0, 0, subtreeRefinementSize, targetCount, initialStart);
        }
        return findStartIndex;
    }

    private void findSubtreeRefinementTargets(int nodeIndex, int leftLeafCount, int subtreeRefinementSize, int targetCount, int endIndex) {
        if (findStartIndex >= endIndex || subtreeRefinementTargetCount == targetCount)
            return;
        int slotA = nodeIndex * 2, slotB = slotA + 1;
        int midpoint = leftLeafCount + childLeafCount[slotA];
        if (findStartIndex < midpoint) {
            if (childLeafCount[slotA] <= subtreeRefinementSize) {
                // Only subtrees that could be meaningfully refined are targets.
                if (childLeafCount[slotA] > 2)
                    subtreeRefinementTargets[subtreeRefinementTargetCount++] = childIndex[slotA];
                findStartIndex += childLeafCount[slotA];
            } else {
                findSubtreeRefinementTargets(childIndex[slotA], leftLeafCount, subtreeRefinementSize, targetCount, endIndex);
            }
        }
        if (findStartIndex >= endIndex || subtreeRefinementTargetCount == targetCount)
            return;
        if (findStartIndex >= midpoint) {
            if (childLeafCount[slotB] <= subtreeRefinementSize) {
                if (childLeafCount[slotB] > 2)
                    subtreeRefinementTargets[subtreeRefinementTargetCount++] = childIndex[slotB];
                findStartIndex += childLeafCount[slotB];
            } else {
                findSubtreeRefinementTargets(childIndex[slotB], leftLeafCount + childLeafCount[slotA], subtreeRefinementSize, targetCount, endIndex);
            }
        }
    }

    private boolean isSubtreeRefinementTarget(int slot, int parentTotalLeafCount, int subtreeRefinementSize) {
        if (childLeafCount[slot] <= subtreeRefinementSize && parentTotalLeafCount > subtreeRefinementSize) {
            int index = childIndex[slot];
            for (int i = 0; i < subtreeRefinementTargetCount; ++i)
                if (subtreeRefinementTargets[i] == index)
                    return true;
        }
        return false;
    }

    /** Budgeted depth first collection (bepu's CollectSubtreesForRootRefinement). */
    private void collectSubtreesForRootRefinement(int rootRefinementSize, int subtreeRefinementSize) {
        int stackCount = 0;
        refinementStack[stackCount] = 0;
        refinementStackBudgets[stackCount++] = rootRefinementSize;
        while (stackCount > 0) {
            --stackCount;
            int nodeIndex = refinementStack[stackCount];
            int budget = refinementStackBudgets[stackCount];
            addRefinementNode(nodeIndex);
            int slotA = nodeIndex * 2, slotB = slotA + 1;
            int leafCountA = childLeafCount[slotA], leafCountB = childLeafCount[slotB];
            int nodeTotalLeafCount = leafCountA + leafCountB;
            int lowerBudget = Math.min((budget + 1) / 2, Math.min(leafCountA, leafCountB));
            int higherBudget = budget - lowerBudget;
            boolean useSmallerForA = lowerBudget == leafCountA;
            int budgetA = useSmallerForA ? lowerBudget : higherBudget;
            int budgetB = useSmallerForA ? higherBudget : lowerBudget;
            stackCount = tryPushChildForRootRefinement(subtreeRefinementSize, nodeTotalLeafCount, budgetB, slotB, stackCount);
            stackCount = tryPushChildForRootRefinement(subtreeRefinementSize, nodeTotalLeafCount, budgetA, slotA, stackCount);
        }
    }

    private int tryPushChildForRootRefinement(int subtreeRefinementSize, int nodeTotalLeafCount, int budget, int slot, int stackCount) {
        if (budget == 1 || isSubtreeRefinementTarget(slot, nodeTotalLeafCount, subtreeRefinementSize)) {
            // Out of budget (or a leaf), or a subtree refinement target: the root refinement treats it as a fixed subtree.
            addRefinementSubtree(slot, true);
        } else {
            if (stackCount == refinementStack.length) {
                refinementStack = Arrays.copyOf(refinementStack, stackCount * 2);
                refinementStackBudgets = Arrays.copyOf(refinementStackBudgets, stackCount * 2);
            }
            refinementStack[stackCount] = childIndex[slot];
            refinementStackBudgets[stackCount++] = budget;
        }
        return stackCount;
    }

    /** Greedy collection expanding the most expensive node first (bepu's CollectSubtreesForRootRefinementWithPriorityQueue). */
    private void collectSubtreesForRootRefinementWithPriorityQueue(int rootRefinementSize, int subtreeRefinementSize) {
        heapCount = 0;
        heapInsert(0, 0);
        while (heapCount > 0 && heapCount + refinementSubtreeCount < rootRefinementSize) {
            int nodeIndex = heapPop();
            addRefinementNode(nodeIndex);
            int slotA = nodeIndex * 2, slotB = slotA + 1;
            int nodeTotalLeafCount = childLeafCount[slotA] + childLeafCount[slotB];
            tryPushChildForRootRefinement2(subtreeRefinementSize, nodeTotalLeafCount, slotB);
            tryPushChildForRootRefinement2(subtreeRefinementSize, nodeTotalLeafCount, slotA);
        }
        // Nodes still in the heap become fixed subtrees, in heap array order.
        for (int i = 0; i < heapCount; ++i) {
            int nodeIndex = heapIndices[i];
            assert parents[nodeIndex] >= 0 : "The root should never be in the heap after the traversal.";
            addRefinementSubtree(parents[nodeIndex] * 2 + indexInParent[nodeIndex], true);
        }
    }

    private void tryPushChildForRootRefinement2(int subtreeRefinementSize, int nodeTotalLeafCount, int slot) {
        if (childIndex[slot] < 0) {
            addRefinementSubtree(slot, false);
        } else if (isSubtreeRefinementTarget(slot, nodeTotalLeafCount, subtreeRefinementSize)) {
            addRefinementSubtree(slot, true);
        } else {
            // Bigger nodes with more leaves are more profitable targets in expectation.
            heapInsert(childIndex[slot], slotMetric(slot) * childLeafCount[slot]);
        }
    }

    /** Max heap on cost; port of bepu's Tree.BinaryHeap.Insert. */
    private void heapInsert(int indexToInsert, float cost) {
        if (heapCount == heapIndices.length) {
            heapIndices = Arrays.copyOf(heapIndices, heapCount * 2);
            heapCosts = Arrays.copyOf(heapCosts, heapCount * 2);
        }
        int index = heapCount++;
        while (index > 0) {
            int parentIndex = (index - 1) >> 1;
            if (heapCosts[parentIndex] < cost) {
                heapIndices[index] = heapIndices[parentIndex];
                heapCosts[index] = heapCosts[parentIndex];
                index = parentIndex;
            } else {
                break;
            }
        }
        heapIndices[index] = indexToInsert;
        heapCosts[index] = cost;
    }

    /** Port of bepu's Tree.BinaryHeap.Pop; returns the popped node index. */
    private int heapPop() {
        int popped = heapIndices[0];
        --heapCount;
        float cost = heapCosts[heapCount];
        int index = 0;
        while (true) {
            int childIndexA = (index << 1) + 1;
            int childIndexB = (index << 1) + 2;
            if (childIndexB < heapCount) {
                if (heapCosts[childIndexA] > heapCosts[childIndexB]) {
                    if (cost > heapCosts[childIndexA])
                        break;
                    heapIndices[index] = heapIndices[childIndexA];
                    heapCosts[index] = heapCosts[childIndexA];
                    index = childIndexA;
                } else {
                    if (cost > heapCosts[childIndexB])
                        break;
                    heapIndices[index] = heapIndices[childIndexB];
                    heapCosts[index] = heapCosts[childIndexB];
                    index = childIndexB;
                }
            } else if (childIndexA < heapCount) {
                if (cost > heapCosts[childIndexA])
                    break;
                heapIndices[index] = heapIndices[childIndexA];
                heapCosts[index] = heapCosts[childIndexA];
                index = childIndexA;
            } else {
                break;
            }
        }
        heapIndices[index] = heapIndices[heapCount];
        heapCosts[index] = heapCosts[heapCount];
        return popped;
    }

    /** Collects every node and leaf below a subtree refinement target (bepu's CollectSubtreesForSubtreeRefinement). */
    private void collectSubtreesForSubtreeRefinement(int targetRootNodeIndex) {
        int stackCount = 0;
        refinementStack[stackCount++] = targetRootNodeIndex;
        while (stackCount > 0) {
            int nodeIndex = refinementStack[--stackCount];
            addRefinementNode(nodeIndex);
            int slotA = nodeIndex * 2, slotB = slotA + 1;
            if (refinementStack.length < stackCount + 2)
                refinementStack = Arrays.copyOf(refinementStack, (stackCount + 2) * 2);
            if (childIndex[slotB] >= 0)
                refinementStack[stackCount++] = childIndex[slotB];
            else
                addRefinementSubtree(slotB, false);
            if (childIndex[slotA] >= 0)
                refinementStack[stackCount++] = childIndex[slotA];
            else
                addRefinementSubtree(slotA, false);
        }
    }

    private float[] sourceBounds = new float[0];
    private int[] sourceChildIndex = new int[0];
    private int[] sourceChildLeafCount = new int[0];

    /**
     * Refits every internal node while rewriting the nodes in depth first order, so a node's A child immediately follows
     * it in memory. Port of bepu's {@code Refit2WithCacheOptimization}; leaf indices are unchanged.
     */
    public void refit2WithCacheOptimization() {
        if (leafCount <= 2)
            return;
        if (sourceChildIndex.length < nodeCount * 2) {
            sourceBounds = new float[bounds.length];
            sourceChildIndex = new int[childIndex.length];
            sourceChildLeafCount = new int[childLeafCount.length];
        }
        System.arraycopy(bounds, 0, sourceBounds, 0, nodeCount * 12);
        System.arraycopy(childIndex, 0, sourceChildIndex, 0, nodeCount * 2);
        System.arraycopy(childLeafCount, 0, sourceChildLeafCount, 0, nodeCount * 2);
        refit2WithCacheOptimization(0, 0, -1, -1);
    }

    private void refit2WithCacheOptimization(int sourceNodeIndex, int targetNodeIndex, int parentIndex, int childIndexInParent) {
        parents[targetNodeIndex] = parentIndex;
        indexInParent[targetNodeIndex] = childIndexInParent;
        int sourceSlotA = sourceNodeIndex * 2;
        int targetSlotA = targetNodeIndex * 2;
        for (int c = 0; c < 2; ++c) {
            int sourceSlot = sourceSlotA + c, targetSlot = targetSlotA + c;
            int sourceChild = sourceChildIndex[sourceSlot];
            if (sourceChild >= 0) {
                int targetChild = c == 0 ? targetNodeIndex + 1 : targetNodeIndex + sourceChildLeafCount[sourceSlotA];
                childIndex[targetSlot] = targetChild;
                childLeafCount[targetSlot] = sourceChildLeafCount[sourceSlot];
                refit2WithCacheOptimization(sourceChild, targetChild, targetNodeIndex, c);
                mergeNodeChildrenInto(targetChild, targetSlot);
            } else {
                System.arraycopy(sourceBounds, sourceSlot * 6, bounds, targetSlot * 6, 6);
                childIndex[targetSlot] = sourceChild;
                childLeafCount[targetSlot] = sourceChildLeafCount[sourceSlot];
                leaves[encode(sourceChild)] = packLeaf(targetNodeIndex, c);
            }
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Diagnostics
    // ---------------------------------------------------------------------------------------------------------------

    /** Validates structural invariants; throws IllegalStateException on failure. Intended for tests. */
    public void validate() {
        if (leafCount == 0)
            return;
        if (parents[0] != -1)
            throw new IllegalStateException("Root must have no parent.");
        if (leafCount == 1) {
            if (childIndex[0] != encode(0) || leaves[0] != packLeaf(0, 0))
                throw new IllegalStateException("Single leaf tree malformed.");
            return;
        }
        if (nodeCount != leafCount - 1)
            throw new IllegalStateException("Node count " + nodeCount + " should be leaf count - 1 = " + (leafCount - 1));
        int found = validateNode(0, -1, -1);
        if (found != leafCount)
            throw new IllegalStateException("Found " + found + " leaves, expected " + leafCount);
    }

    private int validateNode(int nodeIndex, int expectedParent, int expectedIndexInParent) {
        if (parents[nodeIndex] != expectedParent || indexInParent[nodeIndex] != expectedIndexInParent)
            throw new IllegalStateException("Bad parent pointer for node " + nodeIndex);
        int total = 0;
        for (int c = 0; c < 2; ++c) {
            int slot = nodeIndex * 2 + c;
            int child = childIndex[slot];
            int count;
            if (child < 0) {
                int leafIndex = encode(child);
                if (leafIndex >= leafCount)
                    throw new IllegalStateException("Leaf index out of range.");
                if (leaves[leafIndex] != packLeaf(nodeIndex, c))
                    throw new IllegalStateException("Leaf " + leafIndex + " back pointer is wrong.");
                count = 1;
            } else {
                if (child >= nodeCount)
                    throw new IllegalStateException("Child node index out of range.");
                count = validateNode(child, nodeIndex, c);
                // Bounds must contain child bounds.
                int cb = child * 12;
                int sb = slot * 6;
                for (int k = 0; k < 3; ++k) {
                    float childMin = Math.min(bounds[cb + k], bounds[cb + 6 + k]);
                    float childMax = Math.max(bounds[cb + 3 + k], bounds[cb + 9 + k]);
                    if (bounds[sb + k] > childMin || bounds[sb + 3 + k] < childMax)
                        throw new IllegalStateException("Node bounds don't contain children.");
                }
            }
            if (childLeafCount[slot] != count)
                throw new IllegalStateException("Leaf count mismatch at node " + nodeIndex + " child " + c);
            total += count;
        }
        return total;
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Serialization (port of Tree.Serialize / GetSerializedByteCount / Tree(Span<byte>, BufferPool))
    // ---------------------------------------------------------------------------------------------------------------

    /** Bytes per leaf, node and metanode in bepu's layout. */
    private static final int LEAF_BYTES = 4, NODE_BYTES = 64, METANODE_BYTES = 12;

    /** Number of bytes {@link #serialize(ByteBuffer)} writes. */
    public int getSerializedByteCount() {
        return 4 + LEAF_BYTES * leafCount + (NODE_BYTES + METANODE_BYTES) * nodeCount;
    }

    /**
     * Writes the tree in bepu's format at the buffer's position (advancing it), little endian whatever the buffer's
     * byte order: the leaf count, the packed leaves, the nodes (per child: min, index, max, leaf count) and the
     * metanodes (parent, index in parent, a zero refine flag). Unused child slots of the root of a tree with fewer
     * than two leaves are written as zeros.
     */
    public void serialize(ByteBuffer target) {
        int required = getSerializedByteCount();
        if (target.remaining() < required)
            throw new IllegalArgumentException("Target has " + target.remaining() + " bytes left; the tree needs " + required + ".");
        ByteBuffer out = target.slice().order(ByteOrder.LITTLE_ENDIAN);
        out.putInt(leafCount);
        for (int i = 0; i < leafCount; ++i)
            out.putInt(leaves[i]);
        for (int n = 0; n < nodeCount; ++n) {
            for (int c = 0; c < 2; ++c) {
                int slot = n * 2 + c;
                // The root of a tree with fewer than two leaves has empty slots; bepu writes whatever memory held.
                boolean used = n > 0 || c < leafCount;
                int b = slot * 6;
                out.putFloat(used ? bounds[b] : 0).putFloat(used ? bounds[b + 1] : 0).putFloat(used ? bounds[b + 2] : 0);
                out.putInt(used ? childIndex[slot] : 0);
                out.putFloat(used ? bounds[b + 3] : 0).putFloat(used ? bounds[b + 4] : 0).putFloat(used ? bounds[b + 5] : 0);
                out.putInt(used ? childLeafCount[slot] : 0);
            }
        }
        for (int n = 0; n < nodeCount; ++n)
            out.putInt(parents[n]).putInt(indexInParent[n]).putInt(0);
        target.position(target.position() + required);
    }

    /** Serializes the tree into a new array (see {@link #serialize(ByteBuffer)}). */
    public byte[] serialize() {
        byte[] bytes = new byte[getSerializedByteCount()];
        serialize(ByteBuffer.wrap(bytes));
        return bytes;
    }

    /**
     * Loads a tree written by {@link #serialize(ByteBuffer)} or by bepu's {@code Tree.Serialize}, reading from the
     * buffer's position (and advancing it). Bepu's loader assumes leaf count - 1 nodes, which breaks trees with fewer
     * than two leaves (bepu always writes at least the root); this reads the root for those too, and rebuilds the
     * leaves of trees with two or fewer leaves from the root.
     */
    public static Tree deserialize(ByteBuffer source) {
        ByteBuffer in = source.slice().order(ByteOrder.LITTLE_ENDIAN);
        if (in.remaining() < 4)
            throw new IllegalArgumentException("Data is only " + in.remaining() + " bytes long; that's too small for even a header.");
        int leafCount = in.getInt();
        if (leafCount < 0)
            throw new IllegalArgumentException("Header has a negative leaf count (" + leafCount + ").");
        int nodeCount = Math.max(1, leafCount - 1);
        long required = 4 + (long) LEAF_BYTES * leafCount + (long) (NODE_BYTES + METANODE_BYTES) * nodeCount;
        if (source.remaining() < required)
            throw new IllegalArgumentException("Header suggested there were " + leafCount + " leaves, but there's not enough room in the data for that.");
        Tree tree = new Tree(Math.max(1, leafCount));
        for (int i = 0; i < leafCount; ++i)
            tree.leaves[i] = in.getInt();
        for (int n = 0; n < nodeCount; ++n) {
            for (int c = 0; c < 2; ++c) {
                int slot = n * 2 + c, b = slot * 6;
                tree.bounds[b] = in.getFloat();
                tree.bounds[b + 1] = in.getFloat();
                tree.bounds[b + 2] = in.getFloat();
                tree.childIndex[slot] = in.getInt();
                tree.bounds[b + 3] = in.getFloat();
                tree.bounds[b + 4] = in.getFloat();
                tree.bounds[b + 5] = in.getFloat();
                tree.childLeafCount[slot] = in.getInt();
            }
        }
        for (int n = 0; n < nodeCount; ++n) {
            tree.parents[n] = in.getInt();
            tree.indexInParent[n] = in.getInt();
            in.getInt(); // Refine flag / cost change: refinement scratch, not tree state.
        }
        tree.leafCount = leafCount;
        tree.nodeCount = nodeCount;
        // Bepu's binned build doesn't write the leaves of a tree with two or fewer leaves (so a two triangle mesh it
        // serialized says both leaves are the root's first child); rebuild them from the root.
        if (leafCount <= 2)
            for (int c = 0; c < leafCount; ++c)
                if (tree.childIndex[c] < 0)
                    tree.leaves[encode(tree.childIndex[c])] = packLeaf(0, c);
        source.position(source.position() + (int) required);
        return tree;
    }

    /** Loads a tree from an array (see {@link #deserialize(ByteBuffer)}). */
    public static Tree deserialize(byte[] data) {
        return deserialize(ByteBuffer.wrap(data));
    }
}
