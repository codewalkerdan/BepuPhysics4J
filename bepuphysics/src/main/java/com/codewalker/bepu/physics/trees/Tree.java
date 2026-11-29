package com.codewalker.bepu.physics.trees;

import com.codewalker.bepu.utilities.BoundingBox;
import com.codewalker.bepu.utilities.Vector3;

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
 * Not yet ported: binned builder, sweep builder, refinement/cache optimization, multithreaded queries, serialization.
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

    /** Adds a leaf with top-down rotations (bepu's default {@code Add}). Returns the leaf index. */
    public int add(BoundingBox box) {
        return add(box.min, box.max, true);
    }

    public int add(Vector3 min, Vector3 max) {
        return add(min, max, true);
    }

    public int addWithoutRefinement(Vector3 min, Vector3 max) {
        return add(min, max, false);
    }

    private int add(Vector3 min, Vector3 max, boolean rotateTopDown) {
        if (leaves.length == leafCount) {
            resize(Math.max(leafCount * 2, leafCount + 1));
        }
        if (leafCount < 2) {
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
        int newLeafIndex = addLeaf(newNodeIndex, 0);
        while (true) {
            if (rotateTopDown)
                tryRotateNode(nodeIndex);
            int slotA = nodeIndex * 2, slotB = slotA + 1;
            int a = slotA * 6, b = slotB * 6;
            float aMinX = Math.min(min.x, bounds[a]), aMinY = Math.min(min.y, bounds[a + 1]), aMinZ = Math.min(min.z, bounds[a + 2]);
            float aMaxX = Math.max(max.x, bounds[a + 3]), aMaxY = Math.max(max.y, bounds[a + 4]), aMaxZ = Math.max(max.z, bounds[a + 5]);
            float bMinX = Math.min(min.x, bounds[b]), bMinY = Math.min(min.y, bounds[b + 1]), bMinZ = Math.min(min.z, bounds[b + 2]);
            float bMaxX = Math.max(max.x, bounds[b + 3]), bMaxY = Math.max(max.y, bounds[b + 4]), bMaxZ = Math.max(max.z, bounds[b + 5]);
            float increaseA = metric(aMinX, aMinY, aMinZ, aMaxX, aMaxY, aMaxZ) - slotMetric(slotA);
            float increaseB = metric(bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ) - slotMetric(slotB);
            boolean useA = increaseA == increaseB ? childLeafCount[slotA] < childLeafCount[slotB] : increaseA < increaseB;
            int chosenSlot = useA ? slotA : slotB;
            if (childLeafCount[chosenSlot] == 1) {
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

    private final float[] rotationScratch = new float[6];

    private void tryRotateNode(int rotationRootIndex) {
        int rootA = rotationRootIndex * 2, rootB = rootA + 1;
        float costA = slotMetric(rootA);
        float costB = slotMetric(rootB);
        float leftRotationCostChange = 0;
        boolean leftUsesA = false;
        float rightRotationCostChange = 0;
        boolean rightUsesA = false;
        if (childIndex[rootA] >= 0) {
            int aNode = childIndex[rootA];
            float costAAB = mergedSlotMetric(aNode * 2, rootB);
            float costABB = mergedSlotMetric(aNode * 2 + 1, rootB);
            rightUsesA = costAAB < costABB;
            rightRotationCostChange = Math.min(costAAB, costABB) - costA;
        }
        if (childIndex[rootB] >= 0) {
            int bNode = childIndex[rootB];
            float costBAB = mergedSlotMetric(rootA, bNode * 2);
            float costBBB = mergedSlotMetric(rootA, bNode * 2 + 1);
            leftUsesA = costBAB < costBBB;
            leftRotationCostChange = Math.min(costBAB, costBBB) - costB;
        }
        if (Math.min(leftRotationCostChange, rightRotationCostChange) < 0) {
            if (leftRotationCostChange < rightRotationCostChange) {
                int nodeToReplace = childIndex[rootB];
                int replaceA = nodeToReplace * 2, replaceB = replaceA + 1;
                // Save children of the node to replace.
                int upSlot = leftUsesA ? replaceB : replaceA;
                int leftSlot = leftUsesA ? replaceA : replaceB;
                float[] upBounds = rotationScratch;
                System.arraycopy(bounds, upSlot * 6, upBounds, 0, 6);
                int upIndex = childIndex[upSlot], upLeafCount = childLeafCount[upSlot];
                float lMinX = bounds[leftSlot * 6], lMinY = bounds[leftSlot * 6 + 1], lMinZ = bounds[leftSlot * 6 + 2];
                float lMaxX = bounds[leftSlot * 6 + 3], lMaxY = bounds[leftSlot * 6 + 4], lMaxZ = bounds[leftSlot * 6 + 5];
                int leftIndex = childIndex[leftSlot], leftLeafCount = childLeafCount[leftSlot];

                copySlot(rootA, replaceA);
                setSlotBounds(replaceB, lMinX, lMinY, lMinZ, lMaxX, lMaxY, lMaxZ);
                childIndex[replaceB] = leftIndex;
                childLeafCount[replaceB] = leftLeafCount;
                mergeNodeChildrenInto(nodeToReplace, rootA);
                childIndex[rootA] = nodeToReplace;
                childLeafCount[rootA] = childLeafCount[replaceA] + childLeafCount[replaceB];
                System.arraycopy(upBounds, 0, bounds, rootB * 6, 6);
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
                int rightSlot = rightUsesA ? replaceA : replaceB;
                float[] upBounds = rotationScratch;
                System.arraycopy(bounds, upSlot * 6, upBounds, 0, 6);
                int upIndex = childIndex[upSlot], upLeafCount = childLeafCount[upSlot];
                float rMinX = bounds[rightSlot * 6], rMinY = bounds[rightSlot * 6 + 1], rMinZ = bounds[rightSlot * 6 + 2];
                float rMaxX = bounds[rightSlot * 6 + 3], rMaxY = bounds[rightSlot * 6 + 4], rMaxZ = bounds[rightSlot * 6 + 5];
                int rightIndex = childIndex[rightSlot], rightLeafCount = childLeafCount[rightSlot];

                setSlotBounds(replaceA, rMinX, rMinY, rMinZ, rMaxX, rMaxY, rMaxZ);
                childIndex[replaceA] = rightIndex;
                childLeafCount[replaceA] = rightLeafCount;
                copySlot(rootB, replaceB);
                mergeNodeChildrenInto(nodeToReplace, rootB);
                childIndex[rootB] = nodeToReplace;
                childLeafCount[rootB] = childLeafCount[replaceA] + childLeafCount[replaceB];
                System.arraycopy(upBounds, 0, bounds, rootA * 6, 6);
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
    // Volume and ray queries
    // ---------------------------------------------------------------------------------------------------------------

    /** Receives leaf indices. */
    @FunctionalInterface
    public interface LeafEnumerator {
        void loopBody(int leafIndex);
    }

    private int[] queryStack = new int[64];

    /** Reports every leaf whose bounds overlap the given bounds. Not reentrant. */
    public void getOverlaps(Vector3 min, Vector3 max, LeafEnumerator enumerator) {
        if (leafCount == 0)
            return;
        float minX = min.x, minY = min.y, minZ = min.z, maxX = max.x, maxY = max.y, maxZ = max.z;
        if (leafCount == 1) {
            if (slotIntersects(0, minX, minY, minZ, maxX, maxY, maxZ))
                enumerator.loopBody(0);
            return;
        }
        int stackCount = 0;
        int[] stack = queryStack;
        stack[stackCount++] = 0;
        while (stackCount > 0) {
            int nodeIndex = stack[--stackCount];
            for (int c = 0; c < 2; ++c) {
                int slot = nodeIndex * 2 + c;
                if (slotIntersects(slot, minX, minY, minZ, maxX, maxY, maxZ)) {
                    int child = childIndex[slot];
                    if (child < 0) {
                        enumerator.loopBody(encode(child));
                    } else {
                        if (stackCount == stack.length) {
                            stack = queryStack = Arrays.copyOf(stack, stack.length * 2);
                        }
                        stack[stackCount++] = child;
                    }
                }
            }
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
        int[] stack = new int[Math.max(16, 2 * (32 - Integer.numberOfLeadingZeros(leafCount)) + 8)];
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
                            stack = Arrays.copyOf(stack, stack.length * 2);
                        stack[stackCount++] = child;
                    }
                }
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
}
