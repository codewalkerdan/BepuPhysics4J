package com.codewalker.bepu.physics.trees;

import java.util.Arrays;

/**
 * Single threaded port of bepu's binned tree builder (Tree_BinnedBuilder.cs: {@code BinnedBuild}, {@code BinnedBuildNode},
 * {@code MicroSweepForBinnedBuilder} and the degeneracy fallbacks).
 * <p>
 * The builder reads {@code count} subtrees from the struct-of-arrays inputs {@link #subtreeBounds} (six floats each: min
 * xyz, max xyz), {@link #subtreeIndices} (node index, or encoded leaf index if negative) and {@link #subtreeLeafCounts},
 * reorders them in place, and writes {@code count - 1} nodes depth first into the target arrays, which use the
 * {@link Tree} slot layout. Parent pointers and leaf references are written only when {@link #targetParents} and
 * {@link #targetLeaves} are set (a full build); refinements leave them null and fix them up afterwards, like bepu's
 * {@code LeavesHandledInPostPass}.
 * <p>
 * Matches bepu's single threaded path exactly, including the AVX era behavior: microsweeps use a stable counting sort
 * (bepu's {@code VectorCountingSort}) and nodes are partitioned in place (the single threaded build never uses the pong
 * buffer). Equal inputs therefore give the same topology and child order as bepu.
 */
final class BinnedBuilder {
    static final int DEFAULT_MINIMUM_BIN_COUNT = 16;
    static final int DEFAULT_MAXIMUM_BIN_COUNT = 64;
    static final float DEFAULT_LEAF_TO_BIN_MULTIPLIER = 1 / 16f;
    static final int DEFAULT_MICROSWEEP_THRESHOLD = 64;

    int minimumBinCount = DEFAULT_MINIMUM_BIN_COUNT;
    int maximumBinCount = DEFAULT_MAXIMUM_BIN_COUNT;
    float leafToBinMultiplier = DEFAULT_LEAF_TO_BIN_MULTIPLIER;
    int microsweepThreshold = DEFAULT_MICROSWEEP_THRESHOLD;

    float[] subtreeBounds = new float[0];
    int[] subtreeIndices = new int[0];
    int[] subtreeLeafCounts = new int[0];

    float[] targetBounds;
    int[] targetChildIndices;
    int[] targetChildLeafCounts;
    int[] targetParents;
    int[] targetIndexInParent;
    int[] targetLeaves;

    // Bins (also reused by microsweeps, like bepu).
    private float[] binBounds = new float[0], binCentroidBounds = new float[0], binBoundsScan = new float[0], binCentroidBoundsScan = new float[0];
    private int[] binLeafCounts = new int[0];
    private float[] keys = new float[0];
    private int[] targetIndices = new int[0];
    private float[] cacheBounds = new float[0];
    private int[] cacheIndices = new int[0], cacheLeafCounts = new int[0];
    /** Bounds of the A and B children handed to {@link #buildNode}. */
    private final float[] pair = new float[12];
    private int builtA, builtB;

    void ensureSubtreeCapacity(int count) {
        if (subtreeIndices.length < count) {
            int capacity = Math.max(count, subtreeIndices.length * 2);
            subtreeBounds = Arrays.copyOf(subtreeBounds, capacity * 6);
            subtreeIndices = Arrays.copyOf(subtreeIndices, capacity);
            subtreeLeafCounts = Arrays.copyOf(subtreeLeafCounts, capacity);
        }
    }

    void setSubtree(int i, float minX, float minY, float minZ, float maxX, float maxY, float maxZ, int index, int leafCount) {
        int b = i * 6;
        subtreeBounds[b] = minX;
        subtreeBounds[b + 1] = minY;
        subtreeBounds[b + 2] = minZ;
        subtreeBounds[b + 3] = maxX;
        subtreeBounds[b + 4] = maxY;
        subtreeBounds[b + 5] = maxZ;
        subtreeIndices[i] = index;
        subtreeLeafCounts[i] = leafCount;
    }

    /** Port of the static {@code Tree.BinnedBuild} (single threaded). */
    void build(int count) {
        if (count <= 2) {
            // All subtrees fit in the root, which may be partial.
            writeSlotFromSubtree(0, 0);
            if (count == 2) {
                writeSlotFromSubtree(1, 1);
            } else {
                Arrays.fill(targetBounds, 6, 12, 0);
                targetChildIndices[1] = 0;
                targetChildLeafCounts[1] = 0;
            }
            if (targetParents != null) {
                targetParents[0] = -1;
                targetIndexInParent[0] = -1;
            }
            // Bepu leaves the leaves untouched here; writing them keeps a two leaf tree consistent.
            if (targetLeaves != null)
                for (int i = 0; i < count; ++i)
                    if (subtreeIndices[i] < 0)
                        targetLeaves[Tree.encode(subtreeIndices[i])] = Tree.packLeaf(0, i);
            return;
        }
        minimumBinCount = Math.max(2, minimumBinCount);
        maximumBinCount = Math.max(2, maximumBinCount);
        if (maximumBinCount > 255)
            throw new IllegalArgumentException("Maximum bin count must fit in a byte (maximum of 255).");
        ensureBinCapacity(Math.max(maximumBinCount, microsweepThreshold));
        binnedBuildNode(0, 0, count, -1, -1, 0, 0, 0, 0, 0, 0);
    }

    private void writeSlotFromSubtree(int subtree, int slot) {
        System.arraycopy(subtreeBounds, subtree * 6, targetBounds, slot * 6, 6);
        targetChildIndices[slot] = subtreeIndices[subtree];
        targetChildLeafCounts[slot] = subtreeLeafCounts[subtree];
    }

    private void ensureBinCapacity(int capacity) {
        if (binLeafCounts.length < capacity) {
            binBounds = new float[capacity * 6];
            binCentroidBounds = new float[capacity * 6];
            binBoundsScan = new float[capacity * 6];
            binCentroidBoundsScan = new float[capacity * 6];
            binLeafCounts = new int[capacity];
            keys = new float[capacity];
            targetIndices = new int[capacity];
            cacheBounds = new float[capacity * 6];
            cacheIndices = new int[capacity];
            cacheLeafCounts = new int[capacity];
        }
    }

    static float metric(float minX, float minY, float minZ, float maxX, float maxY, float maxZ) {
        float x = maxX - minX, y = maxY - minY, z = maxZ - minZ;
        return x * y + y * z + z * x;
    }

    private static float metric(float[] b, int o) {
        return metric(b[o], b[o + 1], b[o + 2], b[o + 3], b[o + 4], b[o + 5]);
    }

    private static void setEmpty(float[] b, int o) {
        b[o] = b[o + 1] = b[o + 2] = Float.MAX_VALUE;
        b[o + 3] = b[o + 4] = b[o + 5] = -Float.MAX_VALUE;
    }

    /** b[o] = merge(b[o], s[so]); mins and maxes as in Vector4.Min(bounds, accumulated). */
    private static void mergeInto(float[] b, int o, float[] s, int so) {
        b[o] = Math.min(s[so], b[o]);
        b[o + 1] = Math.min(s[so + 1], b[o + 1]);
        b[o + 2] = Math.min(s[so + 2], b[o + 2]);
        b[o + 3] = Math.max(s[so + 3], b[o + 3]);
        b[o + 4] = Math.max(s[so + 4], b[o + 4]);
        b[o + 5] = Math.max(s[so + 5], b[o + 5]);
    }

    /** Port of BuildNode: writes node {@code nodeIndex} from {@link #pair}; sets {@link #builtA}/{@link #builtB}. */
    private void buildNode(int leafCountA, int leafCountB, int start, int count, int nodeIndex, int parentNodeIndex, int childIndexInParent,
                           int subtreeCountA, int subtreeCountB) {
        if (targetParents != null) {
            targetParents[nodeIndex] = parentNodeIndex;
            targetIndexInParent[nodeIndex] = childIndexInParent;
        }
        int slotA = nodeIndex * 2;
        System.arraycopy(pair, 0, targetBounds, slotA * 6, 12);
        targetChildLeafCounts[slotA] = leafCountA;
        targetChildLeafCounts[slotA + 1] = leafCountB;
        int aIndex, bIndex;
        if (subtreeCountA == 1) {
            aIndex = subtreeIndices[start];
            if (targetLeaves != null) {
                assert aIndex < 0 && leafCountA == 1 : "During building, any subtree count of 1 should imply a leaf.";
                targetLeaves[Tree.encode(aIndex)] = Tree.packLeaf(nodeIndex, 0);
            }
        } else {
            aIndex = nodeIndex + 1;
        }
        targetChildIndices[slotA] = aIndex;
        if (subtreeCountB == 1) {
            bIndex = subtreeIndices[start + count - 1];
            if (targetLeaves != null) {
                assert bIndex < 0 && leafCountB == 1 : "During building, any subtree count of 1 should imply a leaf.";
                targetLeaves[Tree.encode(bIndex)] = Tree.packLeaf(nodeIndex, 1);
            }
        } else {
            bIndex = nodeIndex + subtreeCountA;
        }
        targetChildIndices[slotA + 1] = bIndex;
        builtA = aIndex;
        builtB = bIndex;
    }

    private static boolean isDegenerate(float spanX, float spanY, float spanZ) {
        return spanX <= 1e-12f && spanY <= 1e-12f && spanZ <= 1e-12f;
    }

    private void binnedBuildNode(int start, int nodeIndex, int subtreeCount, int parentNodeIndex, int childIndexInParent,
                                 float cMinX, float cMinY, float cMinZ, float cMaxX, float cMaxY, float cMaxZ) {
        float[] sb = subtreeBounds;
        if (subtreeCount == 2) {
            System.arraycopy(sb, start * 6, pair, 0, 12);
            buildNode(subtreeLeafCounts[start], subtreeLeafCounts[start + 1], start, 2, nodeIndex, parentNodeIndex, childIndexInParent, 1, 1);
            return;
        }
        if (nodeIndex == 0) {
            // The root has no parent to hand it centroid bounds.
            cMinX = cMinY = cMinZ = Float.MAX_VALUE;
            cMaxX = cMaxY = cMaxZ = -Float.MAX_VALUE;
            for (int i = start; i < start + subtreeCount; ++i) {
                int b = i * 6;
                float x = sb[b] + sb[b + 3], y = sb[b + 1] + sb[b + 4], z = sb[b + 2] + sb[b + 5];
                cMinX = Math.min(cMinX, x);
                cMinY = Math.min(cMinY, y);
                cMinZ = Math.min(cMinZ, z);
                cMaxX = Math.max(cMaxX, x);
                cMaxY = Math.max(cMaxY, y);
                cMaxZ = Math.max(cMaxZ, z);
            }
        }
        float spanX = cMaxX - cMinX, spanY = cMaxY - cMinY, spanZ = cMaxZ - cMinZ;
        if (isDegenerate(spanX, spanY, spanZ)) {
            handleDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
            return;
        }
        if (subtreeCount <= microsweepThreshold) {
            microSweep(cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ, start, subtreeCount, nodeIndex, parentNodeIndex, childIndexInParent);
            return;
        }
        boolean useX = spanX > spanY && spanX > spanZ;
        boolean useY = spanY > spanZ;
        int axis = useX ? 0 : useY ? 1 : 2;
        float centroidMin = axis == 0 ? cMinX : axis == 1 ? cMinY : cMinZ;
        float span = axis == 0 ? spanX : axis == 1 ? spanY : spanZ;
        int binCount = Math.min(maximumBinCount, Math.max((int) (subtreeCount * leafToBinMultiplier), minimumBinCount));
        // Degenerate axes get a zero scale so NaNs never reach the bin index.
        float offsetToBinIndex = span <= 1e-12f ? 0 : binCount / span;
        float maximumBinIndex = binCount - 1;

        float[] bins = binBounds, binCentroids = binCentroidBounds;
        int[] binLeaves = binLeafCounts;
        for (int i = 0; i < binCount; ++i) {
            setEmpty(bins, i * 6);
            setEmpty(binCentroids, i * 6);
            binLeaves[i] = 0;
        }
        for (int i = start; i < start + subtreeCount; ++i) {
            int b = i * 6;
            int binIndex = binIndex(sb, b, axis, centroidMin, offsetToBinIndex, maximumBinIndex);
            int o = binIndex * 6;
            mergeInto(bins, o, sb, b);
            float x = sb[b] + sb[b + 3], y = sb[b + 1] + sb[b + 4], z = sb[b + 2] + sb[b + 5];
            binCentroids[o] = Math.min(binCentroids[o], x);
            binCentroids[o + 1] = Math.min(binCentroids[o + 1], y);
            binCentroids[o + 2] = Math.min(binCentroids[o + 2], z);
            binCentroids[o + 3] = Math.max(binCentroids[o + 3], x);
            binCentroids[o + 4] = Math.max(binCentroids[o + 4], y);
            binCentroids[o + 5] = Math.max(binCentroids[o + 5], z);
            binLeaves[binIndex] += subtreeLeafCounts[i];
        }
        // Prefix scan of bin bounds so every candidate split's A bounds can be looked up.
        float[] scan = binBoundsScan, centroidScan = binCentroidBoundsScan;
        System.arraycopy(bins, 0, scan, 0, 6);
        System.arraycopy(binCentroids, 0, centroidScan, 0, 6);
        int totalLeafCount = binLeaves[0];
        for (int i = 1; i < binCount; ++i) {
            System.arraycopy(scan, (i - 1) * 6, scan, i * 6, 6);
            mergeInto(scan, i * 6, bins, i * 6);
            System.arraycopy(centroidScan, (i - 1) * 6, centroidScan, i * 6, 6);
            mergeInto(centroidScan, i * 6, binCentroids, i * 6);
            totalLeafCount += binLeaves[i];
        }

        float bestSAH = Float.MAX_VALUE;
        int splitIndex = 1;
        int lastBinIndex = binCount - 1;
        int lo = lastBinIndex * 6;
        float bMinX = bins[lo], bMinY = bins[lo + 1], bMinZ = bins[lo + 2], bMaxX = bins[lo + 3], bMaxY = bins[lo + 4], bMaxZ = bins[lo + 5];
        float bcMinX = binCentroids[lo], bcMinY = binCentroids[lo + 1], bcMinZ = binCentroids[lo + 2];
        float bcMaxX = binCentroids[lo + 3], bcMaxY = binCentroids[lo + 4], bcMaxZ = binCentroids[lo + 5];
        float bestBMinX = bMinX, bestBMinY = bMinY, bestBMinZ = bMinZ, bestBMaxX = bMaxX, bestBMaxY = bMaxY, bestBMaxZ = bMaxZ;
        float bestBcMinX = bcMinX, bestBcMinY = bcMinY, bestBcMinZ = bcMinZ, bestBcMaxX = bcMaxX, bestBcMaxY = bcMaxY, bestBcMaxZ = bcMaxZ;
        int accumulatedLeafCountB = binLeaves[lastBinIndex];
        int bestLeafCountB = 0;
        for (int candidate = lastBinIndex; candidate >= 1; --candidate) {
            int previous = candidate - 1;
            float sah = metric(scan, previous * 6) * (totalLeafCount - accumulatedLeafCountB)
                    + metric(bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ) * accumulatedLeafCountB;
            if (sah < bestSAH) {
                bestSAH = sah;
                splitIndex = candidate;
                bestBMinX = bMinX; bestBMinY = bMinY; bestBMinZ = bMinZ; bestBMaxX = bMaxX; bestBMaxY = bMaxY; bestBMaxZ = bMaxZ;
                bestLeafCountB = accumulatedLeafCountB;
                bestBcMinX = bcMinX; bestBcMinY = bcMinY; bestBcMinZ = bcMinZ; bestBcMaxX = bcMaxX; bestBcMaxY = bcMaxY; bestBcMaxZ = bcMaxZ;
            }
            int p = previous * 6;
            bMinX = Math.min(bins[p], bMinX);
            bMinY = Math.min(bins[p + 1], bMinY);
            bMinZ = Math.min(bins[p + 2], bMinZ);
            bMaxX = Math.max(bins[p + 3], bMaxX);
            bMaxY = Math.max(bins[p + 4], bMaxY);
            bMaxZ = Math.max(bins[p + 5], bMaxZ);
            bcMinX = Math.min(binCentroids[p], bcMinX);
            bcMinY = Math.min(binCentroids[p + 1], bcMinY);
            bcMinZ = Math.min(binCentroids[p + 2], bcMinZ);
            bcMaxX = Math.max(binCentroids[p + 3], bcMaxX);
            bcMaxY = Math.max(binCentroids[p + 4], bcMaxY);
            bcMaxZ = Math.max(binCentroids[p + 5], bcMaxZ);
            accumulatedLeafCountB += binLeaves[previous];
        }
        if (bestLeafCountB == 0 || bestLeafCountB == totalLeafCount || bestSAH == Float.MAX_VALUE || Float.isNaN(bestSAH) || Float.isInfinite(bestSAH)) {
            handleDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
            return;
        }
        int so = (splitIndex - 1) * 6;
        System.arraycopy(scan, so, pair, 0, 6);
        float acMinX = centroidScan[so], acMinY = centroidScan[so + 1], acMinZ = centroidScan[so + 2];
        float acMaxX = centroidScan[so + 3], acMaxY = centroidScan[so + 4], acMaxZ = centroidScan[so + 5];
        pair[6] = bestBMinX; pair[7] = bestBMinY; pair[8] = bestBMinZ; pair[9] = bestBMaxX; pair[10] = bestBMaxY; pair[11] = bestBMaxZ;

        // In place partition (bepu's single threaded path has no pong buffer).
        int subtreeCountA = 0, subtreeCountB = 0;
        while (subtreeCountA + subtreeCountB < subtreeCount) {
            int i = start + subtreeCountA;
            if (binIndex(sb, i * 6, axis, centroidMin, offsetToBinIndex, maximumBinIndex) >= splitIndex) {
                swapSubtrees(i, start + subtreeCount - subtreeCountB - 1);
                ++subtreeCountB;
            } else {
                ++subtreeCountA;
            }
        }
        int leafCountB = bestLeafCountB;
        int leafCountA = totalLeafCount - leafCountB;
        buildNode(leafCountA, leafCountB, start, subtreeCount, nodeIndex, parentNodeIndex, childIndexInParent, subtreeCountA, subtreeCountB);
        int aIndex = builtA, bIndex = builtB;
        if (subtreeCountA > 1)
            binnedBuildNode(start, aIndex, subtreeCountA, nodeIndex, 0, acMinX, acMinY, acMinZ, acMaxX, acMaxY, acMaxZ);
        if (subtreeCountB > 1)
            binnedBuildNode(start + subtreeCountA, bIndex, subtreeCountB, nodeIndex, 1, bestBcMinX, bestBcMinY, bestBcMinZ, bestBcMaxX, bestBcMaxY, bestBcMaxZ);
    }

    /** Port of ComputeBinIndex for the chosen axis: clamp((centroid - min) * scale, 0, max), truncated. */
    private static int binIndex(float[] b, int o, int axis, float centroidMin, float offsetToBinIndex, float maximumBinIndex) {
        float centroid = b[o + axis] + b[o + 3 + axis];
        float continuous = Math.min(Math.max((centroid - centroidMin) * offsetToBinIndex, 0), maximumBinIndex);
        return (int) continuous;
    }

    private void swapSubtrees(int i, int j) {
        float[] sb = subtreeBounds;
        int a = i * 6, b = j * 6;
        for (int k = 0; k < 6; ++k) {
            float t = sb[a + k];
            sb[a + k] = sb[b + k];
            sb[b + k] = t;
        }
        int t = subtreeIndices[i];
        subtreeIndices[i] = subtreeIndices[j];
        subtreeIndices[j] = t;
        t = subtreeLeafCounts[i];
        subtreeLeafCounts[i] = subtreeLeafCounts[j];
        subtreeLeafCounts[j] = t;
    }

    /** Port of BuildNodeForDegeneracy: splits the subtrees in half by position. */
    private void buildNodeForDegeneracy(int start, int nodeIndex, int subtreeCount, int parentNodeIndex, int childIndexInParent) {
        int subtreeCountA = subtreeCount / 2;
        int subtreeCountB = subtreeCount - subtreeCountA;
        setEmpty(pair, 0);
        setEmpty(pair, 6);
        int leafCountA = 0, leafCountB = 0;
        for (int i = start; i < start + subtreeCountA; ++i) {
            mergeInto(pair, 0, subtreeBounds, i * 6);
            leafCountA += subtreeLeafCounts[i];
        }
        for (int i = start + subtreeCountA; i < start + subtreeCount; ++i) {
            mergeInto(pair, 6, subtreeBounds, i * 6);
            leafCountB += subtreeLeafCounts[i];
        }
        buildNode(leafCountA, leafCountB, start, subtreeCount, nodeIndex, parentNodeIndex, childIndexInParent, subtreeCountA, subtreeCountB);
    }

    private void handleDegeneracy(int start, int nodeIndex, int subtreeCount, int parentNodeIndex, int childIndexInParent,
                                  float cMinX, float cMinY, float cMinZ, float cMaxX, float cMaxY, float cMaxZ) {
        buildNodeForDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent);
        int aIndex = builtA, bIndex = builtB;
        int subtreeCountA = subtreeCount / 2, subtreeCountB = subtreeCount - subtreeCountA;
        if (subtreeCountA > 1)
            binnedBuildNode(start, aIndex, subtreeCountA, nodeIndex, 0, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
        if (subtreeCountB > 1)
            binnedBuildNode(start + subtreeCountA, bIndex, subtreeCountB, nodeIndex, 1, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
    }

    private void handleMicrosweepDegeneracy(int start, int nodeIndex, int subtreeCount, int parentNodeIndex, int childIndexInParent,
                                            float cMinX, float cMinY, float cMinZ, float cMaxX, float cMaxY, float cMaxZ) {
        buildNodeForDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent);
        int aIndex = builtA, bIndex = builtB;
        int subtreeCountA = subtreeCount / 2, subtreeCountB = subtreeCount - subtreeCountA;
        if (subtreeCountA > 1)
            microSweep(cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ, start, subtreeCountA, aIndex, nodeIndex, 0);
        if (subtreeCountB > 1)
            microSweep(cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ, start + subtreeCountA, subtreeCountB, bIndex, nodeIndex, 1);
    }

    /** Port of MicroSweepForBinnedBuilder: sort along the widest centroid axis, then pick the best SAH split. */
    private void microSweep(float cMinX, float cMinY, float cMinZ, float cMaxX, float cMaxY, float cMaxZ,
                            int start, int subtreeCount, int nodeIndex, int parentNodeIndex, int childIndexInParent) {
        float[] sb = subtreeBounds;
        if (subtreeCount == 2) {
            System.arraycopy(sb, start * 6, pair, 0, 12);
            buildNode(subtreeLeafCounts[start], subtreeLeafCounts[start + 1], start, 2, nodeIndex, parentNodeIndex, childIndexInParent, 1, 1);
            return;
        }
        float spanX = cMaxX - cMinX, spanY = cMaxY - cMinY, spanZ = cMaxZ - cMinZ;
        if (isDegenerate(spanX, spanY, spanZ)) {
            handleMicrosweepDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
            return;
        }
        int axis = spanX > spanY && spanX > spanZ ? 0 : spanY > spanZ ? 1 : 2;
        float[] k = keys;
        for (int i = 0; i < subtreeCount; ++i) {
            int b = (start + i) * 6;
            k[i] = sb[b + axis] + sb[b + 3 + axis];
        }
        // Bepu's VectorCountingSort: a stable ascending sort expressed as each element's target index.
        int[] targets = targetIndices;
        for (int i = 0; i < subtreeCount; ++i) {
            float value = k[i];
            int count = 0;
            for (int j = 0; j < i; ++j)
                if (k[j] <= value)
                    ++count;
            for (int j = i + 1; j < subtreeCount; ++j)
                if (k[j] < value)
                    ++count;
            targets[i] = count;
        }
        System.arraycopy(sb, start * 6, cacheBounds, 0, subtreeCount * 6);
        System.arraycopy(subtreeIndices, start, cacheIndices, 0, subtreeCount);
        System.arraycopy(subtreeLeafCounts, start, cacheLeafCounts, 0, subtreeCount);
        for (int i = 0; i < subtreeCount; ++i) {
            int target = start + targets[i];
            System.arraycopy(cacheBounds, i * 6, sb, target * 6, 6);
            subtreeIndices[target] = cacheIndices[i];
            subtreeLeafCounts[target] = cacheLeafCounts[i];
        }

        float[] scan = binBoundsScan;
        System.arraycopy(sb, start * 6, scan, 0, 6);
        int totalLeafCount = subtreeLeafCounts[start];
        for (int i = 1; i < subtreeCount; ++i) {
            System.arraycopy(scan, (i - 1) * 6, scan, i * 6, 6);
            mergeInto(scan, i * 6, sb, (start + i) * 6);
            totalLeafCount += subtreeLeafCounts[start + i];
        }

        float bestSAH = Float.MAX_VALUE;
        int bestSplit = 1;
        int last = subtreeCount - 1;
        int lo = (start + last) * 6;
        float bMinX = sb[lo], bMinY = sb[lo + 1], bMinZ = sb[lo + 2], bMaxX = sb[lo + 3], bMaxY = sb[lo + 4], bMaxZ = sb[lo + 5];
        float bestBMinX = 0, bestBMinY = 0, bestBMinZ = 0, bestBMaxX = 0, bestBMaxY = 0, bestBMaxZ = 0;
        int accumulatedLeafCountB = subtreeLeafCounts[start + last];
        int bestLeafCountB = 0;
        for (int candidate = last; candidate >= 1; --candidate) {
            int previous = candidate - 1;
            float sah = metric(scan, previous * 6) * (totalLeafCount - accumulatedLeafCountB)
                    + metric(bMinX, bMinY, bMinZ, bMaxX, bMaxY, bMaxZ) * accumulatedLeafCountB;
            if (sah < bestSAH) {
                bestSAH = sah;
                bestSplit = candidate;
                bestBMinX = bMinX; bestBMinY = bMinY; bestBMinZ = bMinZ; bestBMaxX = bMaxX; bestBMaxY = bMaxY; bestBMaxZ = bMaxZ;
                bestLeafCountB = accumulatedLeafCountB;
            }
            int p = (start + previous) * 6;
            bMinX = Math.min(sb[p], bMinX);
            bMinY = Math.min(sb[p + 1], bMinY);
            bMinZ = Math.min(sb[p + 2], bMinZ);
            bMaxX = Math.max(sb[p + 3], bMaxX);
            bMaxY = Math.max(sb[p + 4], bMaxY);
            bMaxZ = Math.max(sb[p + 5], bMaxZ);
            accumulatedLeafCountB += subtreeLeafCounts[start + previous];
        }
        if (bestLeafCountB == 0 || bestLeafCountB == totalLeafCount || bestSAH == Float.MAX_VALUE || Float.isNaN(bestSAH) || Float.isInfinite(bestSAH)) {
            handleMicrosweepDegeneracy(start, nodeIndex, subtreeCount, parentNodeIndex, childIndexInParent, cMinX, cMinY, cMinZ, cMaxX, cMaxY, cMaxZ);
            return;
        }
        System.arraycopy(scan, (bestSplit - 1) * 6, pair, 0, 6);
        pair[6] = bestBMinX; pair[7] = bestBMinY; pair[8] = bestBMinZ; pair[9] = bestBMaxX; pair[10] = bestBMaxY; pair[11] = bestBMaxZ;
        int subtreeCountA = bestSplit;
        int subtreeCountB = subtreeCount - bestSplit;
        int bestLeafCountA = totalLeafCount - bestLeafCountB;
        buildNode(bestLeafCountA, bestLeafCountB, start, subtreeCount, nodeIndex, parentNodeIndex, childIndexInParent, subtreeCountA, subtreeCountB);
        int aIndex = builtA, bIndex = builtB;
        if (subtreeCountA > 1)
            microSweepChild(start, subtreeCountA, aIndex, nodeIndex, 0);
        if (subtreeCountB > 1)
            microSweepChild(start + subtreeCountA, subtreeCountB, bIndex, nodeIndex, 1);
    }

    /** Computes a child's centroid bounds (seeded with its first centroid, as bepu does) and sweeps it. */
    private void microSweepChild(int start, int count, int nodeIndex, int parentNodeIndex, int childIndexInParent) {
        float[] sb = subtreeBounds;
        int b = start * 6;
        float minX = sb[b] + sb[b + 3], minY = sb[b + 1] + sb[b + 4], minZ = sb[b + 2] + sb[b + 5];
        float maxX = minX, maxY = minY, maxZ = minZ;
        for (int i = start + 1; i < start + count; ++i) {
            b = i * 6;
            float x = sb[b] + sb[b + 3], y = sb[b + 1] + sb[b + 4], z = sb[b + 2] + sb[b + 5];
            minX = Math.min(minX, x);
            minY = Math.min(minY, y);
            minZ = Math.min(minZ, z);
            maxX = Math.max(maxX, x);
            maxY = Math.max(maxY, y);
            maxZ = Math.max(maxZ, z);
        }
        microSweep(minX, minY, minZ, maxX, maxY, maxZ, start, count, nodeIndex, parentNodeIndex, childIndexInParent);
    }
}
