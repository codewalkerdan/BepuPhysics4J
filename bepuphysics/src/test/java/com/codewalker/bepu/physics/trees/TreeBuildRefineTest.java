package com.codewalker.bepu.physics.trees;

import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/** Binned builder, Refine2 and the cache optimizing refit. */
class TreeBuildRefineTest {
    private static float[] randomBounds(Random random, int count, float spread) {
        float[] bounds = new float[count * 6];
        for (int i = 0; i < count; ++i) {
            for (int k = 0; k < 3; ++k) {
                float c = random.nextFloat() * spread, e = random.nextFloat() * 2;
                bounds[i * 6 + k] = c - e;
                bounds[i * 6 + 3 + k] = c + e;
            }
        }
        return bounds;
    }

    private static boolean overlaps(float[] b, int i, Vector3 min, Vector3 max) {
        int o = i * 6;
        return b[o] <= max.x && b[o + 3] >= min.x && b[o + 1] <= max.y && b[o + 4] >= min.y && b[o + 2] <= max.z && b[o + 5] >= min.z;
    }

    /** Volume queries and self overlaps against brute force over the leaf bounds. */
    private static void assertQueriesMatch(Tree tree, float[] bounds, int count, Random random, float spread) {
        tree.validate();
        assertEquals(count, tree.leafCount);
        Vector3 min = new Vector3(), max = new Vector3();
        for (int q = 0; q < 50; ++q) {
            float cx = random.nextFloat() * spread, cy = random.nextFloat() * spread, cz = random.nextFloat() * spread, e = random.nextFloat() * spread * 0.2f;
            min.set(cx - e, cy - e, cz - e);
            max.set(cx + e, cy + e, cz + e);
            Set<Integer> expected = new HashSet<>();
            for (int i = 0; i < count; ++i)
                if (overlaps(bounds, i, min, max))
                    expected.add(i);
            Set<Integer> found = new HashSet<>();
            tree.getOverlaps(min, max, leaf -> assertTrue(found.add(leaf), "duplicate leaf " + leaf));
            assertEquals(expected, found);
        }
        Set<Long> expectedPairs = new HashSet<>();
        Vector3 bmin = new Vector3(), bmax = new Vector3();
        for (int i = 0; i < count; ++i) {
            bmin.set(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]);
            bmax.set(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]);
            for (int j = i + 1; j < count; ++j)
                if (overlaps(bounds, j, bmin, bmax))
                    expectedPairs.add(((long) i << 32) | j);
        }
        Set<Long> foundPairs = new HashSet<>();
        tree.getSelfOverlaps((a, b) -> foundPairs.add(a < b ? ((long) a << 32) | b : ((long) b << 32) | a));
        assertEquals(expectedPairs, foundPairs);
    }

    /** Sum of child bound metrics over all internal nodes: the SAH-style cost that the builder and refiner minimize. */
    private static double cost(Tree tree) {
        double total = 0;
        for (int slot = 0; slot < tree.nodeCount * 2; ++slot) {
            if (tree.childIndex[slot] >= 0) {
                int o = slot * 6;
                float x = tree.bounds[o + 3] - tree.bounds[o], y = tree.bounds[o + 4] - tree.bounds[o + 1], z = tree.bounds[o + 5] - tree.bounds[o + 2];
                total += x * y + y * z + z * x;
            }
        }
        return total;
    }

    @Test
    void binnedBuildIsValidForAllSizes() {
        Random random = new Random(5);
        // Sizes around the special cases: partial root, microsweep threshold (64), binning.
        for (int count : new int[]{0, 1, 2, 3, 4, 7, 63, 64, 65, 100, 1000, 5000}) {
            float[] bounds = randomBounds(random, count, 100);
            Tree tree = new Tree(4);
            tree.binnedBuild(bounds, count);
            assertQueriesMatch(tree, bounds, count, random, 100);
            for (int i = 0; i < count; ++i) {
                Vector3 min = new Vector3(), max = new Vector3();
                tree.getLeafBounds(i, min, max);
                assertEquals(bounds[i * 6], min.x);
                assertEquals(bounds[i * 6 + 5], max.z);
            }
        }
    }

    @Test
    void binnedBuildHandlesDegenerateInputs() {
        Random random = new Random(6);
        // Identical boxes (every centroid in one spot), boxes on a line, and a flat grid with many equal keys.
        int count = 300;
        float[] same = new float[count * 6];
        float[] line = new float[count * 6];
        float[] grid = new float[count * 6];
        for (int i = 0; i < count; ++i) {
            for (int k = 0; k < 3; ++k) {
                same[i * 6 + k] = -1;
                same[i * 6 + 3 + k] = 1;
                line[i * 6 + k] = k == 0 ? i - 0.5f : -0.5f;
                line[i * 6 + 3 + k] = k == 0 ? i + 0.5f : 0.5f;
            }
            float x = i % 20, z = i / 20;
            grid[i * 6] = x;
            grid[i * 6 + 1] = 0;
            grid[i * 6 + 2] = z;
            grid[i * 6 + 3] = x + 1;
            grid[i * 6 + 4] = 0;
            grid[i * 6 + 5] = z + 1;
        }
        for (float[] bounds : new float[][]{same, line, grid}) {
            Tree tree = new Tree(4);
            tree.binnedBuild(bounds, count);
            assertQueriesMatch(tree, bounds, count, random, 20);
        }
    }

    @Test
    void binnedBuildBeatsIncrementalInsertionOfSortedLeaves() {
        // Inserting leaves in sorted order without rotations gives a poor tree; the binned build should be much better.
        int count = 2000;
        float[] bounds = new float[count * 6];
        Random random = new Random(7);
        for (int i = 0; i < count; ++i) {
            float x = i * 0.5f, y = random.nextFloat() * 10, z = random.nextFloat() * 10;
            bounds[i * 6] = x;
            bounds[i * 6 + 1] = y;
            bounds[i * 6 + 2] = z;
            bounds[i * 6 + 3] = x + 1;
            bounds[i * 6 + 4] = y + 1;
            bounds[i * 6 + 5] = z + 1;
        }
        Tree inserted = new Tree(4);
        for (int i = 0; i < count; ++i)
            inserted.addWithoutRefinement(new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]));
        Tree built = new Tree(4);
        built.binnedBuild(bounds, count);
        assertTrue(cost(built) < cost(inserted) * 0.5, "binned " + cost(built) + " vs inserted " + cost(inserted));
    }

    @Test
    void refinementKeepsTreeValidAndImprovesQuality() {
        Random random = new Random(8);
        int count = 3000;
        float spread = 200;
        float[] bounds = randomBounds(random, count, spread);
        // Start from a poor tree: insertion without rotations.
        Tree tree = new Tree(4);
        for (int i = 0; i < count; ++i)
            tree.addWithoutRefinement(new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]));
        double initialCost = cost(tree);
        Tree reference = new Tree(4);
        reference.binnedBuild(bounds, count);
        double builtCost = cost(reference);

        int[] packedLeaves = new int[count];
        int start = 0;
        for (int frame = 0; frame < 200; ++frame) {
            int rootSize = (int) Math.ceil(Math.sqrt(count));
            int subtreeSize = (int) Math.ceil(Math.sqrt(count) * 4);
            start = tree.refine2(frame % 2 == 0 ? rootSize : 0, start, 8, subtreeSize, frame % 5 != 0);
            if (frame % 50 == 0) {
                tree.validate();
                // Leaf indices never change: leaf i still has bounds i.
                Vector3 min = new Vector3(), max = new Vector3();
                for (int i = 0; i < count; ++i) {
                    tree.getLeafBounds(i, min, max);
                    assertEquals(bounds[i * 6 + 1], min.y);
                }
            }
        }
        assertQueriesMatch(tree, bounds, count, random, spread);
        double refinedCost = cost(tree);
        // Insertion gives about 1.5x a fresh build's cost here; incremental refinement settles within a few percent.
        assertTrue(refinedCost < initialCost * 0.8, "refined " + refinedCost + " vs initial " + initialCost);
        assertTrue(refinedCost < builtCost * 1.1, "refined " + refinedCost + " vs a fresh build " + builtCost);
        // A root refinement spanning every leaf is a full rebuild.
        tree.refine2(count, 0, 0, 1, false);
        tree.validate();
        assertEquals(builtCost, cost(tree), builtCost * 1e-3);
    }

    @Test
    void refinementTracksMovingLeaves() {
        // Like the broad phase: leaves move every frame, then refine and cache optimizing refit.
        Random random = new Random(9);
        int count = 1500;
        float spread = 100;
        float[] bounds = randomBounds(random, count, spread);
        Tree tree = new Tree(4);
        for (int i = 0; i < count; ++i)
            tree.add(new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]));
        float[] velocities = new float[count * 3];
        for (int i = 0; i < velocities.length; ++i)
            velocities[i] = (random.nextFloat() - 0.5f) * 2;
        int start = 0;
        Vector3 min = new Vector3(), max = new Vector3();
        for (int frame = 0; frame < 120; ++frame) {
            for (int i = 0; i < count; ++i) {
                for (int k = 0; k < 3; ++k) {
                    bounds[i * 6 + k] += velocities[i * 3 + k];
                    bounds[i * 6 + 3 + k] += velocities[i * 3 + k];
                }
                min.set(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]);
                max.set(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]);
                tree.setLeafBoundsWithoutRefit(i, min, max);
            }
            int rootSize = (int) Math.ceil(Math.sqrt(count));
            start = tree.refine2(frame % 2 == 0 ? rootSize : 0, start, 4, rootSize * 4, true);
            tree.refit2WithCacheOptimization();
            tree.validate();
        }
        assertQueriesMatch(tree, bounds, count, random, spread);
        // After moving apart, a fresh build is the quality yardstick.
        Tree fresh = new Tree(4);
        fresh.binnedBuild(bounds, count);
        assertTrue(cost(tree) < cost(fresh) * 2, "tracked " + cost(tree) + " vs fresh " + cost(fresh));
    }

    @Test
    void cacheOptimizingRefitOrdersNodesDepthFirst() {
        Random random = new Random(10);
        int count = 700;
        float[] bounds = randomBounds(random, count, 50);
        Tree tree = new Tree(4);
        for (int i = 0; i < count; ++i)
            tree.add(new Vector3(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), new Vector3(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]));
        // Remove and re-add some leaves to scramble node order.
        List<Integer> removed = new ArrayList<>();
        for (int i = 0; i < 100; ++i)
            removed.add(random.nextInt(tree.leafCount));
        for (int index : removed) {
            if (index >= tree.leafCount)
                continue;
            int last = tree.leafCount - 1;
            tree.removeAt(index);
            if (index < last)
                System.arraycopy(bounds, last * 6, bounds, index * 6, 6);
        }
        int remaining = tree.leafCount;
        tree.refit2WithCacheOptimization();
        tree.validate();
        // Depth first: an internal A child is always the next node, and B follows A's subtree.
        for (int node = 0; node < tree.nodeCount; ++node) {
            int a = tree.childIndex[node * 2], b = tree.childIndex[node * 2 + 1];
            if (a >= 0)
                assertEquals(node + 1, a);
            if (b >= 0)
                assertEquals(node + tree.childLeafCount[node * 2], b);
        }
        assertQueriesMatch(tree, bounds, remaining, random, 50);
    }
}
