package com.codewalker.bepu.physics.trees;

import com.codewalker.bepu.physics.collisiondetection.BroadPhase;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.zip.GZIPInputStream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Compares the port's tree code node for node against bepu (tools/bepu-reference, trees.txt.gz): binned builds of
 * random, clustered, grid, identical and collinear leaves, and multi-frame runs of the broad phase's refinement
 * (Tree.Add, then Refine2 with the default schedules and, for the active tree, moving leaves and the cache optimizing
 * refit). Topology, bounds, leaf references and parent pointers must match exactly.
 */
class TreeReferenceTest {
    private static List<String> readLines() throws IOException {
        try (InputStream in = TreeReferenceTest.class.getResourceAsStream("/bepu-reference/trees.txt.gz")) {
            assertNotNull(in, "missing bepu-reference/trees.txt.gz; run tools/bepu-reference");
            BufferedReader reader = new BufferedReader(new InputStreamReader(new GZIPInputStream(in), StandardCharsets.UTF_8));
            List<String> lines = new ArrayList<>();
            for (String line; (line = reader.readLine()) != null; )
                if (!line.startsWith("#"))
                    lines.add(line);
            return lines;
        }
    }

    private static float[] floats(String text) {
        String[] tokens = text.trim().split(" ");
        float[] values = new float[tokens.length];
        for (int i = 0; i < tokens.length; ++i)
            values[i] = Float.parseFloat(tokens[i]);
        return values;
    }

    /** Returns null if the tree matches bepu's dump, otherwise a description of the first difference. */
    private static String compare(Tree tree, String dump) {
        String[] t = dump.trim().split(" ");
        int p = 0;
        int nodeCount = Integer.parseInt(t[p++]);
        if (nodeCount != tree.nodeCount)
            return "node count " + tree.nodeCount + " vs bepu " + nodeCount;
        for (int n = 0; n < nodeCount; ++n) {
            for (int c = 0; c < 2; ++c) {
                int slot = n * 2 + c;
                int index = Integer.parseInt(t[p++]), leafCount = Integer.parseInt(t[p++]);
                if (index != tree.childIndex[slot] || leafCount != tree.childLeafCount[slot])
                    return "node " + n + " child " + c + ": index " + tree.childIndex[slot] + " leaves " + tree.childLeafCount[slot] + " vs bepu " + index + " " + leafCount;
                for (int k = 0; k < 6; ++k) {
                    float expected = Float.parseFloat(t[p++]);
                    if (Float.floatToIntBits(expected) != Float.floatToIntBits(tree.bounds[slot * 6 + k]) && expected != tree.bounds[slot * 6 + k])
                        return "node " + n + " child " + c + " bound " + k + ": " + tree.bounds[slot * 6 + k] + " vs bepu " + expected;
                }
            }
        }
        for (int i = 0; i < tree.leafCount; ++i) {
            int node = Integer.parseInt(t[p++]), child = Integer.parseInt(t[p++]);
            if (Tree.leafNodeIndex(tree.leaves[i]) != node || Tree.leafChildIndex(tree.leaves[i]) != child)
                return "leaf " + i + ": " + Tree.leafNodeIndex(tree.leaves[i]) + "/" + Tree.leafChildIndex(tree.leaves[i]) + " vs bepu " + node + "/" + child;
        }
        for (int n = 0; n < nodeCount; ++n) {
            int parent = Integer.parseInt(t[p++]), indexInParent = Integer.parseInt(t[p++]);
            if (tree.parents[n] != parent || tree.indexInParent[n] != indexInParent)
                return "node " + n + " parent " + tree.parents[n] + "/" + tree.indexInParent[n] + " vs bepu " + parent + "/" + indexInParent;
        }
        return null;
    }

    @Test
    void binnedBuildsAndRefinementsMatchBepu() throws IOException {
        int builds = 0, refinements = 0;
        List<String> failures = new ArrayList<>();
        for (String line : readLines()) {
            String[] f = line.split(" ; ");
            String name = f[0];
            int n = Integer.parseInt(f[1].trim());
            Tree tree = new Tree(16);
            if (name.startsWith("B ")) {
                ++builds;
                tree.binnedBuild(floats(f[2]), n);
                String failure = compare(tree, f[3]);
                if (failure != null)
                    failures.add(name + ": " + failure);
            } else {
                ++refinements;
                int frames = Integer.parseInt(f[2].trim());
                boolean active = f[3].trim().equals("1");
                float[] bounds = floats(f[4]), velocities = floats(f[5]);
                Vector3 min = new Vector3(), max = new Vector3();
                for (int i = 0; i < n; ++i)
                    tree.add(min.set(bounds[i * 6], bounds[i * 6 + 1], bounds[i * 6 + 2]), max.set(bounds[i * 6 + 3], bounds[i * 6 + 4], bounds[i * 6 + 5]));
                BroadPhase.RefinementSchedule schedule = new BroadPhase.RefinementSchedule();
                int startIndex = 0;
                for (int frame = 0; frame < frames; ++frame) {
                    if (active) {
                        for (int i = 0; i < n; ++i) {
                            tree.getLeafBounds(i, min, max);
                            min.add(velocities[i * 3], velocities[i * 3 + 1], velocities[i * 3 + 2]);
                            max.add(velocities[i * 3], velocities[i * 3 + 1], velocities[i * 3 + 2]);
                            tree.setLeafBoundsWithoutRefit(i, min, max);
                        }
                        BroadPhase.defaultActiveRefinementScheduler(frame, tree, schedule);
                    } else {
                        BroadPhase.defaultStaticRefinementScheduler(frame, tree, schedule);
                    }
                    startIndex = tree.refine2(schedule.rootRefinementSize, startIndex, schedule.subtreeRefinementCount, schedule.subtreeRefinementSize, schedule.usePriorityQueue);
                    if (active)
                        tree.refit2WithCacheOptimization();
                }
                String failure = compare(tree, f[6]);
                if (failure == null && startIndex != Integer.parseInt(f[7].trim()))
                    failure = "subtree refinement start index " + startIndex + " vs bepu " + f[7].trim();
                if (failure != null)
                    failures.add(name + ": " + failure);
            }
        }
        assertTrue(builds >= 10 && refinements >= 4, "reference file is missing cases");
        assertTrue(failures.isEmpty(), String.join("\n", failures));
    }
}
