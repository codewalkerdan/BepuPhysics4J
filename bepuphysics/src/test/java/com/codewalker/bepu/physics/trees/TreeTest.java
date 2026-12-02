package com.codewalker.bepu.physics.trees;

import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

class TreeTest {
    private record Box(Vector3 min, Vector3 max) {
        boolean overlaps(Box o) {
            return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y && max.y >= o.min.y && min.z <= o.max.z && max.z >= o.min.z;
        }
    }

    private static Box randomBox(Random random) {
        Vector3 c = new Vector3(random.nextFloat() * 50, random.nextFloat() * 50, random.nextFloat() * 50);
        Vector3 e = new Vector3(random.nextFloat() * 2, random.nextFloat() * 2, random.nextFloat() * 2);
        return new Box(new Vector3().sub(c, e), new Vector3().add(c, e));
    }

    private static long key(int a, int b) {
        return a < b ? ((long) a << 32) | b : ((long) b << 32) | a;
    }

    @Test
    void selfOverlapsMatchBruteForceAfterAddsAndRemoves() {
        Random random = new Random(11);
        Tree tree = new Tree(16);
        List<Box> boxes = new ArrayList<>();
        for (int i = 0; i < 500; ++i) {
            Box box = randomBox(random);
            assertEquals(boxes.size(), tree.add(box.min, box.max));
            boxes.add(box);
        }
        // Remove some leaves; removeAt moves the last leaf into the removed slot.
        for (int i = 0; i < 150; ++i) {
            int index = random.nextInt(boxes.size());
            int moved = tree.removeAt(index);
            int last = boxes.size() - 1;
            if (index < last) {
                assertEquals(last, moved);
                boxes.set(index, boxes.get(last));
            } else {
                assertEquals(-1, moved);
            }
            boxes.remove(last);
        }
        tree.validate();
        assertEquals(boxes.size(), tree.leafCount);

        Set<Long> expected = new HashSet<>();
        for (int i = 0; i < boxes.size(); ++i)
            for (int j = i + 1; j < boxes.size(); ++j)
                if (boxes.get(i).overlaps(boxes.get(j)))
                    expected.add(key(i, j));
        Set<Long> found = new HashSet<>();
        tree.getSelfOverlaps((a, b) -> assertTrue(found.add(key(a, b)), "duplicate pair " + a + "," + b));
        assertEquals(expected, found);
    }

    @Test
    void intertreeOverlapsMatchBruteForce() {
        Random random = new Random(12);
        Tree a = new Tree(), b = new Tree();
        List<Box> boxesA = new ArrayList<>(), boxesB = new ArrayList<>();
        for (int i = 0; i < 200; ++i) {
            Box box = randomBox(random);
            a.add(box.min, box.max);
            boxesA.add(box);
        }
        for (int i = 0; i < 150; ++i) {
            Box box = randomBox(random);
            b.add(box.min, box.max);
            boxesB.add(box);
        }
        Set<Long> expected = new HashSet<>();
        for (int i = 0; i < boxesA.size(); ++i)
            for (int j = 0; j < boxesB.size(); ++j)
                if (boxesA.get(i).overlaps(boxesB.get(j)))
                    expected.add(((long) i << 32) | j);
        Set<Long> found = new HashSet<>();
        a.getOverlaps(b, (i, j) -> assertTrue(found.add(((long) i << 32) | j)));
        assertEquals(expected, found);
    }

    @Test
    void refitAfterMovingLeavesKeepsQueriesCorrect() {
        Random random = new Random(13);
        Tree tree = new Tree();
        List<Box> boxes = new ArrayList<>();
        for (int i = 0; i < 300; ++i) {
            Box box = randomBox(random);
            tree.add(box.min, box.max);
            boxes.add(box);
        }
        for (int i = 0; i < boxes.size(); ++i) {
            Box box = randomBox(random);
            boxes.set(i, box);
            tree.setLeafBoundsWithoutRefit(i, box.min, box.max);
        }
        tree.refit();
        tree.validate();
        Box query = new Box(new Vector3(10, 10, 10), new Vector3(30, 30, 30));
        Set<Integer> expected = new HashSet<>();
        for (int i = 0; i < boxes.size(); ++i)
            if (boxes.get(i).overlaps(query))
                expected.add(i);
        Set<Integer> found = new HashSet<>();
        tree.getOverlaps(query.min, query.max, found::add);
        assertEquals(expected, found);
    }

    @Test
    void emptyAndSingleLeafTreesProduceNoSelfOverlaps() {
        Tree tree = new Tree();
        tree.getSelfOverlaps((a, b) -> fail());
        tree.add(new Vector3(0, 0, 0), new Vector3(1, 1, 1));
        tree.getSelfOverlaps((a, b) -> fail());
        tree.validate();
    }

    private static Tree randomTree(Random random, int count) {
        Tree tree = new Tree(16);
        for (int i = 0; i < count; ++i) {
            Box box = randomBox(random);
            tree.add(box.min, box.max);
        }
        return tree;
    }

    /** Runs the jobs in reverse order into separate lists, then concatenates them in job order. */
    private static List<Long> runJobs(OverlapJobs jobs) {
        List<List<Long>> perJob = new ArrayList<>();
        for (int i = 0; i < jobs.count(); ++i)
            perJob.add(new ArrayList<>());
        for (int i = jobs.count() - 1; i >= 0; --i) {
            List<Long> target = perJob.get(i);
            jobs.execute(i, (a, b) -> target.add(((long) a << 32) | b));
        }
        List<Long> all = new ArrayList<>();
        perJob.forEach(all::addAll);
        return all;
    }

    @Test
    void overlapJobsReproduceTheSequentialPairsInOrder() {
        Random random = new Random(14);
        int[] sizes = {0, 1, 2, 3, 17, 200, 900};
        for (int size : sizes) {
            Tree tree = randomTree(random, size);
            List<Long> expected = new ArrayList<>();
            tree.getSelfOverlaps((a, b) -> expected.add(((long) a << 32) | b));
            for (int target : new int[]{1, 2, 8, 64, 100000}) {
                OverlapJobs jobs = new OverlapJobs();
                tree.collectSelfOverlapJobs(jobs, target);
                assertEquals(expected, runJobs(jobs), "self, " + size + " leaves, target " + target);
            }
            for (int otherSize : sizes) {
                Tree other = randomTree(random, otherSize);
                List<Long> expectedInter = new ArrayList<>();
                tree.getOverlaps(other, (a, b) -> expectedInter.add(((long) a << 32) | b));
                for (int target : new int[]{1, 8, 100000}) {
                    OverlapJobs jobs = new OverlapJobs();
                    tree.collectOverlapJobs(other, jobs, target);
                    for (int j = 0; j < jobs.count(); ++j)
                        assertTrue(jobs.isIntertree(j));
                    assertEquals(expectedInter, runJobs(jobs), "intertree, " + size + " x " + otherSize + " leaves, target " + target);
                }
            }
        }
    }
}
