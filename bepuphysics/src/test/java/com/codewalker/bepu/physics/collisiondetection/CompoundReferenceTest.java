package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.collidables.BigCompound;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Mesh;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Triangle;
import com.codewalker.bepu.physics.collisiondetection.collisiontasks.SphereTriangleTester;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Arrays;
import java.util.Map;
import java.util.TreeMap;

import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.floats;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.quaternion;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.vector;
import static org.junit.jupiter.api.Assertions.*;

/**
 * Compares {@link CompoundCollisions} against bepu's compound collision tasks and continuations (tools/bepu-reference,
 * compound-pairs.txt.gz): convex-compound, compound-compound and mesh pairs with velocities, so the bounds expansion,
 * overlap finding, child testing, mesh boundary smoothing and nonconvex reduction all take part.
 * <p>
 * The inputs give bepu's task A angular velocity only (B's rotation term deliberately differs, see
 * {@link CompoundCollisions}). Bepu builds BigCompound and Mesh trees with its binned builder and the port inserts
 * incrementally, so children are visited in a different order, and the mesh reduction depends on it (the first
 * blocking triangle supplies the corrected normal); the reference records bepu's child test order and the comparison
 * replays it. Bepu's raw child manifolds are recorded too: cases whose child manifolds already differ (the convex
 * testers, compared in {@link BepuReferenceTest}) are reported separately from differences in this pipeline.
 */
class CompoundReferenceTest {
    private static final float DT = 1 / 60f;

    static IShape parseShape(String text, Shapes shapes) {
        text = text.trim();
        char kind = text.charAt(0);
        if (kind == 'K' || kind == 'G') {
            String[] parts = text.split(" \\| ");
            CompoundChild[] children = new CompoundChild[parts.length - 1];
            for (int i = 1; i < parts.length; ++i) {
                String[] tokens = parts[i].trim().split(" +", 8);
                Vector3 position = new Vector3(Float.parseFloat(tokens[0]), Float.parseFloat(tokens[1]), Float.parseFloat(tokens[2]));
                Quaternion orientation = new Quaternion(Float.parseFloat(tokens[3]), Float.parseFloat(tokens[4]), Float.parseFloat(tokens[5]), Float.parseFloat(tokens[6]));
                children[i - 1] = new CompoundChild(position, orientation, shapes.add(BepuReferenceTest.shape(tokens[7])));
            }
            return kind == 'K' ? new Compound(children) : new BigCompound(children, shapes);
        }
        if (kind == 'M') {
            String[] parts = text.split(" \\| ");
            float[] header = floats(parts[0].substring(2));
            Triangle[] triangles = new Triangle[parts.length - 1];
            for (int i = 1; i < parts.length; ++i) {
                float[] v = floats(parts[i]);
                triangles[i - 1] = new Triangle(new Vector3(v[0], v[1], v[2]), new Vector3(v[3], v[4], v[5]), new Vector3(v[6], v[7], v[8]));
            }
            return new Mesh(triangles, new Vector3(header[0], header[1], header[2]));
        }
        return BepuReferenceTest.shape(text);
    }

    static final class Tally {
        int cases, withContacts, nonconvex, kindMismatch, countMismatch, contactMismatch, idMismatch, overlapMismatch, childDiverged, childDivergedDiffering;
        float worstDepthError, worstOffsetError;
        String firstFailure;

        int failures() {
            return kindMismatch + countMismatch + contactMismatch + overlapMismatch;
        }
    }

    /** Returns null if the manifolds match; contacts are matched by feature id, then by position. */
    static String compare(IContactManifold java, boolean expectedConvex, int expectedCount, float[][] expected, float tolerance, Tally tally) {
        if (java.count() != expectedCount) {
            return "count " + java.count() + " vs bepu " + expectedCount + "\n      java: " + java + "\n      bepu: " + Arrays.deepToString(expected);
        }
        if (expectedCount == 0)
            return null;
        // A single child pair with contacts is reported convex by both; more children make the manifold nonconvex.
        if (java.isConvex() != expectedConvex)
            return "kind " + (java.isConvex() ? "convex" : "nonconvex") + " vs bepu " + (expectedConvex ? "convex" : "nonconvex");
        boolean[] used = new boolean[java.count()];
        for (float[] e : expected) {
            int best = -1;
            float bestDistance = Float.MAX_VALUE;
            for (int i = 0; i < java.count(); ++i) {
                if (used[i] || java.getFeatureId(i) != (int) e[7])
                    continue;
                best = i;
                bestDistance = Vector3.distance(java.getOffset(i), new Vector3(e[0], e[1], e[2]));
                break;
            }
            if (best < 0) {
                ++tally.idMismatch;
                for (int i = 0; i < java.count(); ++i) {
                    if (used[i])
                        continue;
                    float d = Vector3.distance(java.getOffset(i), new Vector3(e[0], e[1], e[2]));
                    if (d < bestDistance) {
                        bestDistance = d;
                        best = i;
                    }
                }
            }
            used[best] = true;
            float depthError = Math.abs(java.getDepth(best) - e[6]);
            float normalDot = Vector3.dot(java.getNormal(best), new Vector3(e[3], e[4], e[5]));
            tally.worstDepthError = Math.max(tally.worstDepthError, depthError);
            tally.worstOffsetError = Math.max(tally.worstOffsetError, bestDistance);
            if (bestDistance > tolerance || depthError > tolerance || !(normalDot > 1 - tolerance))
                return "contact " + best + " of " + java + "\n      vs bepu " + Arrays.toString(e) + " (normal dot " + normalDot + ")\n      bepu: " + Arrays.deepToString(expected);
        }
        return null;
    }

    /**
     * Replays the order in which bepu tested child pairs ("order a0 b0 a1 b1 ...", original pair order): overlaps of
     * each task child A are sorted by where bepu tested them; children bepu didn't test go last.
     */
    static CompoundCollisions.OverlapOrder bepuOrder(String field, boolean flip) {
        String text = field.trim().substring("order".length()).trim();
        Map<Long, Integer> rank = new java.util.HashMap<>();
        if (!text.isEmpty()) {
            String[] tokens = text.split(" ");
            for (int i = 0; i + 1 < tokens.length; i += 2) {
                int childA = Integer.parseInt(tokens[i]), childB = Integer.parseInt(tokens[i + 1]);
                int taskA = flip ? childB : childA, taskB = flip ? childA : childB;
                rank.putIfAbsent(((long) taskA << 32) | taskB, i / 2);
            }
        }
        return (taskChildIndexA, overlaps) -> {
            Integer[] values = new Integer[overlaps.count];
            for (int i = 0; i < values.length; ++i)
                values[i] = overlaps.get(i);
            Arrays.sort(values, java.util.Comparator.comparingInt(v -> rank.getOrDefault(((long) taskChildIndexA << 32) | v, Integer.MAX_VALUE)));
            overlaps.clear();
            for (Integer v : values)
                overlaps.add(v);
        };
    }

    /**
     * Allowed unexplained differing cases per pair kind (out of 60): contacts on vertices shared by several triangles,
     * where a last bit difference flips bepu's 1e-6 infringement test and a different triangle blocks.
     */
    private static final int ALLOWED_FAILURES = 2;

    @Test
    void compoundPairsMatchBepu() throws IOException {
        // Sphere-triangle children (spheres against meshes, triangles against compounds of spheres) would differ by the
        // deliberate back face deviation (decision 15), which BepuReferenceTest checks; reproduce bepu here so the rest
        // of the pipeline is compared exactly.
        SphereTriangleTester.referenceBackFaceTest = true;
        try {
            compareCompoundPairs();
        } finally {
            SphereTriangleTester.referenceBackFaceTest = false;
        }
    }

    private void compareCompoundPairs() throws IOException {
        Map<String, Tally> tallies = new TreeMap<>();
        Shapes shapes = new Shapes();
        CompoundCollisions collisions = new CompoundCollisions(CollisionTaskRegistry.createDefault(), shapes);
        for (String line : BepuReferenceTest.readLines("compound-pairs.txt.gz")) {
            String[] f = line.split(" ; ");
            String kind = f[0].charAt(0) + "-" + f[1].charAt(0);
            IShape a = parseShape(f[0], shapes), b = parseShape(f[1], shapes);
            float margin = Float.parseFloat(f[2]);
            Vector3 offsetB = vector(f[3]);
            Quaternion qa = quaternion(f[4]), qb = quaternion(f[5]);
            Vector3 linearA = vector(f[6]), angularA = vector(f[7]), linearB = vector(f[8]), angularB = vector(f[9]);
            float maximumExpansion = Float.parseFloat(f[10]);
            boolean flip = a.typeId() > b.typeId();
            collisions.overlapOrder = bepuOrder(f[11], flip);
            Map<Long, String> bepuChildren = new java.util.HashMap<>();
            String childText = f[12].trim().substring("children".length()).trim();
            if (!childText.isEmpty()) {
                for (String child : childText.split(" \\| ")) {
                    String[] tokens = child.trim().split(" ", 3);
                    bepuChildren.put(((long) Integer.parseInt(tokens[0]) << 32) | Integer.parseInt(tokens[1]), tokens[2]);
                }
            }
            String[] header = f[13].trim().split(" ");
            boolean expectedConvex = header[0].equals("C");
            int expectedCount = Integer.parseInt(header[1]);
            float[][] expected = new float[expectedCount][];
            for (int i = 0; i < expectedCount; ++i)
                expected[i] = floats(f[14 + i]);
            Vector3 relativeLinear = new Vector3().sub(linearA, linearB);
            // Raw child manifolds against bepu's: a difference there comes from the convex testers (compared by
            // BepuReferenceTest, where hull and cylinder pairs diverge in a small fraction of cases), not from this pipeline.
            java.util.Set<Long> testedChildren = new java.util.HashSet<>();
            boolean[] childDiverged = {false};
            BepuReferenceTest.Tally childTally = new BepuReferenceTest.Tally();
            CompoundCollisions.ChildCallbacks childCheck = new CompoundCollisions.ChildCallbacks() {
                @Override
                public boolean allowChild(int childIndexA, int childIndexB) {
                    return true;
                }

                @Override
                public boolean configureChild(int childIndexA, int childIndexB, ConvexContactManifold childManifold) {
                    long key = ((long) childIndexA << 32) | childIndexB;
                    testedChildren.add(key);
                    String text = bepuChildren.get(key);
                    if (text == null)
                        return true;
                    float[] v = floats(text);
                    int count = (int) v[0];
                    float[][] contacts = new float[count][];
                    for (int c = 0; c < count; ++c)
                        contacts[c] = Arrays.copyOfRange(v, 4 + 5 * c, 9 + 5 * c);
                    int featureMismatches = childTally.featureMismatch;
                    if (BepuReferenceTest.compare(childManifold, count, new Vector3(v[1], v[2], v[3]), contacts, 2e-3f, childTally) != null
                            || childTally.featureMismatch != featureMismatches)
                        childDiverged[0] = true;
                    return true;
                }
            };
            IContactManifold manifold = collisions.test(a, b, margin, offsetB, qa, qb, relativeLinear, angularA, angularB, DT, maximumExpansion, childCheck);
            Tally tally = tallies.computeIfAbsent(kind, k -> new Tally());
            if (childDiverged[0])
                ++tally.childDiverged;
            ++tally.cases;
            if (expectedCount > 0)
                ++tally.withContacts;
            if (expectedCount > 0 && !expectedConvex)
                ++tally.nonconvex;
            String failure = compare(manifold, expectedConvex, expectedCount, expected, 2e-3f, tally);
            if (!testedChildren.equals(bepuChildren.keySet()))
                failure = "overlaps: java tested " + testedChildren.size() + " child pairs, bepu " + bepuChildren.size();
            else if (failure != null && childDiverged[0]) {
                ++tally.childDivergedDiffering;
                failure = null;
            }
            if (failure != null) {
                if (failure.startsWith("overlaps"))
                    ++tally.overlapMismatch;
                else if (failure.startsWith("count"))
                    ++tally.countMismatch;
                else if (failure.startsWith("kind"))
                    ++tally.kindMismatch;
                else
                    ++tally.contactMismatch;
                if (tally.firstFailure == null)
                    tally.firstFailure = failure + "\n      input: " + String.join(" ; ", Arrays.copyOf(f, 13));
            }
        }
        StringBuilder report = new StringBuilder();
        for (var entry : tallies.entrySet()) {
            Tally t = entry.getValue();
            report.append(String.format("%s: %d cases (%d with contacts, %d nonconvex), mismatches: overlaps %d, kind %d, count %d, contact %d, unmatched ids %d; child manifolds diverged in %d (%d differing results); worst depth %.2g, worst offset %.2g%n",
                    entry.getKey(), t.cases, t.withContacts, t.nonconvex, t.overlapMismatch, t.kindMismatch, t.countMismatch, t.contactMismatch, t.idMismatch, t.childDiverged, t.childDivergedDiffering, t.worstDepthError, t.worstOffsetError));
            if (t.firstFailure != null)
                report.append("    first: ").append(t.firstFailure.length() > 3000 ? t.firstFailure.substring(0, 3000) + "..." : t.firstFailure).append('\n');
        }
        System.out.println(report);
        assertEquals(45, tallies.size(), "every ordered convex-compound pair and compound-compound pair is covered");
        int cases = 0, childDivergedDiffering = 0;
        for (var entry : tallies.entrySet()) {
            Tally t = entry.getValue();
            cases += t.cases;
            childDivergedDiffering += t.childDivergedDiffering;
            // Bounds expansion and overlap finding are exact: the same child pairs must be tested.
            assertEquals(0, t.overlapMismatch, entry.getKey() + ": different child pairs tested than bepu\n" + report);
            assertTrue(t.failures() <= ALLOWED_FAILURES, entry.getKey() + ": " + t.failures() + " cases differ from bepu\n" + report);
            assertTrue(t.withContacts >= t.cases / 5, entry.getKey() + ": too few reference cases with contacts to be meaningful");
        }
        // Differences explained by a diverged child manifold (convex tester rounding on hulls and cylinders) stay rare.
        assertTrue(childDivergedDiffering <= cases * 3 / 100, childDivergedDiffering + " cases differ through child manifolds\n" + report);
    }
}
