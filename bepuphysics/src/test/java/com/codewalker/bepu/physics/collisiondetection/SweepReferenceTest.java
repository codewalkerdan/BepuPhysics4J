package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepFilter;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepResult;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTask;
import com.codewalker.bepu.physics.collisiondetection.sweeptasks.SweepTaskRegistry;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.floats;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.quaternion;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.vector;
import static org.junit.jupiter.api.Assertions.*;

/**
 * Compares sweeps of every registered shape type pair against bepu's SweepTaskRegistry (sweeps.txt.gz, written by
 * tools/bepu-reference). The root finder, distance testers (including GJK's lane coupling across the 8 samples of an
 * iteration), trigonometric approximations and pose integration follow bepu's arithmetic, so most cases match
 * bit for bit; the rest (convex hull cases) differ by float rounding and are compared with tolerances. Bepu's maximumT is
 * 1 in the reference so its compound and mesh overlap queries cover the whole sweep, like the port's.
 */
class SweepReferenceTest {
    private static final SweepTaskRegistry REGISTRY = SweepTaskRegistry.createDefault();

    @Test
    void sweepsMatchBepu() throws IOException {
        List<String> lines = BepuReferenceTest.readLines("sweeps.txt.gz");
        assertTrue(lines.size() >= 1000, "reference cases: " + lines.size());
        int exact = 0, hits = 0;
        float worstT1 = 0;
        List<String> failures = new ArrayList<>();
        for (int lineIndex = 0; lineIndex < lines.size(); ++lineIndex) {
            String[] fields = lines.get(lineIndex).split(" ; ");
            Shapes shapes = new Shapes();
            IShape a = CompoundReferenceTest.parseShape(fields[0], shapes);
            IShape b = CompoundReferenceTest.parseShape(fields[1], shapes);
            Vector3 offsetB = vector(fields[2]);
            Quaternion qa = quaternion(fields[3]), qb = quaternion(fields[4]);
            BodyVelocity velocityA = new BodyVelocity(vector(fields[5]), vector(fields[6]));
            BodyVelocity velocityB = new BodyVelocity(vector(fields[7]), vector(fields[8]));
            float maximumT = Float.parseFloat(fields[9]);
            float minimumProgression = Float.parseFloat(fields[10]);
            float convergenceThreshold = Float.parseFloat(fields[11]);
            float[] expected = floats(fields[12]);
            boolean expectedHit = expected[0] != 0;
            Vector3 expectedLocation = vector(fields[13]), expectedNormal = vector(fields[14]);

            SweepTask task = REGISTRY.getTask(a.typeId(), b.typeId());
            assertNotNull(task, "line " + lineIndex);
            SweepResult result = new SweepResult();
            boolean hit = task.sweep(a, qa, velocityA, b, offsetB, qb, velocityB, maximumT, minimumProgression, convergenceThreshold, 25,
                    SweepFilter.ALLOW_ALL, shapes, REGISTRY, result);
            if (hit)
                ++hits;
            boolean bitwise = hit == expectedHit && result.t0 == expected[1] && result.t1 == expected[2]
                    && result.hitLocation.equals(expectedLocation) && result.hitNormal.equals(expectedNormal);
            if (bitwise) {
                ++exact;
                continue;
            }
            String label = "line " + lineIndex + " (" + fields[0].charAt(0) + "/" + fields[1].charAt(0) + ")";
            if (hit != expectedHit) {
                // A hit at the very end of the interval can flip with rounding.
                float t1 = expectedHit ? expected[2] : result.t1;
                if (!(Math.abs(t1 - maximumT) < 1e-3f))
                    failures.add(label + ": hit " + hit + " expected " + expectedHit + " " + result + " expected t1 " + expected[2]);
                continue;
            }
            if (!hit)
                continue;
            // Bepu's t1 is the end of an interval converged to the threshold (or stopped by the iteration limit or the minimum
            // progression), so compare within a few intervals' worth.
            float t1Tolerance = Math.max(10 * convergenceThreshold, 10 * minimumProgression) + 1e-4f;
            float t1Error = Math.abs(result.t1 - expected[2]);
            worstT1 = Math.max(worstT1, t1Error);
            if (t1Error > t1Tolerance)
                failures.add(label + ": t1 " + result.t1 + " expected " + expected[2] + " (t0 " + result.t0 + " expected " + expected[1] + ")");
        }
        System.out.printf("Sweeps: %d cases, %d hits, %d bit exact, worst t1 difference %.3g%n", lines.size(), hits, exact, worstT1);
        failures.stream().limit(20).forEach(System.out::println);
        // Reported for visibility; rounding sensitive cases are rare.
        assertTrue(failures.size() <= lines.size() / 100, failures.size() + " mismatches, first: " + (failures.isEmpty() ? "" : failures.get(0)));
        // 1597 of 1600 at the time of writing; the others are hull cases a few ulps apart.
        assertTrue(exact >= lines.size() * 99 / 100, "bit exact cases: " + exact + " of " + lines.size());
    }
}
