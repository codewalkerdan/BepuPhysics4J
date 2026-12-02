package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.ISweepHitHandler;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.TestCallbacks;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.IConvexShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.quaternion;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.vector;
import static org.junit.jupiter.api.Assertions.*;

/**
 * Compares {@link Simulation#sweep} against bepu's Simulation.Sweep (simulation-sweeps.txt.gz, written by
 * tools/bepu-reference): random convex shapes swept through a scene of statics and kinematic bodies of every shape type,
 * once reporting every hit and once keeping only the closest (which lowers maximumT during the traversal).
 */
class SimulationSweepReferenceTest {

    /** A hit as text: "t location normal", or "Z" at t = 0. */
    private static final class Recorder implements ISweepHitHandler {
        final Map<Integer, String> hits = new LinkedHashMap<>();
        final boolean closest;

        Recorder(boolean closest) {
            this.closest = closest;
        }

        @Override
        public void onHit(FloatRef maximumT, float t, Vector3 hitLocation, Vector3 hitNormal, CollidableReference collidable) {
            if (closest) {
                if (t >= maximumT.value)
                    return;
                maximumT.value = t;
                hits.clear();
            }
            hits.put(collidable.packed(), t + " " + text(hitLocation) + " " + text(hitNormal));
        }

        @Override
        public void onHitAtZeroT(FloatRef maximumT, CollidableReference collidable) {
            if (closest) {
                maximumT.value = 0;
                hits.clear();
            }
            hits.put(collidable.packed(), "Z");
        }
    }

    private static String text(Vector3 v) {
        return v.x + " " + v.y + " " + v.z;
    }

    private static Map<Integer, String> parseHits(String field) {
        Map<Integer, String> hits = new LinkedHashMap<>();
        if (field.isBlank())
            return hits;
        for (String hit : field.split(" \\| ")) {
            String[] parts = hit.trim().split(" ", 2);
            String[] values = parts[1].split(" ");
            if (values[0].equals("Z")) {
                hits.put(Integer.parseUnsignedInt(parts[0]), "Z");
            } else {
                StringBuilder canonical = new StringBuilder(Float.toString(Float.parseFloat(values[0])));
                for (int i = 1; i < values.length; ++i)
                    canonical.append(' ').append(Float.parseFloat(values[i]));
                hits.put(Integer.parseUnsignedInt(parts[0]), canonical.toString());
            }
        }
        return hits;
    }

    private static float hitT(String hit) {
        return hit.equals("Z") ? 0 : Float.parseFloat(hit.split(" ")[0]);
    }

    @Test
    void simulationSweepsMatchBepu() throws IOException {
        List<String> lines = BepuReferenceTest.readLines("simulation-sweeps.txt.gz");
        Simulation simulation = TestCallbacks.create(8, 1);
        Shapes sweptShapes = new Shapes();
        int sweeps = 0, totalHits = 0, exactHits = 0, exactClosest = 0, bepuMissedClosest = 0;
        List<String> failures = new ArrayList<>();
        for (String line : lines) {
            String[] fields = line.split(" ; ");
            switch (fields[0]) {
                case "static", "body" -> {
                    TypedIndex shape = simulation.shapes.add(CompoundReferenceTest.parseShape(fields[1], simulation.shapes));
                    RigidPose pose = new RigidPose(vector(fields[2]), quaternion(fields[3]));
                    if (fields[0].equals("static"))
                        simulation.statics.add(new StaticDescription(pose, shape));
                    else
                        simulation.bodies.add(BodyDescription.createKinematic(pose, new CollidableDescription(shape, 0.1f), new BodyActivityDescription(-1)));
                }
                case "sweep" -> {
                    IConvexShape shape = (IConvexShape) CompoundReferenceTest.parseShape(fields[1], sweptShapes);
                    RigidPose pose = new RigidPose(vector(fields[2]), quaternion(fields[3]));
                    BodyVelocity velocity = new BodyVelocity(vector(fields[4]), vector(fields[5]));
                    Map<Integer, String> expectedAll = parseHits(fields.length > 6 ? fields[6] : "");
                    Map<Integer, String> expectedClosest = parseHits(fields.length > 7 ? fields[7] : "");
                    Recorder all = new Recorder(false), closest = new Recorder(true);
                    simulation.sweep(shape, pose, velocity, 1, all);
                    simulation.sweep(shape, pose, velocity, 1, closest);
                    String label = "sweep " + sweeps + " (" + fields[1].charAt(0) + ")";
                    totalHits += expectedAll.size();
                    if (!all.hits.keySet().equals(expectedAll.keySet()))
                        failures.add(label + ": hit " + all.hits.keySet() + " expected " + expectedAll.keySet());
                    for (var entry : expectedAll.entrySet()) {
                        String actual = all.hits.get(entry.getKey());
                        if (entry.getValue().equals(actual))
                            ++exactHits;
                        else if (actual != null && Math.abs(hitT(actual) - hitT(entry.getValue())) > 1e-3f)
                            failures.add(label + " collidable " + entry.getKey() + ": " + actual + " expected " + entry.getValue());
                    }
                    // The closest hit must be the earliest of bepu's all hits pass. Bepu's own closest hit pass can miss it:
                    // once maximumT is lowered, its compound and mesh child queries cover only maximumT^2 of the motion
                    // (PORTING_STATUS.md decision 17), which the port doesn't reproduce.
                    Integer earliest = null;
                    for (var entry : expectedAll.entrySet())
                        if (earliest == null || hitT(entry.getValue()) < hitT(expectedAll.get(earliest)))
                            earliest = entry.getKey();
                    if (earliest == null) {
                        if (!closest.hits.isEmpty())
                            failures.add(label + " closest: " + closest.hits + " expected no hit");
                    } else if (closest.hits.size() != 1 || !expectedAll.containsKey(closest.hits.keySet().iterator().next())
                            // Ties (several collidables touching at t = 0) may resolve to any of them.
                            || Math.abs(hitT(expectedAll.get(closest.hits.keySet().iterator().next())) - hitT(expectedAll.get(earliest))) > 1e-3f
                            || Math.abs(hitT(closest.hits.values().iterator().next()) - hitT(expectedAll.get(earliest))) > 1e-3f) {
                        failures.add(label + " closest: " + closest.hits + " expected " + earliest + "=" + expectedAll.get(earliest));
                    }
                    if (!expectedAll.isEmpty()) {
                        if (expectedClosest.equals(closest.hits))
                            ++exactClosest;
                        else if (!expectedClosest.keySet().equals(closest.hits.keySet()))
                            ++bepuMissedClosest;
                    }
                    ++sweeps;
                }
                default -> fail("unexpected line " + line);
            }
        }
        System.out.printf("Simulation sweeps: %d sweeps, %d hits, %d bit exact hits, %d bit exact closest hits, %d closest hits bepu's pruned pass missed%n",
                sweeps, totalHits, exactHits, exactClosest, bepuMissedClosest);
        failures.forEach(System.out::println);
        assertTrue(sweeps >= 300 && totalHits >= 150, sweeps + " sweeps, " + totalHits + " hits");
        assertTrue(exactHits >= totalHits * 95 / 100, exactHits + " of " + totalHits + " hits bit exact");
        assertTrue(failures.isEmpty(), failures.size() + " mismatches, first: " + (failures.isEmpty() ? "" : failures.get(0)));
    }
}
