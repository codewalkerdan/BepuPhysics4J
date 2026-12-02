package com.codewalker.bepu.physics.collisiondetection;

import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Compound;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Shapes;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.quaternion;
import static com.codewalker.bepu.physics.collisiondetection.BepuReferenceTest.vector;
import static org.junit.jupiter.api.Assertions.*;

/** {@link CollisionBatcher}: standalone pair tests through the narrow phase's paths. */
class CollisionBatcherTest {

    /** Records each completed pair's manifold as text, and the child callbacks. */
    private static final class Recorder implements ICollisionCallbacks {
        final List<String> results = new ArrayList<>();
        final List<String> children = new ArrayList<>();
        int blockedChildA = -1;

        @Override
        public void onPairCompleted(int pairId, IContactManifold manifold) {
            results.add(pairId + " " + manifold);
        }

        @Override
        public void onChildPairCompleted(int pairId, int childA, int childB, ConvexContactManifold manifold) {
            children.add(pairId + " " + childA + " " + childB + " " + manifold.count);
        }

        @Override
        public boolean allowCollisionTesting(int pairId, int childA, int childB) {
            return childA != blockedChildA;
        }
    }

    @Test
    void convexPairsReportManifoldsInTheCallersOrder() {
        Shapes shapes = new Shapes();
        Recorder recorder = new Recorder();
        CollisionBatcher batcher = new CollisionBatcher(shapes, CollisionTaskRegistry.createDefault(), 1 / 60f, recorder);
        List<IContactManifold> manifolds = new ArrayList<>();
        // A box above a sphere (box-sphere is a flipped pair in bepu's task order): the normal points from B (sphere) up to A.
        ICollisionCallbacks check = (pairId, manifold) -> {
            assertEquals(7, pairId);
            assertEquals(1, manifold.count());
            assertEquals(1, manifold.getNormal(0).y, 1e-6f);
            assertEquals(0.25f, manifold.getDepth(0), 1e-6f);
            assertEquals(-1, manifold.getOffsetB().y);
            manifolds.add(manifold);
        };
        new CollisionBatcher(shapes, CollisionTaskRegistry.createDefault(), 1 / 60f, check)
                .add(new Box(2, 2, 2), new Sphere(0.25f), new Vector3(0, -1, 0), Quaternion.identity(), Quaternion.identity(), 0.1f, 7);
        assertEquals(1, manifolds.size(), "pairs complete during add");
        // Out of speculative range: an empty manifold, still reported.
        batcher.add(new Sphere(1), new Sphere(1), new Vector3(5, 0, 0), Quaternion.identity(), Quaternion.identity(), 0.1f, 3);
        batcher.flush();
        assertEquals(1, recorder.results.size());
        assertTrue(recorder.results.get(0).startsWith("3 ConvexContactManifold{count=0"), recorder.results.get(0));
    }

    @Test
    void compoundChildCallbacksFilterAndObserveChildPairs() {
        Shapes shapes = new Shapes();
        var sphere = shapes.add(new Sphere(0.5f));
        Compound compound = new Compound(new CompoundChild[]{
                new CompoundChild(new RigidPose(new Vector3(-1, 0, 0)), sphere),
                new CompoundChild(new RigidPose(new Vector3(1, 0, 0)), sphere)});
        Recorder recorder = new Recorder();
        CollisionBatcher batcher = new CollisionBatcher(shapes, CollisionTaskRegistry.createDefault(), 1 / 60f, recorder);
        // A wide box under both children: two child pairs, combined into one nonconvex manifold.
        batcher.add(compound, new Box(10, 1, 10), new Vector3(0, -0.9f, 0), Quaternion.identity(), Quaternion.identity(), 0.1f, 1);
        assertEquals(List.of("1 0 0 1", "1 1 0 1"), recorder.children);
        assertTrue(recorder.results.get(0).startsWith("1 "));
        recorder.children.clear();
        recorder.blockedChildA = 0;
        List<Integer> counts = new ArrayList<>();
        new CollisionBatcher(shapes, CollisionTaskRegistry.createDefault(), 1 / 60f, new ICollisionCallbacks() {
            @Override
            public void onPairCompleted(int pairId, IContactManifold manifold) {
                counts.add(manifold.count());
            }

            @Override
            public boolean allowCollisionTesting(int pairId, int childA, int childB) {
                return childA == 1;
            }
        }).add(compound, new Box(10, 1, 10), new Vector3(0, -0.9f, 0), Quaternion.identity(), Quaternion.identity(), 0.1f, 2);
        assertEquals(List.of(1), counts, "only child 1 is tested");
    }

    /** The batcher is the narrow phase's compound path: its manifolds equal CompoundCollisions' for bepu's reference pairs. */
    @Test
    void compoundPairsMatchTheNarrowPhasePath() throws IOException {
        Shapes shapes = new Shapes();
        CollisionTaskRegistry registry = CollisionTaskRegistry.createDefault();
        CompoundCollisions direct = new CompoundCollisions(registry, shapes);
        String[] batched = new String[1];
        CollisionBatcher batcher = new CollisionBatcher(shapes, registry, 1 / 60f, (pairId, manifold) -> batched[0] = manifold.toString());
        int count = 0;
        for (String line : BepuReferenceTest.readLines("compound-pairs.txt.gz")) {
            String[] f = line.split(" ; ");
            IShape a = CompoundReferenceTest.parseShape(f[0], shapes), b = CompoundReferenceTest.parseShape(f[1], shapes);
            float margin = Float.parseFloat(f[2]);
            Vector3 offsetB = vector(f[3]);
            Quaternion qa = quaternion(f[4]), qb = quaternion(f[5]);
            BodyVelocity velocityA = new BodyVelocity(vector(f[6]), vector(f[7])), velocityB = new BodyVelocity(vector(f[8]), vector(f[9]));
            float maximumExpansion = Float.parseFloat(f[10]);
            batcher.add(a, b, offsetB, qa, qb, velocityA, velocityB, margin, maximumExpansion, count);
            String expected = direct.test(a, b, margin, offsetB, qa, qb, new Vector3().sub(velocityA.linear, velocityB.linear), velocityA.angular,
                    velocityB.angular, 1 / 60f, maximumExpansion, CompoundCollisions.ALLOW_ALL).toString();
            assertEquals(expected, batched[0], "line " + count);
            ++count;
        }
        assertTrue(count > 500, "cases: " + count);
    }
}
