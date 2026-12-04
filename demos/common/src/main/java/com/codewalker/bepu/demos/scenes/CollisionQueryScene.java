package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodyReference;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.physics.collisiondetection.CollisionBatcher;
import com.codewalker.bepu.physics.collisiondetection.ICollisionCallbacks;
import com.codewalker.bepu.physics.collisiondetection.IContactManifold;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/**
 * Box shaped queries against the simulation: each query finds the collidables whose bounding boxes it overlaps through
 * the broad phase, then tests each candidate with a {@link CollisionBatcher}. Queries touching something turn green,
 * the rest stay red, while boxes rain down on a bumpy mesh. Port of bepu's CollisionQueryDemo.
 */
public final class CollisionQueryScene extends DemoScene {
    private static final int WIDTH_IN_QUERIES = 5;
    private final Box[] queryBoxes = new Box[WIDTH_IN_QUERIES * WIDTH_IN_QUERIES];
    private final RigidPose[] queryPoses = new RigidPose[queryBoxes.length];
    private final boolean[] queryWasTouched = new boolean[queryBoxes.length];
    private CollisionBatcher batcher;

    @Override
    public String name() {
        return "Collision queries";
    }

    @Override
    public String controlsText() {
        return "box queries (broad phase overlaps, then a collision batcher): green when touching something";
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(0, 7, 20);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 7, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new DemoCallbacks.NarrowPhase(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    @Override
    public void initialize(Simulation simulation) {
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(new Box(100, 1, 100))));
        Random random = new Random(5);
        Box shapeToDrop = new Box(1, 1, 1);
        TypedIndex shapeToDropIndex = simulation.shapes.add(shapeToDrop);
        for (int i = 0; i < 128; ++i) {
            Vector3 position = new Vector3(-5 + 10 * random.nextFloat(), 45 + 150 * random.nextFloat(), -5 + 10 * random.nextFloat());
            simulation.bodies.add(BodyDescription.createDynamic(new RigidPose(position), shapeToDrop.computeInertia(1), new CollidableDescription(shapeToDropIndex),
                    new BodyActivityDescription(0.01f)));
        }
        simulation.statics.add(new StaticDescription(new Vector3(), simulation.shapes.add(DemoMeshHelper.createDeformedPlane(20, 20,
                (x, y) -> new Vector3(x * 5 - 50, 3 * (float) (StrictMath.sin(x) * StrictMath.sin(y)), y * 5 - 50), new Vector3(1, 1, 1)))));

        float querySpacing = 3;
        Vector3 basePosition = new Vector3(0, 2, 0).sub(new Vector3(WIDTH_IN_QUERIES - 1, WIDTH_IN_QUERIES - 1, WIDTH_IN_QUERIES - 1).scale(querySpacing * 0.5f));
        basePosition.y = 2;
        for (int i = 0; i < WIDTH_IN_QUERIES; ++i) {
            for (int j = 0; j < WIDTH_IN_QUERIES; ++j) {
                int index = i * WIDTH_IN_QUERIES + j;
                queryBoxes[index] = new Box(1, 1, 1);
                Vector3 axis = new Vector3(i - 2.5f, 0, j - 2.5f).normalize();
                queryPoses[index] = new RigidPose(basePosition.copy().add(querySpacing * i, 0, querySpacing * j), Quaternion.createFromAxisAngle(axis, i * j + 0.7457f));
            }
        }
        // Any manifold with a contact of nonnegative depth means the query touches something.
        batcher = new CollisionBatcher(simulation.shapes, simulation.narrowPhase.collisionTaskRegistry, 0, new ICollisionCallbacks() {
            @Override
            public void onPairCompleted(int pairId, IContactManifold manifold) {
                for (int i = 0; i < manifold.count(); ++i) {
                    if (manifold.getDepth(i) >= 0) {
                        queryWasTouched[pairId] = true;
                        break;
                    }
                }
            }
        });
    }

    @Override
    public void update(Simulation simulation, float dt) {
        java.util.Arrays.fill(queryWasTouched, false);
        Vector3 min = new Vector3(), max = new Vector3(), offset = new Vector3();
        for (int queryIndex = 0; queryIndex < queryBoxes.length; ++queryIndex) {
            Box box = queryBoxes[queryIndex];
            RigidPose queryPose = queryPoses[queryIndex];
            box.computeBounds(queryPose.orientation, min, max);
            min.add(queryPose.position);
            max.add(queryPose.position);
            int pairId = queryIndex;
            simulation.broadPhase.getOverlaps(min, max, reference -> {
                RigidPose pose;
                TypedIndex shapeIndex;
                if (reference.mobility() == CollidableMobility.STATIC) {
                    pose = simulation.statics.getPose(reference.staticHandle());
                    shapeIndex = simulation.statics.getShape(reference.staticHandle());
                } else {
                    BodyReference body = simulation.bodies.getBodyReference(reference.bodyHandle());
                    pose = body.getPose();
                    shapeIndex = body.getCollidable().shape;
                }
                batcher.add(simulation.shapes.getShape(shapeIndex), box, offset.sub(queryPose.position, pose.position), pose.orientation, queryPose.orientation, 0, pairId);
            });
        }
        batcher.flush();
    }

    @Override
    public void drawShapes(Simulation simulation, ShapeSink shapes) {
        for (int i = 0; i < queryBoxes.length; ++i)
            shapes.shape(queryBoxes[i], queryPoses[i], queryWasTouched[i] ? 0x00FF00 : 0xFF0000);
    }
}
