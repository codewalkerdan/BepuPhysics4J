package com.codewalker.bepu.demos.scenes;

import com.codewalker.bepu.demos.DemoCallbacks;
import com.codewalker.bepu.demos.DemoMeshHelper;
import com.codewalker.bepu.demos.DemoScene;
import com.codewalker.bepu.demos.LineSink;
import com.codewalker.bepu.physics.BodyActivityDescription;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.IRayHitHandler;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.physics.SolveDescription;
import com.codewalker.bepu.physics.StaticDescription;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.CollidableDescription;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.ConvexHull;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.FloatRef;
import com.codewalker.bepu.utilities.Quaternion;
import com.codewalker.bepu.utilities.Vector3;

import java.util.Random;

/**
 * Casts thousands of rays into a cube of static and kinematic shapes above a mesh: rays spewed from inside the cube, a
 * perspective frustum and an orthographic wall, slowly rotating. Hits are drawn green (shaded by the hit normal) with the
 * normal in yellow, misses dark red. The sources cycle; 1/2/3 pick one, C toggles cycling, G toggles rotation, H
 * resets it. Port of bepu's RayCastingDemo (rays are cast on one thread with {@code Simulation.rayCast}; the port has
 * no ray batcher, and a quarter of bepu's ray counts keep it interactive).
 */
public final class RayCastingScene extends DemoScene {
    private record TestRay(Vector3 origin, Vector3 direction, float maximumT) {
    }

    private TestRay[][] raySources;
    private Vector3[] origins, directions;
    private float[] maximumTs, hitTs;
    private Vector3[] hitNormals;
    private int rayCount;
    private boolean shouldCycle = true, shouldRotate = true;
    private int raySourceIndex = 1, frameCount;
    private float rotation;
    private double lastCastMillis;
    private Simulation simulation;

    @Override
    public String name() {
        return "Ray casting";
    }

    @Override
    public String controlsText() {
        return String.format("source %d%s%s, %d rays in %.2f ms | 1/2/3 source, C cycle, G rotate, H reset rotation", raySourceIndex, shouldCycle ? " (cycling)" : "",
                shouldRotate ? " (rotating)" : "", rayCount, lastCastMillis);
    }

    @Override
    public Vector3 cameraPosition() {
        return new Vector3(-20, 13, -20);
    }

    @Override
    public Vector3 cameraTarget() {
        return new Vector3(0, 0, 0);
    }

    @Override
    public Simulation createSimulation() {
        return Simulation.create(new NoCollisionCallbacks(), new DemoCallbacks.PoseIntegrator(new Vector3(0, -10, 0)), new SolveDescription(8, 1));
    }

    private static Vector3 getDirection(Random random) {
        Vector3 direction = new Vector3();
        float length;
        do {
            direction.set(2 * random.nextFloat() - 1, 2 * random.nextFloat() - 1, 2 * random.nextFloat() - 1);
            length = direction.length();
        } while (length < 1e-7f);
        return direction.scale(1 / length);
    }

    @Override
    public void initialize(Simulation simulation) {
        this.simulation = simulation;
        Random random = new Random(5);
        Vector3[] points = new Vector3[16];
        for (int i = 0; i < points.length; ++i)
            points[i] = new Vector3(random.nextFloat(), random.nextFloat(), random.nextFloat());
        TypedIndex[] shapes = {simulation.shapes.add(new Box(0.5f, 1.5f, 1)), simulation.shapes.add(new Capsule(0, 0.5f)), simulation.shapes.add(new Sphere(0.5f)),
                simulation.shapes.add(new Cylinder(0.5f, 1)), simulation.shapes.add(new ConvexHull(points))};
        int width = 16, height = 16, length = 16;
        float spacing = 2.01f;
        float randomizationSpan = (spacing - 1) * 0.9f;
        float randomizationBase = randomizationSpan * -0.5f;
        for (int i = 0; i < width; ++i) {
            for (int j = 0; j < height; ++j) {
                for (int k = 0; k < length; ++k) {
                    Vector3 location = new Vector3(spacing * (i - width * 0.5f) + randomizationBase + random.nextFloat() * randomizationSpan,
                            spacing * (j - height * 0.5f) + randomizationBase + random.nextFloat() * randomizationSpan,
                            spacing * (k - length * 0.5f) + randomizationBase + random.nextFloat() * randomizationSpan);
                    Quaternion orientation = new Quaternion().set(-1 + 2 * random.nextFloat(), -1 + 2 * random.nextFloat(), -1 + 2 * random.nextFloat(),
                            0.01f + random.nextFloat()).normalize();
                    TypedIndex shape = shapes[(i + j + k) % 5];
                    if ((i + j + k) % 2 == 1)
                        simulation.bodies.add(BodyDescription.createKinematic(new RigidPose(location, orientation), new CollidableDescription(shape),
                                new BodyActivityDescription(-0.1f)));
                    else
                        simulation.statics.add(new StaticDescription(location, orientation, shape));
                }
            }
        }
        int planeWidth = 128, planeHeight = 128;
        simulation.statics.add(new StaticDescription(new Vector3(0, -10, 0), Quaternion.createFromAxisAngle(Vector3.unitY(), (float) Math.PI / 4),
                simulation.shapes.add(DemoMeshHelper.createDeformedPlane(planeWidth, planeHeight,
                        (x, y) -> new Vector3(x - planeWidth / 2, (float) (StrictMath.cos(x / 4f) * StrictMath.sin(y / 4f)), y - planeHeight / 2), new Vector3(1, 3, 1)))));

        raySources = new TestRay[3][];
        // Rays spewed all over the place, starting inside the shape cube.
        TestRay[] randomRays = new TestRay[1 << 12];
        for (int i = 0; i < randomRays.length; ++i) {
            float originScale = (float) Math.sqrt(random.nextDouble());
            Vector3 origin = getDirection(random).scale(originScale * width * spacing * 0.25f);
            randomRays[i] = new TestRay(origin, getDirection(random), 50);
        }
        raySources[0] = randomRays;
        // A perspective projection.
        int frustumRayWidth = 64, frustumRayHeight = 64;
        float aspectRatio = 1.6f, verticalFov = (float) Math.PI * 0.16f;
        float unitZScreenHeight = 2 * (float) StrictMath.tan(verticalFov / 2), unitZScreenWidth = unitZScreenHeight * aspectRatio;
        float spacingX = unitZScreenWidth / frustumRayWidth, spacingY = unitZScreenHeight / frustumRayHeight;
        float baseX = (spacingX - unitZScreenWidth) * 0.5f, baseY = (spacingY - unitZScreenHeight) * 0.5f;
        TestRay[] frustumRays = new TestRay[frustumRayWidth * frustumRayHeight];
        Vector3 frustumOrigin = new Vector3(0, 0, -50);
        for (int i = 0; i < frustumRayWidth; ++i) {
            for (int j = 0; j < frustumRayHeight; ++j) {
                Vector3 direction = new Vector3(baseX + i * spacingX, baseY + j * spacingY, 1);
                frustumRays[i * frustumRayHeight + j] = new TestRay(frustumOrigin.copy().addScaled(direction, 10), direction, 100);
            }
        }
        raySources[1] = frustumRays;
        // An orthographic wall of rays.
        int wallWidth = 64, wallHeight = 64;
        float wallSpacing = 0.2f;
        float wallBaseX = 0.5f * (wallSpacing - wallSpacing * wallWidth), wallBaseY = 0.5f * (wallSpacing - wallSpacing * wallHeight);
        TestRay[] wallRays = new TestRay[wallWidth * wallHeight];
        for (int i = 0; i < wallWidth; ++i)
            for (int j = 0; j < wallHeight; ++j)
                wallRays[i * wallHeight + j] = new TestRay(new Vector3(wallBaseX + wallSpacing * i, wallBaseY + wallSpacing * j, -50), new Vector3(0, 0, 1), 100);
        raySources[2] = wallRays;

        int maximumRayCount = Math.max(randomRays.length, Math.max(frustumRays.length, wallRays.length));
        origins = new Vector3[maximumRayCount];
        directions = new Vector3[maximumRayCount];
        hitNormals = new Vector3[maximumRayCount];
        maximumTs = new float[maximumRayCount];
        hitTs = new float[maximumRayCount];
        for (int i = 0; i < maximumRayCount; ++i) {
            origins[i] = new Vector3();
            directions[i] = new Vector3();
            hitNormals[i] = new Vector3();
        }
    }

    @Override
    public boolean keyPressed(char key) {
        switch (key) {
            case '1', '2', '3' -> {
                shouldCycle = false;
                raySourceIndex = key - '0';
            }
            case 'G' -> shouldRotate = !shouldRotate;
            case 'H' -> rotation = 0;
            default -> {
                return false;
            }
        }
        return true;
    }

    @Override
    public void toggleControl() {
        frameCount = 0;
        shouldCycle = !shouldCycle;
    }

    /** Keeps the closest hit of the ray currently being cast. */
    private final class HitHandler implements IRayHitHandler {
        int rayIndex;

        @Override
        public void onRayHit(Vector3 origin, Vector3 direction, FloatRef maximumT, float t, Vector3 normal, CollidableReference collidable, int childIndex) {
            maximumT.value = t;
            if (t < hitTs[rayIndex]) {
                hitTs[rayIndex] = t;
                hitNormals[rayIndex].set(normal);
            }
        }
    }

    private final HitHandler hitHandler = new HitHandler();

    @Override
    public void update(Simulation simulation, float dt) {
        if (++frameCount > 1 << 20)
            frameCount = 0;
        if (shouldRotate)
            rotation += ((float) Math.PI * 1e-2f * dt) % (2 * (float) Math.PI);
        if (shouldCycle)
            raySourceIndex = 1 + (frameCount / 256) % raySources.length;
        TestRay[] source = raySources[raySourceIndex - 1];
        rayCount = source.length;
        Quaternion transform = Quaternion.createFromAxisAngle(Vector3.unitY(), rotation);
        for (int i = 0; i < rayCount; ++i) {
            Quaternion.transform(source[i].origin(), transform, origins[i]);
            Quaternion.transform(source[i].direction(), transform, directions[i]);
            maximumTs[i] = source[i].maximumT();
            hitTs[i] = Float.MAX_VALUE;
        }
        long start = System.nanoTime();
        for (int i = 0; i < rayCount; ++i) {
            hitHandler.rayIndex = i;
            simulation.rayCast(origins[i], directions[i], maximumTs[i], hitHandler);
        }
        lastCastMillis = (System.nanoTime() - start) / 1e6;
    }

    @Override
    public void drawLines(Simulation simulation, LineSink lines) {
        Vector3 end = new Vector3(), normalEnd = new Vector3();
        for (int i = 0; i < rayCount; ++i) {
            if (hitTs[i] != Float.MAX_VALUE) {
                end.set(origins[i]).addScaled(directions[i], hitTs[i]);
                float diffuseLight = hitNormals[i].dot(new Vector3(0.57735f, 0.57735f, 0.57735f));
                if (diffuseLight < 0)
                    diffuseLight = -0.5f * diffuseLight;
                int green = (int) (255 * (0.2f + 0.8f * Math.min(1, diffuseLight)));
                lines.line(origins[i], end, green << 8);
                lines.line(end, normalEnd.set(end).add(hitNormals[i]), 0xFFFF00);
            } else {
                lines.line(origins[i], end.set(origins[i]).addScaled(directions[i], maximumTs[i]), 0x400000);
            }
        }
    }
}
