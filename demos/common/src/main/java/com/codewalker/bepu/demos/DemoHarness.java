package com.codewalker.bepu.demos;

import com.codewalker.bepu.demos.scenes.*;
import com.codewalker.bepu.physics.BodyDescription;
import com.codewalker.bepu.physics.BodySet;
import com.codewalker.bepu.physics.BodyVelocity;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.Simulation;
import com.codewalker.bepu.utilities.threading.IThreadDispatcher;
import com.codewalker.bepu.utilities.threading.ThreadDispatcher;
import com.codewalker.bepu.physics.Statics;
import com.codewalker.bepu.physics.collidables.Collidable;
import com.codewalker.bepu.physics.collidables.CollidableMobility;
import com.codewalker.bepu.physics.collidables.CollidableReference;
import com.codewalker.bepu.physics.collidables.CompoundChild;
import com.codewalker.bepu.physics.collidables.ICompoundShape;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.physics.collidables.TypedIndex;
import com.codewalker.bepu.utilities.Vector3;

import java.util.List;
import java.util.function.Supplier;

/**
 * Shared demo driver: owns the current scene and simulation, runs fixed timesteps, and exposes the scene to viewers.
 * Viewers call {@link #update(float)} once per rendered frame and {@link #forEachShape(ShapeView)} to draw.
 */
public final class DemoHarness {
    public static final float TIMESTEP = 1 / 60f;
    private static final int MAX_STEPS_PER_FRAME = 4;

    private final List<Supplier<DemoScene>> sceneFactories = List.of(PyramidScene::new, MixedPileScene::new, TowerScene::new, JointsScene::new, MeshTerrainScene::new, RagdollScene::new, ContinuousDetectionScene::new, VehicleScene::new,
            ColosseumScene::new, PlanetScene::new, PerBodyGravityScene::new, CompoundScene::new, RopeStabilityScene::new, SubsteppingScene::new,
            ChainFountainScene::new, RopeTwistScene::new, FrictionScene::new, BouncinessScene::new, BlockChainScene::new,
            RagdollTubeScene::new, ClothScene::new, NewtScene::new, DancerScene::new, PlumpDancerScene::new, RayCastingScene::new, SweepScene::new, CollisionQueryScene::new, ContactEventsScene::new, CollisionTrackingScene::new, SolverContactEnumerationScene::new, TankScene::new, CharacterScene::new);

    /** Number of available scenes. */
    public int sceneCount() {
        return sceneFactories.size();
    }
    private int sceneIndex;
    private DemoScene scene;
    private Simulation simulation;
    private float accumulator;
    private boolean paused;
    private long lastStepNanos;
    private TypedIndex projectileShape;

    /**
     * Steps scenes on {@code -Dbepu.threads} threads, by default min(8, processors): the demo scenes are small, and on
     * a 16 core machine more threads than that made them slower (see PORTING_STATUS.md, decision 20).
     */
    public DemoHarness() {
        int threads = Integer.getInteger("bepu.threads", Math.min(8, Runtime.getRuntime().availableProcessors()));
        threadDispatcher = threads > 1 ? new ThreadDispatcher(threads) : null;
        loadScene(0);
    }

    public void loadScene(int index) {
        sceneIndex = Math.floorMod(index, sceneFactories.size());
        scene = sceneFactories.get(sceneIndex).get();
        scene.setInput(input);
        scene.setCamera(camera);
        scene.setThreadDispatcher(threadDispatcher);
        simulation = scene.createSimulation();
        scene.initialize(simulation);
        projectileShape = simulation.shapes.add(new Sphere(0.5f));
        accumulator = 0;
    }

    public void nextScene() {
        loadScene(sceneIndex + 1);
    }

    public void previousScene() {
        loadScene(sceneIndex - 1);
    }

    public void restartScene() {
        loadScene(sceneIndex);
    }

    public DemoScene scene() {
        return scene;
    }

    public Simulation simulation() {
        return simulation;
    }

    public boolean isPaused() {
        return paused;
    }

    public void togglePause() {
        paused = !paused;
    }

    /** Time spent in the last simulation step, in milliseconds. */
    public double lastStepMillis() {
        return lastStepNanos / 1e6;
    }

    /** Advances the simulation by the elapsed real time using fixed steps. */
    public void update(float elapsedSeconds) {
        if (paused)
            return;
        accumulator += Math.min(elapsedSeconds, 0.25f);
        int steps = 0;
        while (accumulator >= TIMESTEP && steps < MAX_STEPS_PER_FRAME) {
            step();
            accumulator -= TIMESTEP;
            ++steps;
        }
        if (steps == MAX_STEPS_PER_FRAME)
            accumulator = 0;
    }

    private IThreadDispatcher threadDispatcher;

    /** Number of threads timesteps run on. */
    public int threadCount() {
        return threadDispatcher == null ? 1 : threadDispatcher.threadCount();
    }

    /** The dispatcher timesteps run on; null steps on the calling thread only. */
    public IThreadDispatcher threadDispatcher() {
        return threadDispatcher;
    }

    public void setThreadDispatcher(IThreadDispatcher threadDispatcher) {
        this.threadDispatcher = threadDispatcher;
        scene.setThreadDispatcher(threadDispatcher);
    }

    /** Performs exactly one timestep (also works while paused). */
    public void step() {
        long start = System.nanoTime();
        scene.update(simulation, TIMESTEP);
        simulation.timestep(TIMESTEP, threadDispatcher);
        lastStepNanos = System.nanoTime() - start;
    }

    /** The scene's name, followed by its control help if it has any (for window titles and HUDs). */
    public String sceneTitle() {
        String controls = scene.controlsText();
        return controls == null ? scene.name() : scene.name() + " | " + controls;
    }

    /** Keys held in the viewer; viewers set it every frame, scenes read it. */
    public final DemoInput input = new DemoInput();

    /** The viewer's camera; scenes can read and move it. */
    public final FreeCamera camera = new FreeCamera();

    /** Moves the camera to the scene's start position. */
    public void resetCamera() {
        camera.lookAt(scene.cameraPosition(), scene.cameraTarget());
    }

    /** Forwards a letter key press ('A' to 'Z') the viewer doesn't use itself to the scene; true if the scene used it. */
    public boolean keyPressed(char key) {
        return scene.keyPressed(Character.toUpperCase(key));
    }

    /** Collects the scene's debug lines. */
    public void forEachLine(LineSink lines) {
        scene.drawLines(simulation, lines);
    }

    /** True while the scene uses WASD/Shift/B itself; viewers then don't move the free camera with them. */
    public boolean usesDrivingKeys() {
        return scene.usesDrivingKeys();
    }

    /** Forwards the control toggle key (C) to the scene. */
    public void toggleControl() {
        scene.toggleControl();
    }

    private final Vector3 followAnchor = new Vector3(), followHeading = new Vector3();

    /**
     * Keeps the camera behind whatever the scene follows (bepu's car demo camera: {@link #FOLLOW_DISTANCE} back along
     * the view direction from the anchor), turning its yaw toward the followed heading so it ends up behind it. Mouse
     * look still works and drifts back. Returns false, leaving the camera alone, if the scene follows nothing.
     */
    public boolean followCamera(FreeCamera camera, float dt) {
        if (!scene.cameraFollowTarget(followAnchor, followHeading))
            return false;
        float horizontal = (float) Math.sqrt(followHeading.x * followHeading.x + followHeading.z * followHeading.z);
        if (horizontal > 0.1f && dt > 0) {
            float targetYaw = (float) StrictMath.atan2(-followHeading.x, -followHeading.z);
            float difference = (float) Math.IEEEremainder(targetYaw - camera.yaw, 2 * Math.PI);
            camera.yaw += difference * (1 - (float) StrictMath.exp(-2.5f * dt));
        }
        Vector3 forward = camera.forward(new Vector3());
        camera.position.set(followAnchor).addScaled(forward, -FOLLOW_DISTANCE);
        return true;
    }

    /** Distance from the followed anchor to the camera. */
    public static final float FOLLOW_DISTANCE = 8;

    /** Launches a sphere from the origin along the direction. */
    public void shoot(Vector3 origin, Vector3 direction, float speed) {
        if (scene.shoot(simulation, origin, direction))
            return;
        Vector3 velocity = direction.copy().normalize().scale(speed);
        BodyDescription description = BodyDescription.createConvexDynamic(new RigidPose(origin), new BodyVelocity(velocity), 5, simulation.shapes, new Sphere(0.5f));
        simulation.bodies.add(description);
    }

    /** Total number of bodies, awake or asleep, including the scene's extra simulations. */
    public int bodyCount() {
        int count = simulation.bodies.getActiveCount() + simulation.bodies.getSleepingCount();
        for (Simulation extra : scene.extraSimulations())
            count += extra.bodies.getActiveCount() + extra.bodies.getSleepingCount();
        return count;
    }

    public int sleepingBodyCount() {
        int count = simulation.bodies.getSleepingCount();
        for (Simulation extra : scene.extraSimulations())
            count += extra.bodies.getSleepingCount();
        return count;
    }

    public int constraintCount() {
        int count = simulation.solver.countConstraints();
        for (Simulation extra : scene.extraSimulations())
            count += extra.solver.countConstraints();
        return count;
    }

    private static final int[] PALETTE = {0xE76F51, 0xF4A261, 0xE9C46A, 0x2A9D8F, 0x8AB17D, 0x6D8EC8, 0xB07CC6, 0xD97A9A};

    private static int colorFor(int handle) {
        int h = handle * 0x9E3779B1;
        return PALETTE[(h >>> 28) & 7];
    }

    /** Blends a color halfway toward grey; used for sleeping bodies. */
    private static int dim(int rgb) {
        int r = ((rgb >> 16) & 0xFF) / 2 + 0x30, g = ((rgb >> 8) & 0xFF) / 2 + 0x30, b = (rgb & 0xFF) / 2 + 0x30;
        return (r << 16) | (g << 8) | b;
    }

    /**
     * Visits every body (awake and sleeping, the latter dimmed) and static with its shape and pose, in the main simulation
     * and then the scene's extra simulations.
     */
    public void forEachShape(ShapeView view) {
        visitSimulation(view, simulation, 0);
        List<Simulation> extras = scene.extraSimulations();
        for (int i = 0; i < extras.size(); ++i)
            visitSimulation(view, extras.get(i), i + 1);
        // Scene drawn shapes get simulation index 0xFFF and their draw order as the collidable part of the key.
        long cosmeticBits = 0xFFFL << 20;
        int[] slot = {0};
        scene.drawShapes(simulation, (shape, pose, rgb) -> visit(view, simulation, cosmeticBits, slot[0]++, shape, pose, ShapeView.Kind.KINEMATIC, rgb));
    }

    /** Keys get the simulation index in bits 20 to 31 of their low half, below which is the compound child index + 1. */
    private void visitSimulation(ShapeView view, Simulation simulation, int simulationIndex) {
        long simulationBits = (long) simulationIndex << 20;
        BodySet[] sets = simulation.bodies.sets;
        for (int setIndex = 0; setIndex < sets.length; ++setIndex) {
            BodySet set = sets[setIndex];
            if (set == null)
                continue;
            for (int i = 0; i < set.count; ++i) {
                Collidable collidable = set.collidables[i];
                if (!collidable.shape.exists())
                    continue;
                int handle = set.indexToHandle[i];
                boolean kinematic = set.localInertias[i].isKinematic();
                int key = CollidableReference.pack(kinematic ? CollidableMobility.KINEMATIC : CollidableMobility.DYNAMIC, handle);
                int color = kinematic ? 0x4FA3E0 : colorFor(handle);
                visit(view, simulation, simulationBits, key, simulation.shapes.getShape(collidable.shape), set.poses[i],
                        kinematic ? ShapeView.Kind.KINEMATIC : ShapeView.Kind.DYNAMIC, setIndex == 0 ? color : dim(color));
            }
        }
        Statics statics = simulation.statics;
        for (int i = 0; i < statics.count; ++i) {
            int handle = statics.indexToHandle[i];
            visit(view, simulation, simulationBits, CollidableReference.pack(CollidableMobility.STATIC, handle), simulation.shapes.getShape(statics.shapes[i]), statics.poses[i],
                    ShapeView.Kind.STATIC, 0x9A9A9A);
        }
    }

    private final RigidPose childPose = new RigidPose();

    /** Visits a collidable's shape, or each child of a compound with its world pose. */
    private void visit(ShapeView view, Simulation simulation, long simulationBits, int packedReference, IShape shape, RigidPose pose, ShapeView.Kind kind, int color) {
        long key = ((long) packedReference << 32) | simulationBits;
        if (shape instanceof ICompoundShape compound) {
            for (int i = 0; i < compound.childCount(); ++i) {
                CompoundChild child = compound.getChild(i);
                CompoundChild.getRotatedChildPose(child.localPosition, child.localOrientation, pose.orientation, childPose.position, childPose.orientation);
                childPose.position.add(pose.position);
                view.visit(key | (i + 1), simulation.shapes.getShape(child.shapeIndex), childPose, kind, color);
            }
        } else {
            view.visit(key, shape, pose, kind, color);
        }
    }

    public static String helpText() {
        return "WASD/QE move, right mouse drag look, left click shoot, Space pause, N step, Tab/Shift+Tab scene, R restart"
                + " | Vehicles: WASD drive, Shift boost, B brake, C free camera";
    }
}
