package com.codewalker.bepu.demos;

import com.codewalker.bepu.demos.scenes.ContinuousDetectionScene;
import com.codewalker.bepu.demos.scenes.MeshTerrainScene;
import com.codewalker.bepu.demos.scenes.MixedPileScene;
import com.codewalker.bepu.demos.scenes.PyramidScene;
import com.codewalker.bepu.demos.scenes.RagdollScene;
import com.codewalker.bepu.demos.scenes.JointsScene;
import com.codewalker.bepu.demos.scenes.TowerScene;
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

    private final List<Supplier<DemoScene>> sceneFactories = List.of(PyramidScene::new, MixedPileScene::new, TowerScene::new, JointsScene::new, MeshTerrainScene::new, RagdollScene::new, ContinuousDetectionScene::new);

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
    }

    /** Performs exactly one timestep (also works while paused). */
    public void step() {
        long start = System.nanoTime();
        scene.update(simulation, TIMESTEP);
        simulation.timestep(TIMESTEP, threadDispatcher);
        lastStepNanos = System.nanoTime() - start;
    }

    /** Launches a sphere from the origin along the direction. */
    public void shoot(Vector3 origin, Vector3 direction, float speed) {
        Vector3 velocity = direction.copy().normalize().scale(speed);
        BodyDescription description = BodyDescription.createConvexDynamic(new RigidPose(origin), new BodyVelocity(velocity), 5, simulation.shapes, new Sphere(0.5f));
        simulation.bodies.add(description);
    }

    /** Total number of bodies, awake or asleep. */
    public int bodyCount() {
        return simulation.bodies.getActiveCount() + simulation.bodies.getSleepingCount();
    }

    public int sleepingBodyCount() {
        return simulation.bodies.getSleepingCount();
    }

    public int constraintCount() {
        return simulation.solver.countConstraints();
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

    /** Visits every body (awake and sleeping, the latter dimmed) and static with its shape and pose. */
    public void forEachShape(ShapeView view) {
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
                visit(view, key, simulation.shapes.getShape(collidable.shape), set.poses[i],
                        kinematic ? ShapeView.Kind.KINEMATIC : ShapeView.Kind.DYNAMIC, setIndex == 0 ? color : dim(color));
            }
        }
        Statics statics = simulation.statics;
        for (int i = 0; i < statics.count; ++i) {
            int handle = statics.indexToHandle[i];
            visit(view, CollidableReference.pack(CollidableMobility.STATIC, handle), simulation.shapes.getShape(statics.shapes[i]), statics.poses[i],
                    ShapeView.Kind.STATIC, 0x9A9A9A);
        }
    }

    private final RigidPose childPose = new RigidPose();

    /** Visits a collidable's shape, or each child of a compound with its world pose. */
    private void visit(ShapeView view, int packedReference, IShape shape, RigidPose pose, ShapeView.Kind kind, int color) {
        long key = (long) packedReference << 32;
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
        return "WASD/QE move, right mouse drag look, left click shoot, Space pause, N step, Tab/Shift+Tab scene, R restart";
    }
}
