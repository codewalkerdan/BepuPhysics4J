package com.codewalker.bepu.demos.libgdx;

import com.badlogic.gdx.ApplicationAdapter;
import com.badlogic.gdx.Gdx;
import com.badlogic.gdx.Input;
import com.badlogic.gdx.InputAdapter;
import com.badlogic.gdx.backends.lwjgl3.Lwjgl3Application;
import com.badlogic.gdx.backends.lwjgl3.Lwjgl3ApplicationConfiguration;
import com.badlogic.gdx.graphics.Color;
import com.badlogic.gdx.graphics.GL20;
import com.badlogic.gdx.graphics.PerspectiveCamera;
import com.badlogic.gdx.graphics.Pixmap;
import com.badlogic.gdx.graphics.PixmapIO;
import com.badlogic.gdx.graphics.VertexAttributes;
import com.badlogic.gdx.graphics.g2d.BitmapFont;
import com.badlogic.gdx.graphics.g2d.SpriteBatch;
import com.badlogic.gdx.graphics.g3d.Environment;
import com.badlogic.gdx.graphics.g3d.Material;
import com.badlogic.gdx.graphics.g3d.Model;
import com.badlogic.gdx.graphics.g3d.ModelBatch;
import com.badlogic.gdx.graphics.g3d.ModelInstance;
import com.badlogic.gdx.graphics.g3d.attributes.ColorAttribute;
import com.badlogic.gdx.graphics.g3d.environment.DirectionalLight;
import com.badlogic.gdx.graphics.g3d.utils.ModelBuilder;
import com.badlogic.gdx.utils.ScreenUtils;
import com.codewalker.bepu.demos.DemoHarness;
import com.codewalker.bepu.demos.FreeCamera;
import com.codewalker.bepu.demos.ShapeView;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Vector3;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/** libGDX viewer: one ModelInstance per collidable, models cached per shape instance and color. */
public final class GdxDemo extends ApplicationAdapter {
    private final DemoHarness harness = new DemoHarness();
    private final FreeCamera freeCamera = harness.camera;
    private com.badlogic.gdx.graphics.glutils.ImmediateModeRenderer20 lineRenderer;
    private PerspectiveCamera camera;
    private ModelBatch modelBatch;
    private Environment environment;
    private SpriteBatch spriteBatch;
    private BitmapFont font;
    private final ModelBuilder modelBuilder = new ModelBuilder();
    /** Models keyed by shape instance, then by color. */
    private final Map<IShape, Map<Integer, Model>> models = new IdentityHashMap<>();
    /** One per drawn collidable, keyed by its packed key (a primitive long map: no boxing per body per frame). */
    private static final class Instance {
        ModelInstance instance;
        IShape shape;
        int color;
        long syncFrame;
    }

    private final com.badlogic.gdx.utils.LongMap<Instance> instances = new com.badlogic.gdx.utils.LongMap<>();
    private long syncFrame;
    private final List<ModelInstance> visible = new ArrayList<>();
    private boolean looking;
    // Optional automated capture: -Dbepu.screenshot=out.png [-Dbepu.screenshotFrames=240] [-Dbepu.scene=1]
    private final String screenshotPath = System.getProperty("bepu.screenshot");
    private final int screenshotFrames = Integer.getInteger("bepu.screenshotFrames", 240);
    private int frame;

    public static void main(String[] args) {
        Lwjgl3ApplicationConfiguration config = new Lwjgl3ApplicationConfiguration();
        config.setTitle("BepuPhysics4J - libGDX");
        config.setWindowedMode(1280, 720);
        config.setBackBufferConfig(8, 8, 8, 8, 24, 0, 4);
        config.useVsync(true);
        new Lwjgl3Application(new GdxDemo(), config);
    }

    @Override
    public void create() {
        camera = new PerspectiveCamera(70, Gdx.graphics.getWidth(), Gdx.graphics.getHeight());
        camera.near = 0.1f;
        camera.far = 1000f;
        modelBatch = new ModelBatch();
        environment = new Environment();
        environment.set(new ColorAttribute(ColorAttribute.AmbientLight, 0.35f, 0.35f, 0.38f, 1f));
        environment.add(new DirectionalLight().set(0.8f, 0.8f, 0.78f, -0.3f, -1f, -0.5f));
        spriteBatch = new SpriteBatch();
        lineRenderer = new com.badlogic.gdx.graphics.glutils.ImmediateModeRenderer20(20000, false, true, 0);
        font = new BitmapFont();
        int sceneIndex = Integer.getInteger("bepu.scene", 0);
        if (sceneIndex != 0)
            harness.loadScene(sceneIndex);
        resetCamera();
        Gdx.input.setInputProcessor(new InputAdapter() {
            @Override
            public boolean keyDown(int keycode) {
                switch (keycode) {
                    case Input.Keys.SPACE -> {
                        // Scenes that take the movement keys use Space to jump.
                        if (!harness.usesDrivingKeys())
                            harness.togglePause();
                    }
                    case Input.Keys.N -> harness.step();
                    case Input.Keys.C -> harness.toggleControl();
                    case Input.Keys.R -> reload(() -> harness.restartScene());
                    case Input.Keys.TAB -> reload(() -> {
                        if (Gdx.input.isKeyPressed(Input.Keys.SHIFT_LEFT))
                            harness.previousScene();
                        else
                            harness.nextScene();
                        resetCamera();
                    });
                    case Input.Keys.ESCAPE -> Gdx.app.exit();
                    default -> {
                        if (keycode >= Input.Keys.A && keycode <= Input.Keys.Z)
                            return harness.keyPressed(Input.Keys.toString(keycode).charAt(0));
                        return false;
                    }
                }
                return true;
            }

            @Override
            public boolean touchDown(int screenX, int screenY, int pointer, int button) {
                if (button == Input.Buttons.RIGHT)
                    looking = true;
                else if (button == Input.Buttons.LEFT) {
                    Vector3 forward = freeCamera.forward(new Vector3());
                    harness.shoot(freeCamera.position.copy().addScaled(forward, 1.5f), forward, 40);
                }
                return true;
            }

            @Override
            public boolean touchUp(int screenX, int screenY, int pointer, int button) {
                if (button == Input.Buttons.RIGHT)
                    looking = false;
                return true;
            }
        });
        System.out.println(DemoHarness.helpText());
    }

    private void resetCamera() {
        harness.resetCamera();
    }

    private void reload(Runnable action) {
        action.run();
        instances.clear();
        for (Map<Integer, Model> byColor : models.values())
            for (Model model : byColor.values())
                model.dispose();
        models.clear();
    }

    private Model model(IShape shape, int rgb) {
        return models.computeIfAbsent(shape, s -> new HashMap<>()).computeIfAbsent(rgb, c -> {
            Material material = new Material(ColorAttribute.createDiffuse(new Color(((c >> 16) & 0xFF) / 255f, ((c >> 8) & 0xFF) / 255f, (c & 0xFF) / 255f, 1)));
            long attributes = VertexAttributes.Usage.Position | VertexAttributes.Usage.Normal;
            if (shape instanceof Box box)
                return modelBuilder.createBox(box.halfWidth * 2, box.halfHeight * 2, box.halfLength * 2, material, attributes);
            if (shape instanceof Sphere sphere)
                return modelBuilder.createSphere(sphere.radius * 2, sphere.radius * 2, sphere.radius * 2, 24, 16, material, attributes);
            if (com.codewalker.bepu.demos.FlatMesh.supports(shape)) {
                com.codewalker.bepu.demos.FlatMesh mesh = com.codewalker.bepu.demos.FlatMesh.of(shape);
                modelBuilder.begin();
                var part = modelBuilder.part(shape.getClass().getSimpleName(), GL20.GL_TRIANGLES, attributes, material);
                var v0 = new com.badlogic.gdx.graphics.g3d.utils.MeshPartBuilder.VertexInfo();
                var v1 = new com.badlogic.gdx.graphics.g3d.utils.MeshPartBuilder.VertexInfo();
                var v2 = new com.badlogic.gdx.graphics.g3d.utils.MeshPartBuilder.VertexInfo();
                float[] p = mesh.positions, n = mesh.normals;
                for (int i = 0; i < p.length; i += 9) {
                    // Parts index vertices with shorts: start a new part well before 32768 vertices.
                    if (i > 0 && i % (9 * 10000) == 0)
                        part = modelBuilder.part(shape.getClass().getSimpleName() + i, GL20.GL_TRIANGLES, attributes, material);
                    v0.setPos(p[i], p[i + 1], p[i + 2]).setNor(n[i], n[i + 1], n[i + 2]);
                    v1.setPos(p[i + 3], p[i + 4], p[i + 5]).setNor(n[i + 3], n[i + 4], n[i + 5]);
                    v2.setPos(p[i + 6], p[i + 7], p[i + 8]).setNor(n[i + 6], n[i + 7], n[i + 8]);
                    part.triangle(v0, v1, v2);
                }
                return modelBuilder.end();
            }
            if (shape instanceof Cylinder cylinder)
                // libGDX cylinders run along Y like bepu's; width/depth are diameters.
                return modelBuilder.createCylinder(cylinder.radius * 2, cylinder.halfLength * 2, cylinder.radius * 2, 32, material, attributes);
            if (shape instanceof Capsule capsule)
                // libGDX capsules run along Y like bepu's; height includes both caps.
                return modelBuilder.createCapsule(capsule.radius, capsule.halfLength * 2 + capsule.radius * 2, 24, material, attributes);
            return modelBuilder.createBox(0.1f, 0.1f, 0.1f, material, attributes);
        });
    }

    private final ShapeView syncShape = this::sync;

    private void sync(long key, IShape shape, RigidPose pose, ShapeView.Kind kind, int color) {
        Instance entry = instances.get(key);
        if (entry == null) {
            entry = new Instance();
            instances.put(key, entry);
        }
        // Recreate when the shape or color changes (bodies are dimmed while asleep); models are cached per color.
        if (entry.instance == null || entry.shape != shape || entry.color != color) {
            entry.instance = new ModelInstance(model(shape, color));
            entry.shape = shape;
            entry.color = color;
        }
        entry.syncFrame = syncFrame;
        ModelInstance instance = entry.instance;
        // libGDX and bepu both use standard (x, y, z, w) unit quaternions.
        instance.transform.set(pose.position.x, pose.position.y, pose.position.z, pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
        visible.add(instance);
    }

    private void updateCamera(float dt) {
        if (looking)
            freeCamera.rotate(Gdx.input.getDeltaX(), Gdx.input.getDeltaY());
        float right = (Gdx.input.isKeyPressed(Input.Keys.D) ? 1 : 0) - (Gdx.input.isKeyPressed(Input.Keys.A) ? 1 : 0);
        float forward = (Gdx.input.isKeyPressed(Input.Keys.W) ? 1 : 0) - (Gdx.input.isKeyPressed(Input.Keys.S) ? 1 : 0);
        float up = (Gdx.input.isKeyPressed(Input.Keys.E) ? 1 : 0) - (Gdx.input.isKeyPressed(Input.Keys.Q) ? 1 : 0);
        // Scenes with a vehicle take WASD/Shift/B while driving; the camera then chases the vehicle.
        harness.input.set(Gdx.input.isKeyPressed(Input.Keys.W), Gdx.input.isKeyPressed(Input.Keys.S), Gdx.input.isKeyPressed(Input.Keys.A),
                Gdx.input.isKeyPressed(Input.Keys.D), Gdx.input.isKeyPressed(Input.Keys.SHIFT_LEFT), Gdx.input.isKeyPressed(Input.Keys.B));
        harness.input.jump = Gdx.input.isKeyPressed(Input.Keys.SPACE);
        if (!harness.usesDrivingKeys())
            freeCamera.move(right, up, forward, dt, Gdx.input.isKeyPressed(Input.Keys.SHIFT_LEFT));
        harness.followCamera(freeCamera, dt);
        Vector3 f = freeCamera.forward(new Vector3());
        camera.position.set(freeCamera.position.x, freeCamera.position.y, freeCamera.position.z);
        camera.direction.set(f.x, f.y, f.z);
        camera.up.set(0, 1, 0);
        camera.viewportWidth = Gdx.graphics.getWidth();
        camera.viewportHeight = Gdx.graphics.getHeight();
        camera.update();
    }

    @Override
    public void render() {
        float dt = Gdx.graphics.getDeltaTime();
        if (screenshotPath != null)
            harness.step();
        else
            harness.update(dt);
        updateCamera(dt);
        visible.clear();
        ++syncFrame;
        harness.forEachShape(syncShape);
        if (instances.size != visible.size()) {
            // Drop instances whose collidables no longer exist (not drawn this frame).
            for (var it = instances.values().iterator(); it.hasNext(); )
                if (it.next().syncFrame != syncFrame)
                    it.remove();
        }
        ScreenUtils.clear(0.12f, 0.13f, 0.16f, 1, true);
        Gdx.gl.glEnable(GL20.GL_DEPTH_TEST);
        modelBatch.begin(camera);
        modelBatch.render(visible, environment);
        modelBatch.end();
        drawLines();
        spriteBatch.getProjectionMatrix().setToOrtho2D(0, 0, Gdx.graphics.getWidth(), Gdx.graphics.getHeight());
        spriteBatch.begin();
        font.draw(spriteBatch, String.format("%s | bodies %d (%d asleep) | active constraints %d | step %.2f ms (%d threads) | %d fps%s",
                harness.sceneTitle(), harness.bodyCount(), harness.sleepingBodyCount(), harness.constraintCount(), harness.lastStepMillis(), harness.threadCount(), Gdx.graphics.getFramesPerSecond(),
                harness.isPaused() ? " | PAUSED" : ""), 10, Gdx.graphics.getHeight() - 10);
        font.draw(spriteBatch, DemoHarness.helpText(), 10, 20);
        spriteBatch.end();
        if (screenshotPath != null && ++frame == screenshotFrames) {
            Pixmap pixmap = Pixmap.createFromFrameBuffer(0, 0, Gdx.graphics.getBackBufferWidth(), Gdx.graphics.getBackBufferHeight());
            // createFromFrameBuffer already returns rows top down.
            PixmapIO.writePNG(Gdx.files.absolute(screenshotPath), pixmap, 0, true);
            pixmap.dispose();
            Gdx.app.exit();
        }
    }

    private int lineVertices;

    /** Draws the scene's debug lines, flushing whenever the renderer's vertex buffer is full. */
    private void drawLines() {
        lineRenderer.begin(camera.combined, GL20.GL_LINES);
        lineVertices = 0;
        harness.forEachLine((a, b, rgb) -> {
            if (lineVertices + 2 > lineRenderer.getMaxVertices()) {
                lineRenderer.end();
                lineRenderer.begin(camera.combined, GL20.GL_LINES);
                lineVertices = 0;
            }
            float color = Color.toFloatBits(((rgb >> 16) & 0xFF) / 255f, ((rgb >> 8) & 0xFF) / 255f, (rgb & 0xFF) / 255f, 1);
            lineRenderer.color(color);
            lineRenderer.vertex(a.x, a.y, a.z);
            lineRenderer.color(color);
            lineRenderer.vertex(b.x, b.y, b.z);
            lineVertices += 2;
        });
        lineRenderer.end();
    }

    @Override
    public void dispose() {
        lineRenderer.dispose();
        reload(() -> {
        });
        modelBatch.dispose();
        spriteBatch.dispose();
        font.dispose();
    }
}
