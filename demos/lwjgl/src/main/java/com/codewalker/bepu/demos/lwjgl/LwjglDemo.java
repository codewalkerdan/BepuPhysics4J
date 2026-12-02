package com.codewalker.bepu.demos.lwjgl;

import com.codewalker.bepu.demos.DemoHarness;
import com.codewalker.bepu.demos.FreeCamera;
import com.codewalker.bepu.physics.RigidPose;
import com.codewalker.bepu.physics.collidables.Box;
import com.codewalker.bepu.physics.collidables.Capsule;
import com.codewalker.bepu.demos.FlatMesh;
import com.codewalker.bepu.physics.collidables.Cylinder;
import com.codewalker.bepu.physics.collidables.IShape;
import com.codewalker.bepu.physics.collidables.Sphere;
import com.codewalker.bepu.utilities.Matrix3x3;
import com.codewalker.bepu.utilities.Vector3;
import org.lwjgl.glfw.GLFWErrorCallback;
import org.lwjgl.opengl.GL;
import org.lwjgl.system.MemoryStack;

import java.nio.DoubleBuffer;
import java.nio.FloatBuffer;
import java.nio.IntBuffer;

import static org.lwjgl.glfw.GLFW.*;
import static org.lwjgl.opengl.GL11.*;
import static org.lwjgl.system.MemoryUtil.NULL;

/** Raw LWJGL 3 viewer using the fixed function OpenGL pipeline. */
public final class LwjglDemo {
    private long window;
    private final DemoHarness harness = new DemoHarness();
    private final FreeCamera camera = harness.camera;
    private int cubeList, sphereList, hemisphereList, cylinderList, discList;
    /** Display lists for hulls, meshes and triangles, keyed by {@link FlatMesh#cacheKey} (shared by copies of a shape). */
    private final java.util.IdentityHashMap<Object, Integer> flatLists = new java.util.IdentityHashMap<>();
    private double lastMouseX, lastMouseY;
    private boolean looking;
    private final float[] matrix = new float[16];
    private final Matrix3x3 rotation = new Matrix3x3();

    public static void main(String[] args) {
        new LwjglDemo().run();
    }

    private void run() {
        GLFWErrorCallback.createPrint(System.err).set();
        if (!glfwInit())
            throw new IllegalStateException("Unable to initialize GLFW");
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_SAMPLES, 4);
        window = glfwCreateWindow(1280, 720, "BepuPhysics4J - LWJGL", NULL, NULL);
        if (window == NULL)
            throw new IllegalStateException("Failed to create the GLFW window");
        glfwMakeContextCurrent(window);
        glfwSwapInterval(1);
        GL.createCapabilities();
        installInput();
        createMeshes();
        resetCamera();
        System.out.println(DemoHarness.helpText());

        double last = glfwGetTime();
        double titleTimer = 0;
        // Optional automated capture: -Dbepu.screenshot=out.png [-Dbepu.screenshotFrames=240] [-Dbepu.scene=1]
        String screenshotPath = System.getProperty("bepu.screenshot");
        int screenshotFrames = Integer.getInteger("bepu.screenshotFrames", 240);
        int sceneIndex = Integer.getInteger("bepu.scene", 0);
        if (sceneIndex != 0) {
            harness.loadScene(sceneIndex);
            resetCamera();
        }
        int frame = 0;
        while (!glfwWindowShouldClose(window)) {
            if (screenshotPath != null) {
                // Deterministic: one fixed step per frame.
                harness.step();
                harness.followCamera(camera, DemoHarness.TIMESTEP);
                render();
                if (++frame == screenshotFrames) {
                    saveScreenshot(screenshotPath);
                    break;
                }
                glfwSwapBuffers(window);
                glfwPollEvents();
                continue;
            }
            double now = glfwGetTime();
            float dt = (float) (now - last);
            last = now;
            glfwPollEvents();
            updateCamera(dt);
            harness.update(dt);
            render();
            glfwSwapBuffers(window);
            titleTimer += dt;
            if (titleTimer > 0.25) {
                titleTimer = 0;
                glfwSetWindowTitle(window, String.format("BepuPhysics4J - LWJGL | %s | bodies %d (%d asleep) | active constraints %d | step %.2f ms (%d threads)%s",
                        harness.sceneTitle(), harness.bodyCount(), harness.sleepingBodyCount(), harness.constraintCount(), harness.lastStepMillis(), harness.threadCount(), harness.isPaused() ? " | PAUSED" : ""));
            }
        }
        glfwDestroyWindow(window);
        glfwTerminate();
    }

    private void saveScreenshot(String path) {
        int[] size = new int[2];
        try (MemoryStack stack = MemoryStack.stackPush()) {
            IntBuffer w = stack.mallocInt(1), h = stack.mallocInt(1);
            glfwGetFramebufferSize(window, w, h);
            size[0] = w.get(0);
            size[1] = h.get(0);
        }
        java.nio.ByteBuffer pixels = org.lwjgl.BufferUtils.createByteBuffer(size[0] * size[1] * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(0, 0, size[0], size[1], GL_RGB, GL_UNSIGNED_BYTE, pixels);
        java.awt.image.BufferedImage image = new java.awt.image.BufferedImage(size[0], size[1], java.awt.image.BufferedImage.TYPE_INT_RGB);
        for (int y = 0; y < size[1]; ++y)
            for (int x = 0; x < size[0]; ++x) {
                int i = (x + (size[1] - 1 - y) * size[0]) * 3;
                image.setRGB(x, y, ((pixels.get(i) & 0xFF) << 16) | ((pixels.get(i + 1) & 0xFF) << 8) | (pixels.get(i + 2) & 0xFF));
            }
        try {
            javax.imageio.ImageIO.write(image, "png", new java.io.File(path));
        } catch (java.io.IOException e) {
            throw new java.io.UncheckedIOException(e);
        }
    }

    private void resetCamera() {
        harness.resetCamera();
    }

    private void installInput() {
        glfwSetKeyCallback(window, (w, key, scancode, action, mods) -> {
            if (action != GLFW_PRESS)
                return;
            switch (key) {
                case GLFW_KEY_ESCAPE -> glfwSetWindowShouldClose(w, true);
                case GLFW_KEY_SPACE -> {
                    // Scenes that take the movement keys use Space to jump.
                    if (!harness.usesDrivingKeys())
                        harness.togglePause();
                }
                case GLFW_KEY_N -> harness.step();
                case GLFW_KEY_C -> harness.toggleControl();
                case GLFW_KEY_R -> {
                    harness.restartScene();
                    clearFlatLists();
                }
                case GLFW_KEY_TAB -> {
                    if ((mods & GLFW_MOD_SHIFT) != 0)
                        harness.previousScene();
                    else
                        harness.nextScene();
                    clearFlatLists();
                    resetCamera();
                }
                default -> {
                    if (key >= GLFW_KEY_A && key <= GLFW_KEY_Z)
                        harness.keyPressed((char) key);
                }
            }
        });
        glfwSetMouseButtonCallback(window, (w, button, action, mods) -> {
            if (button == GLFW_MOUSE_BUTTON_RIGHT) {
                looking = action == GLFW_PRESS;
                try (MemoryStack stack = MemoryStack.stackPush()) {
                    DoubleBuffer x = stack.mallocDouble(1), y = stack.mallocDouble(1);
                    glfwGetCursorPos(w, x, y);
                    lastMouseX = x.get(0);
                    lastMouseY = y.get(0);
                }
            } else if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
                Vector3 forward = camera.forward(new Vector3());
                harness.shoot(camera.position.copy().addScaled(forward, 1.5f), forward, 40);
            }
        });
        glfwSetCursorPosCallback(window, (w, x, y) -> {
            if (looking)
                camera.rotate((float) (x - lastMouseX), (float) (y - lastMouseY));
            lastMouseX = x;
            lastMouseY = y;
        });
    }

    private boolean down(int key) {
        return glfwGetKey(window, key) == GLFW_PRESS;
    }

    private void updateCamera(float dt) {
        float right = (down(GLFW_KEY_D) ? 1 : 0) - (down(GLFW_KEY_A) ? 1 : 0);
        float forward = (down(GLFW_KEY_W) ? 1 : 0) - (down(GLFW_KEY_S) ? 1 : 0);
        float up = (down(GLFW_KEY_E) ? 1 : 0) - (down(GLFW_KEY_Q) ? 1 : 0);
        // Scenes with a vehicle take WASD/Shift/B while driving; the camera then chases the vehicle.
        harness.input.set(down(GLFW_KEY_W), down(GLFW_KEY_S), down(GLFW_KEY_A), down(GLFW_KEY_D), down(GLFW_KEY_LEFT_SHIFT), down(GLFW_KEY_B));
        harness.input.jump = down(GLFW_KEY_SPACE);
        if (!harness.usesDrivingKeys())
            camera.move(right, up, forward, dt, down(GLFW_KEY_LEFT_SHIFT));
        harness.followCamera(camera, dt);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Meshes (unit sized, compiled into display lists)
    // ---------------------------------------------------------------------------------------------------------------

    private void createMeshes() {
        cubeList = glGenLists(5);
        sphereList = cubeList + 1;
        hemisphereList = cubeList + 2;
        cylinderList = cubeList + 3;
        discList = cubeList + 4;

        glNewList(cubeList, GL_COMPILE);
        glBegin(GL_QUADS);
        float[][] normals = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
        for (float[] n : normals) {
            // Two tangents for the face.
            float[] u = Math.abs(n[1]) > 0 ? new float[]{1, 0, 0} : new float[]{0, 1, 0};
            float[] v = {n[1] * u[2] - n[2] * u[1], n[2] * u[0] - n[0] * u[2], n[0] * u[1] - n[1] * u[0]};
            glNormal3f(n[0], n[1], n[2]);
            float[][] corners = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
            for (float[] c : corners)
                glVertex3f(n[0] + c[0] * u[0] + c[1] * v[0], n[1] + c[0] * u[1] + c[1] * v[1], n[2] + c[0] * u[2] + c[1] * v[2]);
        }
        glEnd();
        glEndList();

        glNewList(sphereList, GL_COMPILE);
        emitSphere(0, (float) Math.PI, 24, 16);
        glEndList();
        glNewList(hemisphereList, GL_COMPILE);
        emitSphere(0, (float) Math.PI / 2, 24, 8);
        glEndList();

        glNewList(cylinderList, GL_COMPILE);
        glBegin(GL_QUAD_STRIP);
        int segments = 24;
        for (int i = 0; i <= segments; ++i) {
            double a = 2 * Math.PI * i / segments;
            float x = (float) Math.cos(a), z = (float) Math.sin(a);
            glNormal3f(x, 0, z);
            // Bottom before top so the strip is counter clockwise seen from outside.
            glVertex3f(x, -1, z);
            glVertex3f(x, 1, z);
        }
        glEnd();
        glEndList();

        // Unit disc at y = 1 facing +y (cylinder cap). Angles run backwards so it is counter clockwise seen from above.
        glNewList(discList, GL_COMPILE);
        glBegin(GL_TRIANGLE_FAN);
        glNormal3f(0, 1, 0);
        glVertex3f(0, 1, 0);
        for (int i = segments; i >= 0; --i) {
            double a = 2 * Math.PI * i / segments;
            glVertex3f((float) Math.cos(a), 1, (float) Math.sin(a));
        }
        glEnd();
        glEndList();
    }

    /** Emits a unit sphere band from polar angle 0 (+Y) to maxTheta. */
    private static void emitSphere(float minTheta, float maxTheta, int slices, int stacks) {
        for (int j = 0; j < stacks; ++j) {
            double t0 = minTheta + (maxTheta - minTheta) * j / stacks;
            double t1 = minTheta + (maxTheta - minTheta) * (j + 1) / stacks;
            glBegin(GL_QUAD_STRIP);
            for (int i = 0; i <= slices; ++i) {
                double p = 2 * Math.PI * i / slices;
                for (double t : new double[]{t1, t0}) { // counter clockwise seen from outside
                    float x = (float) (Math.sin(t) * Math.cos(p)), y = (float) Math.cos(t), z = (float) (Math.sin(t) * Math.sin(p));
                    glNormal3f(x, y, z);
                    glVertex3f(x, y, z);
                }
            }
            glEnd();
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Rendering
    // ---------------------------------------------------------------------------------------------------------------

    private void render() {
        int width, height;
        try (MemoryStack stack = MemoryStack.stackPush()) {
            IntBuffer w = stack.mallocInt(1), h = stack.mallocInt(1);
            glfwGetFramebufferSize(window, w, h);
            width = Math.max(1, w.get(0));
            height = Math.max(1, h.get(0));
        }
        glViewport(0, 0, width, height);
        glClearColor(0.12f, 0.13f, 0.16f, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_CULL_FACE);
        glEnable(GL_NORMALIZE);
        glEnable(GL_LIGHTING);
        glEnable(GL_LIGHT0);
        glEnable(GL_COLOR_MATERIAL);
        glColorMaterial(GL_FRONT, GL_AMBIENT_AND_DIFFUSE);
        glShadeModel(GL_SMOOTH);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        float near = 0.1f, far = 1000f;
        float top = near * (float) Math.tan(Math.toRadians(70) / 2);
        float right = top * width / height;
        glFrustum(-right, right, -top, top, near, far);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        try (MemoryStack stack = MemoryStack.stackPush()) {
            // Directional light in view space, pointing down and slightly from the camera's side.
            FloatBuffer light = stack.floats(0.3f, 1f, 0.5f, 0f);
            glLightfv(GL_LIGHT0, GL_POSITION, light);
            glLightfv(GL_LIGHT0, GL_AMBIENT, stack.floats(0.35f, 0.35f, 0.38f, 1));
            glLightfv(GL_LIGHT0, GL_DIFFUSE, stack.floats(0.8f, 0.8f, 0.78f, 1));
        }
        glRotatef((float) Math.toDegrees(-camera.pitch), 1, 0, 0);
        glRotatef((float) Math.toDegrees(-camera.yaw), 0, 1, 0);
        glTranslatef(-camera.position.x, -camera.position.y, -camera.position.z);

        harness.forEachShape(this::drawShape);

        glDisable(GL_LIGHTING);
        glLineWidth(2);
        glBegin(GL_LINES);
        harness.forEachLine((a, b, color) -> {
            glColor3f(((color >> 16) & 0xFF) / 255f, ((color >> 8) & 0xFF) / 255f, (color & 0xFF) / 255f);
            glVertex3f(a.x, a.y, a.z);
            glVertex3f(b.x, b.y, b.z);
        });
        glEnd();
        glEnable(GL_LIGHTING);
    }

    /** Scenes create new shapes when (re)loaded; drop the old display lists. */
    private void clearFlatLists() {
        for (int list : flatLists.values())
            glDeleteLists(list, 1);
        flatLists.clear();
    }

    private int compileFlatMesh(IShape shape) {
        FlatMesh mesh = FlatMesh.of(shape);
        int list = glGenLists(1);
        glNewList(list, GL_COMPILE);
        glBegin(GL_TRIANGLES);
        for (int i = 0; i < mesh.positions.length; i += 3) {
            glNormal3f(mesh.normals[i], mesh.normals[i + 1], mesh.normals[i + 2]);
            glVertex3f(mesh.positions[i], mesh.positions[i + 1], mesh.positions[i + 2]);
        }
        glEnd();
        glEndList();
        return list;
    }

    private void drawShape(long key, IShape shape, RigidPose pose, com.codewalker.bepu.demos.ShapeView.Kind kind, int color) {
        glColor3f(((color >> 16) & 0xFF) / 255f, ((color >> 8) & 0xFF) / 255f, (color & 0xFF) / 255f);
        Matrix3x3.createFromQuaternion(pose.orientation, rotation);
        // Bepu matrices map row vectors, so row i is the image of basis vector i: that is OpenGL's column i.
        matrix[0] = rotation.x.x; matrix[1] = rotation.x.y; matrix[2] = rotation.x.z; matrix[3] = 0;
        matrix[4] = rotation.y.x; matrix[5] = rotation.y.y; matrix[6] = rotation.y.z; matrix[7] = 0;
        matrix[8] = rotation.z.x; matrix[9] = rotation.z.y; matrix[10] = rotation.z.z; matrix[11] = 0;
        matrix[12] = pose.position.x; matrix[13] = pose.position.y; matrix[14] = pose.position.z; matrix[15] = 1;
        glPushMatrix();
        glMultMatrixf(matrix);
        if (shape instanceof Box box) {
            glScalef(box.halfWidth, box.halfHeight, box.halfLength);
            glCallList(cubeList);
        } else if (shape instanceof Sphere sphere) {
            glScalef(sphere.radius, sphere.radius, sphere.radius);
            glCallList(sphereList);
        } else if (FlatMesh.supports(shape)) {
            glCallList(flatLists.computeIfAbsent(FlatMesh.cacheKey(shape), k -> compileFlatMesh(shape)));
        } else if (shape instanceof Cylinder cylinder) {
            glScalef(cylinder.radius, cylinder.halfLength, cylinder.radius);
            glCallList(cylinderList);
            glCallList(discList);
            glRotatef(180, 1, 0, 0);
            glCallList(discList);
        } else if (shape instanceof Capsule capsule) {
            float r = capsule.radius, h = capsule.halfLength;
            glPushMatrix();
            glScalef(r, h, r);
            glCallList(cylinderList);
            glPopMatrix();
            glPushMatrix();
            glTranslatef(0, h, 0);
            glScalef(r, r, r);
            glCallList(hemisphereList);
            glPopMatrix();
            glTranslatef(0, -h, 0);
            glRotatef(180, 1, 0, 0);
            glScalef(r, r, r);
            glCallList(hemisphereList);
        }
        glPopMatrix();
    }
}
