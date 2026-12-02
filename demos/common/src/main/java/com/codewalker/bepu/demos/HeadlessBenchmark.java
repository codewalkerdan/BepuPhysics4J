package com.codewalker.bepu.demos;

import com.codewalker.bepu.physics.BodySet;

/** Runs every demo scene without rendering and prints timing and a stability summary ({@code -Dbepu.threads} sets the thread count). */
public final class HeadlessBenchmark {
    public static void main(String[] args) {
        int frames = args.length > 0 ? Integer.parseInt(args[0]) : 600;
        DemoHarness harness = new DemoHarness();
        System.out.println(harness.threadCount() + " threads");
        // -Dbepu.scenes=8,9 runs only those scenes.
        String only = System.getProperty("bepu.scenes");
        java.util.Set<Integer> selected = new java.util.HashSet<>();
        if (only != null)
            for (String index : only.split(","))
                selected.add(Integer.parseInt(index.trim()));
        for (int sceneIndex = 0; sceneIndex < harness.sceneCount(); ++sceneIndex) {
            if (!selected.isEmpty() && !selected.contains(sceneIndex))
                continue;
            harness.loadScene(sceneIndex);
            long total = 0, worst = 0;
            for (int i = 0; i < frames; ++i) {
                long start = System.nanoTime();
                harness.step();
                long elapsed = System.nanoTime() - start;
                total += elapsed;
                if (i > 60)
                    worst = Math.max(worst, elapsed);
                // Exercise the drawing callbacks too (outside the timing), as a viewer would each frame.
                if (i % 30 == 29) {
                    harness.forEachShape((key, shape, pose, kind, color) -> {
                    });
                    harness.forEachLine((a, b, rgb) -> {
                    });
                }
            }
            float maxSpeed = 0, minY = Float.MAX_VALUE, maxY = -Float.MAX_VALUE;
            for (BodySet set : harness.simulation().bodies.sets) {
                if (set == null)
                    continue;
                for (int i = 0; i < set.count; ++i) {
                    if (set.localInertias[i].isKinematic())
                        continue;
                    maxSpeed = Math.max(maxSpeed, set.velocities[i].linear.length());
                    minY = Math.min(minY, set.poses[i].position.y);
                    maxY = Math.max(maxY, set.poses[i].position.y);
                }
            }
            System.out.printf("%2d %-40s bodies=%4d asleep=%4d constraints=%5d avg=%6.2f ms worst=%6.2f ms maxSpeed=%.3f y=[%.2f, %.2f]%n",
                    sceneIndex, harness.scene().name(), harness.bodyCount(), harness.sleepingBodyCount(), harness.constraintCount(), total / 1e6 / frames, worst / 1e6, maxSpeed, minY, maxY);
        }
    }
}
