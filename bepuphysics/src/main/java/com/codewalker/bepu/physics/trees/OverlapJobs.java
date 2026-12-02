package com.codewalker.bepu.physics.trees;

import java.util.Arrays;

/**
 * Pieces of a self or intertree overlap traversal, in the traversal's order (see {@link Tree#collectSelfOverlapJobs}
 * and {@link Tree#collectOverlapJobs}). Running the jobs in any order or in parallel and concatenating their results
 * in job order gives exactly the pairs, in exactly the order, of the sequential query.
 */
public final class OverlapJobs {
    static final int SELF_ALL = 0, SELF_NODE = 1, SELF_DIFFERENT = 2, SELF_LEAF_NODE = 3, PAIR = 4,
            INTER_ALL = 5, INTER_DIFFERENT = 6, INTER_NODE_LEAF = 7, INTER_LEAF_NODE = 8;

    int[] type = new int[64], a = new int[64], b = new int[64], c = new int[64];
    /** The tree each job traverses (the self tree, or tree A of an intertree query) and, for intertree jobs, tree B. */
    Tree[] treeA = new Tree[64], treeB = new Tree[64];
    private int count;

    public int count() {
        return count;
    }

    public void clear() {
        Arrays.fill(treeA, 0, count, null);
        Arrays.fill(treeB, 0, count, null);
        count = 0;
    }

    /** True if job {@code index} belongs to an intertree query (its pairs are (leaf of A, leaf of B)). */
    public boolean isIntertree(int index) {
        return type[index] >= INTER_ALL || treeB[index] != null;
    }

    void add(int jobType, Tree tree, Tree other, int a, int b, int c) {
        if (count == type.length) {
            int n = count * 2;
            type = Arrays.copyOf(type, n);
            this.a = Arrays.copyOf(this.a, n);
            this.b = Arrays.copyOf(this.b, n);
            this.c = Arrays.copyOf(this.c, n);
            treeA = Arrays.copyOf(treeA, n);
            treeB = Arrays.copyOf(treeB, n);
        }
        type[count] = jobType;
        treeA[count] = tree;
        treeB[count] = other;
        this.a[count] = a;
        this.b[count] = b;
        this.c[count] = c;
        ++count;
    }

    /** Runs job {@code index}, reporting its pairs to {@code results} in the sequential traversal's order. Thread safe. */
    public void execute(int index, Tree.OverlapHandler results) {
        treeA[index].executeOverlapJob(type[index], a[index], b[index], c[index], treeB[index], results);
    }
}
