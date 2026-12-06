/*
 * Scandium Scanner - 3D scanning on Linux with the Revopoint MINI and the Kinect for Xbox 360
 * Copyright (C) 2026 Henrik Wetterström
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If not,
 * see <https://www.gnu.org/licenses/>.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
package scandium.recon;

import java.util.Arrays;

/**
 * Fixed-radius nearest-neighbour index: points bucketed into cubic cells, cells found through an
 * open-addressing hash table. Lookups only search the 27 cells around the query, so the cell size
 * must be at least the search radius. Immutable after construction, so queries are thread-safe.
 */
public final class SpatialHash {

    private final float[] pts;
    private final float cell;
    private final long[] keys;     // hash table: cell key (or EMPTY)
    private final int[] starts;    // hash table: start offset into order[]
    private final int[] counts;    // hash table: number of points in the cell
    private final int[] order;     // point indices sorted by cell
    private final int mask;
    private static final long EMPTY = Long.MIN_VALUE;

    public SpatialHash(float[] pts, int count, float cellSize) {
        this.pts = pts;
        this.cell = cellSize;
        var pointKeys = new long[count];
        for (int i = 0; i < count; i++) {
            pointKeys[i] = key(cellOf(pts[3 * i]), cellOf(pts[3 * i + 1]), cellOf(pts[3 * i + 2]));
        }
        // point indices grouped by cell: sort keys with a parallel index array
        order = new int[count];
        var perm = new int[count];
        for (int i = 0; i < count; i++) {
            perm[i] = i;
        }
        sortByKey(pointKeys, perm);
        System.arraycopy(perm, 0, order, 0, count);
        int distinct = 0;
        for (int i = 0; i < count; i++) {
            if (i == 0 || pointKeys[i] != pointKeys[i - 1]) {
                distinct++;
            }
        }
        int cap = Integer.highestOneBit(Math.max(16, distinct * 2)) << 1;
        mask = cap - 1;
        keys = new long[cap];
        starts = new int[cap];
        counts = new int[cap];
        Arrays.fill(keys, EMPTY);
        for (int i = 0; i < count; ) {
            int j = i;
            while (j < count && pointKeys[j] == pointKeys[i]) {
                j++;
            }
            int slot = slot(pointKeys[i]);
            while (keys[slot] != EMPTY) {
                slot = (slot + 1) & mask;
            }
            keys[slot] = pointKeys[i];
            starts[slot] = i;
            counts[slot] = j - i;
            i = j;
        }
    }

    private int cellOf(float v) {
        return (int) Math.floor(v / cell);
    }

    private static long key(int x, int y, int z) {
        return ((long) (x & 0x1fffff) << 42) | ((long) (y & 0x1fffff) << 21) | (z & 0x1fffff);
    }

    private int slot(long k) {
        long h = k * 0x9E3779B97F4A7C15L;
        return (int) (h >>> 40) & mask;
    }

    private int find(long k) {
        int s = slot(k);
        while (true) {
            long v = keys[s];
            if (v == k) {
                return s;
            }
            if (v == EMPTY) {
                return -1;
            }
            s = (s + 1) & mask;
        }
    }

    /** Index of the nearest point within maxDist of (x,y,z), or -1. maxDist must be <= cell size. */
    public int nearest(float x, float y, float z, float maxDist) {
        int cx = cellOf(x);
        int cy = cellOf(y);
        int cz = cellOf(z);
        float best = maxDist * maxDist;
        int bestIdx = -1;
        for (int dx = -1; dx <= 1; dx++) {
            for (int dy = -1; dy <= 1; dy++) {
                for (int dz = -1; dz <= 1; dz++) {
                    int s = find(key(cx + dx, cy + dy, cz + dz));
                    if (s < 0) {
                        continue;
                    }
                    int end = starts[s] + counts[s];
                    for (int o = starts[s]; o < end; o++) {
                        int p = order[o];
                        float ex = pts[3 * p] - x;
                        float ey = pts[3 * p + 1] - y;
                        float ez = pts[3 * p + 2] - z;
                        float d = ex * ex + ey * ey + ez * ez;
                        if (d < best) {
                            best = d;
                            bestIdx = p;
                        }
                    }
                }
            }
        }
        return bestIdx;
    }

    /** Sorts keys ascending, applying the same permutation to perm (iterative merge sort, stable). */
    private static void sortByKey(long[] keys, int[] perm) {
        int n = keys.length;
        var k2 = new long[n];
        var p2 = new int[n];
        for (int width = 1; width < n; width *= 2) {
            for (int lo = 0; lo < n; lo += 2 * width) {
                int mid = Math.min(lo + width, n);
                int hi = Math.min(lo + 2 * width, n);
                int i = lo;
                int j = mid;
                int o = lo;
                while (i < mid && j < hi) {
                    if (keys[j] < keys[i]) {
                        k2[o] = keys[j];
                        p2[o++] = perm[j++];
                    } else {
                        k2[o] = keys[i];
                        p2[o++] = perm[i++];
                    }
                }
                while (i < mid) {
                    k2[o] = keys[i];
                    p2[o++] = perm[i++];
                }
                while (j < hi) {
                    k2[o] = keys[j];
                    p2[o++] = perm[j++];
                }
            }
            System.arraycopy(k2, 0, keys, 0, n);
            System.arraycopy(p2, 0, perm, 0, n);
        }
    }
}
