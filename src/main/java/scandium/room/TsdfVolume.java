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
package scandium.room;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

import scandium.PointCloud;
import scandium.recon.Mat4;

/**
 * Sparse truncated signed distance volume (as in KinectFusion): space is divided into blocks of
 * 8x8x8 voxels that are created only near observed surfaces. Every depth frame updates a running
 * average of each nearby voxel's signed distance to the surface (and its colour); the surface is
 * where that distance changes sign. Averaging many frames removes most of the Kinect's depth noise.
 */
public final class TsdfVolume {

    private static final int B = 8;
    private static final int B3 = B * B * B;

    private static final class Block {
        final float[] tsdf = new float[B3];
        final float[] weight = new float[B3];
        final float[] color = new float[3 * B3];

        Block() {
            java.util.Arrays.fill(tsdf, 1f);
        }
    }

    private final double voxel;
    private final double trunc;
    private final float maxWeight;
    private final ConcurrentHashMap<Long, Block> blocks = new ConcurrentHashMap<>();

    /** @param voxelMm voxel edge in mm (10 is a good choice for rooms) */
    public TsdfVolume(double voxelMm) {
        this.voxel = voxelMm;
        this.trunc = 4 * voxelMm;
        this.maxWeight = 64;
    }

    public int blockCount() {
        return blocks.size();
    }

    /** Approximate memory in use, in bytes. */
    public long bytes() {
        return (long) blocks.size() * (B3 * 4 * 5 + 64);
    }

    private static long key(int bx, int by, int bz) {
        return ((long) (bx & 0x1fffff) << 42) | ((long) (by & 0x1fffff) << 21) | (bz & 0x1fffff);
    }

    private static int unpack(long k, int shift) {
        int v = (int) ((k >>> shift) & 0x1fffff);
        return v >= 0x100000 ? v - 0x200000 : v;
    }

    /**
     * Adds one frame. depthMm/rgb are row-major w x h (depth 0 = unknown), camToWorld maps camera
     * coordinates (mm; x right, y down, z forward) into the volume.
     */
    public void integrate(short[] depthMm, byte[] rgb, int w, int h, double fx, double fy, double cx, double cy,
                          double[] camToWorld, double nearMm, double farMm) {
        double[] m = camToWorld;
        // 1) blocks along every observed ray within the truncation band (every 2nd pixel suffices)
        Set<Long> touched = ConcurrentHashMap.newKeySet();
        double blockMm = B * voxel;
        java.util.stream.IntStream.range(0, h / 2).parallel().forEach(row -> {
            int y = row * 2;
            for (int x = 0; x < w; x += 2) {
                int d = depthMm[y * w + x] & 0xffff;
                if (d < nearMm || d > farMm) {
                    continue;
                }
                double px = (x - cx) * d / fx;
                double py = (y - cy) * d / fy;
                double len = Math.sqrt(px * px + py * py + (double) d * d);
                for (double s = -trunc; s <= trunc; s += blockMm / 2) {
                    double f = 1 + s / len;
                    double qx = px * f;
                    double qy = py * f;
                    double qz = d * f;
                    double wx = m[0] * qx + m[1] * qy + m[2] * qz + m[3];
                    double wy = m[4] * qx + m[5] * qy + m[6] * qz + m[7];
                    double wz = m[8] * qx + m[9] * qy + m[10] * qz + m[11];
                    touched.add(key((int) Math.floor(wx / blockMm), (int) Math.floor(wy / blockMm),
                            (int) Math.floor(wz / blockMm)));
                }
            }
        });
        // 2) update every voxel of those blocks from the depth it projects onto (blocks in parallel)
        double[] inv = Mat4.inverseRigid(camToWorld);
        touched.parallelStream().forEach(k -> {
            Block b = blocks.computeIfAbsent(k, kk -> new Block());
            int bx = unpack(k, 42);
            int by = unpack(k, 21);
            int bz = unpack(k, 0);
            for (int i = 0; i < B3; i++) {
                double wx = (bx * B + (i & 7) + 0.5) * voxel;
                double wy = (by * B + ((i >> 3) & 7) + 0.5) * voxel;
                double wz = (bz * B + (i >> 6) + 0.5) * voxel;
                double z = inv[8] * wx + inv[9] * wy + inv[10] * wz + inv[11];
                if (z <= nearMm) {
                    continue;
                }
                double x = inv[0] * wx + inv[1] * wy + inv[2] * wz + inv[3];
                double y = inv[4] * wx + inv[5] * wy + inv[6] * wz + inv[7];
                int u = (int) Math.round(fx * x / z + cx);
                int v = (int) Math.round(fy * y / z + cy);
                if (u < 0 || v < 0 || u >= w || v >= h) {
                    continue;
                }
                int d = depthMm[v * w + u] & 0xffff;
                if (d < nearMm || d > farMm) {
                    continue;
                }
                double sdf = d - z;
                if (sdf < -trunc) {
                    continue; // far behind the surface: unknown
                }
                float t = (float) Math.min(1.0, sdf / trunc);
                float wOld = b.weight[i];
                float wNew = wOld + 1;
                b.tsdf[i] = (b.tsdf[i] * wOld + t) / wNew;
                if (Math.abs(sdf) < trunc) {
                    int p = 3 * (v * w + u);
                    b.color[3 * i] = (b.color[3 * i] * wOld + (rgb[p] & 0xff)) / wNew;
                    b.color[3 * i + 1] = (b.color[3 * i + 1] * wOld + (rgb[p + 1] & 0xff)) / wNew;
                    b.color[3 * i + 2] = (b.color[3 * i + 2] * wOld + (rgb[p + 2] & 0xff)) / wNew;
                }
                b.weight[i] = Math.min(wNew, maxWeight);
            }
        });
    }

    /** TSDF at a global voxel index; NaN where unobserved (or seen fewer than minWeight times). */
    private float at(int ix, int iy, int iz, float minWeight, Block hint, int hbx, int hby, int hbz) {
        int bx = Math.floorDiv(ix, B);
        int by = Math.floorDiv(iy, B);
        int bz = Math.floorDiv(iz, B);
        Block b = bx == hbx && by == hby && bz == hbz ? hint : blocks.get(key(bx, by, bz));
        if (b == null) {
            return Float.NaN;
        }
        int i = (ix - bx * B) + ((iy - by * B) << 3) + ((iz - bz * B) << 6);
        return b.weight[i] >= minWeight ? b.tsdf[i] : Float.NaN;
    }

    /**
     * The surface as coloured points with normals, one per voxel edge it crosses; only voxels seen in
     * at least minWeight frames count, which drops one-off noise.
     */
    public PointCloud extract(float minWeight) {
        List<Long> keys = new ArrayList<>(blocks.keySet());
        List<float[]> parts = keys.parallelStream().map(k -> {
            Block b = blocks.get(k);
            int bx = unpack(k, 42);
            int by = unpack(k, 21);
            int bz = unpack(k, 0);
            var out = new FloatList();
            for (int i = 0; i < B3; i++) {
                if (b.weight[i] < minWeight) {
                    continue;
                }
                float a = b.tsdf[i];
                int ix = bx * B + (i & 7);
                int iy = by * B + ((i >> 3) & 7);
                int iz = bz * B + (i >> 6);
                for (int axis = 0; axis < 3; axis++) {
                    float c = at(ix + (axis == 0 ? 1 : 0), iy + (axis == 1 ? 1 : 0), iz + (axis == 2 ? 1 : 0),
                            minWeight, b, bx, by, bz);
                    if (Float.isNaN(c) || (a > 0) == (c > 0) || a == c) {
                        continue;
                    }
                    float f = a / (a - c);
                    double px = (ix + 0.5 + (axis == 0 ? f : 0)) * voxel;
                    double py = (iy + 0.5 + (axis == 1 ? f : 0)) * voxel;
                    double pz = (iz + 0.5 + (axis == 2 ? f : 0)) * voxel;
                    // normal: gradient of the distance (points from the inside towards the observed side)
                    float gx = diff(ix, iy, iz, 0, a, minWeight, b, bx, by, bz);
                    float gy = diff(ix, iy, iz, 1, a, minWeight, b, bx, by, bz);
                    float gz = diff(ix, iy, iz, 2, a, minWeight, b, bx, by, bz);
                    float gl = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
                    if (gl < 1e-6f) {
                        continue;
                    }
                    out.add((float) px, (float) py, (float) pz, gx / gl, gy / gl, gz / gl,
                            b.color[3 * i], b.color[3 * i + 1], b.color[3 * i + 2]);
                }
            }
            return out.toArray();
        }).toList();
        int n = 0;
        for (float[] p : parts) {
            n += p.length / 9;
        }
        float[] xyz = new float[3 * n];
        float[] nrm = new float[3 * n];
        int[] rgb = new int[n];
        int o = 0;
        for (float[] p : parts) {
            for (int i = 0; i < p.length; i += 9, o++) {
                System.arraycopy(p, i, xyz, 3 * o, 3);
                System.arraycopy(p, i + 3, nrm, 3 * o, 3);
                rgb[o] = (clamp(p[i + 6]) << 16) | (clamp(p[i + 7]) << 8) | clamp(p[i + 8]);
            }
        }
        return PointCloud.of(xyz, rgb, nrm, n);
    }

    /**
     * The surface as a coloured triangle mesh ("surface nets"): one vertex inside every grid cell the
     * surface passes through (the average of where it crosses the cell's edges), and for every voxel
     * edge it crosses a quad joining the four cells around that edge. Open where the scan ends, with
     * the triangles facing the side the Kinect saw.
     */
    public PointCloud extractMesh(float minWeight) {
        List<Long> keys = new ArrayList<>(blocks.keySet());
        // pass 1: vertices, per block (cell = voxel and its +x/+y/+z neighbours)
        java.util.Map<Long, int[]> cellVertex = new ConcurrentHashMap<>();
        List<float[]> parts = keys.parallelStream().map(k -> {
            Block b = blocks.get(k);
            int bx = unpack(k, 42);
            int by = unpack(k, 21);
            int bz = unpack(k, 0);
            int[] local = new int[B3];
            java.util.Arrays.fill(local, -1);
            var out = new FloatList();
            float[] c = new float[8];
            int count = 0;
            for (int i = 0; i < B3; i++) {
                int ix = bx * B + (i & 7);
                int iy = by * B + ((i >> 3) & 7);
                int iz = bz * B + (i >> 6);
                boolean pos = false;
                boolean neg = false;
                boolean ok = true;
                for (int q = 0; q < 8 && ok; q++) {
                    c[q] = at(ix + (q & 1), iy + ((q >> 1) & 1), iz + (q >> 2), minWeight, b, bx, by, bz);
                    if (Float.isNaN(c[q])) {
                        ok = false;
                    } else if (c[q] > 0) {
                        pos = true;
                    } else {
                        neg = true;
                    }
                }
                if (!ok || !pos || !neg) {
                    continue;
                }
                double sx = 0;
                double sy = 0;
                double sz = 0;
                int n = 0;
                for (int[] e : EDGES) {
                    float a0 = c[e[0]];
                    float a1 = c[e[1]];
                    if ((a0 > 0) == (a1 > 0)) {
                        continue;
                    }
                    float f = a0 / (a0 - a1);
                    sx += (e[0] & 1) + ((e[1] & 1) - (e[0] & 1)) * f;
                    sy += ((e[0] >> 1) & 1) + (((e[1] >> 1) & 1) - ((e[0] >> 1) & 1)) * f;
                    sz += (e[0] >> 2) + ((e[1] >> 2) - (e[0] >> 2)) * f;
                    n++;
                }
                // colour: corners near the surface count most
                float cr = 0;
                float cg = 0;
                float cb = 0;
                float cw = 0;
                for (int q = 0; q < 8; q++) {
                    float[] rgb = colorAt(ix + (q & 1), iy + ((q >> 1) & 1), iz + (q >> 2), b, bx, by, bz);
                    if (rgb == null) {
                        continue;
                    }
                    float w = 1f / (Math.abs(c[q]) + 0.05f);
                    cr += w * rgb[0];
                    cg += w * rgb[1];
                    cb += w * rgb[2];
                    cw += w;
                }
                local[i] = count++;
                out.add((float) ((ix + 0.5 + sx / n) * voxel), (float) ((iy + 0.5 + sy / n) * voxel),
                        (float) ((iz + 0.5 + sz / n) * voxel), 0, 0, 0,
                        cw > 0 ? cr / cw : 128, cw > 0 ? cg / cw : 128, cw > 0 ? cb / cw : 128);
            }
            cellVertex.put(k, local);
            return out.toArray();
        }).toList();
        // global vertex numbers: block offsets
        java.util.Map<Long, Integer> offset = new java.util.HashMap<>();
        int nv = 0;
        for (int bi = 0; bi < keys.size(); bi++) {
            offset.put(keys.get(bi), nv);
            nv += parts.get(bi).length / 9;
        }
        // pass 2: a quad for every voxel edge the surface crosses
        List<int[]> tris = keys.parallelStream().map(k -> {
            Block b = blocks.get(k);
            int bx = unpack(k, 42);
            int by = unpack(k, 21);
            int bz = unpack(k, 0);
            var out = new IntList();
            int[] quad = new int[4];
            for (int i = 0; i < B3; i++) {
                float a = b.weight[i] >= minWeight ? b.tsdf[i] : Float.NaN;
                if (Float.isNaN(a)) {
                    continue;
                }
                int ix = bx * B + (i & 7);
                int iy = by * B + ((i >> 3) & 7);
                int iz = bz * B + (i >> 6);
                for (int axis = 0; axis < 3; axis++) {
                    int dx = axis == 0 ? 1 : 0;
                    int dy = axis == 1 ? 1 : 0;
                    int dz = axis == 2 ? 1 : 0;
                    float c = at(ix + dx, iy + dy, iz + dz, minWeight, b, bx, by, bz);
                    if (Float.isNaN(c) || (a > 0) == (c > 0)) {
                        continue;
                    }
                    // the four cells around this edge, in turn around the axis
                    int[][] around = axis == 0 ? new int[][]{{0, -1, -1}, {0, 0, -1}, {0, 0, 0}, {0, -1, 0}}
                            : axis == 1 ? new int[][]{{-1, 0, -1}, {-1, 0, 0}, {0, 0, 0}, {0, 0, -1}}
                            : new int[][]{{-1, -1, 0}, {0, -1, 0}, {0, 0, 0}, {-1, 0, 0}};
                    boolean ok = true;
                    for (int q = 0; q < 4 && ok; q++) {
                        quad[q] = vertexOf(ix + around[q][0], iy + around[q][1], iz + around[q][2], cellVertex, offset);
                        ok = quad[q] >= 0;
                    }
                    if (!ok) {
                        continue;
                    }
                    // face the observed (positive) side
                    if (a > 0) {
                        out.add(quad[0], quad[2], quad[1]);
                        out.add(quad[0], quad[3], quad[2]);
                    } else {
                        out.add(quad[0], quad[1], quad[2]);
                        out.add(quad[0], quad[2], quad[3]);
                    }
                }
            }
            return out.toArray();
        }).toList();
        float[] xyz = new float[3 * nv];
        int[] rgb = new int[nv];
        int o = 0;
        for (float[] p : parts) {
            for (int i = 0; i < p.length; i += 9, o++) {
                System.arraycopy(p, i, xyz, 3 * o, 3);
                rgb[o] = (clamp(p[i + 6]) << 16) | (clamp(p[i + 7]) << 8) | clamp(p[i + 8]);
            }
        }
        int nt = 0;
        for (int[] t : tris) {
            nt += t.length;
        }
        int[] tri = new int[nt];
        int to = 0;
        for (int[] t : tris) {
            System.arraycopy(t, 0, tri, to, t.length);
            to += t.length;
        }
        // vertex normals: area-weighted face normals
        float[] nrm = new float[3 * nv];
        for (int t = 0; t < nt; t += 3) {
            int a = tri[t];
            int b = tri[t + 1];
            int c = tri[t + 2];
            float ux = xyz[3 * b] - xyz[3 * a];
            float uy = xyz[3 * b + 1] - xyz[3 * a + 1];
            float uz = xyz[3 * b + 2] - xyz[3 * a + 2];
            float vx = xyz[3 * c] - xyz[3 * a];
            float vy = xyz[3 * c + 1] - xyz[3 * a + 1];
            float vz = xyz[3 * c + 2] - xyz[3 * a + 2];
            float nx = uy * vz - uz * vy;
            float ny = uz * vx - ux * vz;
            float nz = ux * vy - uy * vx;
            for (int v : new int[]{a, b, c}) {
                nrm[3 * v] += nx;
                nrm[3 * v + 1] += ny;
                nrm[3 * v + 2] += nz;
            }
        }
        for (int v = 0; v < nv; v++) {
            float l = (float) Math.sqrt(nrm[3 * v] * nrm[3 * v] + nrm[3 * v + 1] * nrm[3 * v + 1]
                    + nrm[3 * v + 2] * nrm[3 * v + 2]);
            if (l > 0) {
                nrm[3 * v] /= l;
                nrm[3 * v + 1] /= l;
                nrm[3 * v + 2] /= l;
            }
        }
        return PointCloud.mesh(xyz, rgb, nrm, nv, tri);
    }

    /** The 12 edges of a cell as pairs of corner numbers (bit 0 = +x, bit 1 = +y, bit 2 = +z). */
    private static final int[][] EDGES = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7},
            {0, 4}, {1, 5}, {2, 6}, {3, 7}};

    private int vertexOf(int ix, int iy, int iz, java.util.Map<Long, int[]> cellVertex, java.util.Map<Long, Integer> offset) {
        int bx = Math.floorDiv(ix, B);
        int by = Math.floorDiv(iy, B);
        int bz = Math.floorDiv(iz, B);
        long k = key(bx, by, bz);
        int[] local = cellVertex.get(k);
        if (local == null) {
            return -1;
        }
        int v = local[(ix - bx * B) + ((iy - by * B) << 3) + ((iz - bz * B) << 6)];
        return v < 0 ? -1 : offset.get(k) + v;
    }

    private float[] colorAt(int ix, int iy, int iz, Block hint, int hbx, int hby, int hbz) {
        int bx = Math.floorDiv(ix, B);
        int by = Math.floorDiv(iy, B);
        int bz = Math.floorDiv(iz, B);
        Block b = bx == hbx && by == hby && bz == hbz ? hint : blocks.get(key(bx, by, bz));
        if (b == null) {
            return null;
        }
        int i = (ix - bx * B) + ((iy - by * B) << 3) + ((iz - bz * B) << 6);
        if (b.weight[i] <= 0) {
            return null;
        }
        return new float[]{b.color[3 * i], b.color[3 * i + 1], b.color[3 * i + 2]};
    }

    /** Growable int array. */
    private static final class IntList {
        private int[] a = new int[3 * 64];
        private int n;

        void add(int x, int y, int z) {
            if (n + 3 > a.length) {
                a = java.util.Arrays.copyOf(a, a.length * 2);
            }
            a[n++] = x;
            a[n++] = y;
            a[n++] = z;
        }

        int[] toArray() {
            return java.util.Arrays.copyOf(a, n);
        }
    }

    private float diff(int ix, int iy, int iz, int axis, float center, float minWeight, Block b, int bx, int by, int bz) {
        int dx = axis == 0 ? 1 : 0;
        int dy = axis == 1 ? 1 : 0;
        int dz = axis == 2 ? 1 : 0;
        float p = at(ix + dx, iy + dy, iz + dz, minWeight, b, bx, by, bz);
        float m = at(ix - dx, iy - dy, iz - dz, minWeight, b, bx, by, bz);
        if (!Float.isNaN(p) && !Float.isNaN(m)) {
            return (p - m) / 2;
        }
        if (!Float.isNaN(p)) {
            return p - center;
        }
        if (!Float.isNaN(m)) {
            return center - m;
        }
        return 0;
    }

    private static int clamp(float v) {
        return Math.clamp(Math.round(v), 0, 255);
    }

    /** Growable float array (9 values per point). */
    private static final class FloatList {
        private float[] a = new float[9 * 64];
        private int n;

        void add(float... v) {
            if (n + v.length > a.length) {
                a = java.util.Arrays.copyOf(a, a.length * 2);
            }
            System.arraycopy(v, 0, a, n, v.length);
            n += v.length;
        }

        float[] toArray() {
            return java.util.Arrays.copyOf(a, n);
        }
    }
}
