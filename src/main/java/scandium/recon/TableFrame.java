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

import java.util.ArrayDeque;
import java.util.Arrays;

import scandium.PointCloud;

/**
 * Re-expresses a turntable model in "table coordinates": origin at the turntable centre on the
 * table surface, Z up along the axis, X/Y in the table plane. Objects then stand on the XY plane,
 * which is what CAD and slicer software expect.
 */
public final class TableFrame {

    private TableFrame() {
    }

    /** Rotation rows: e1, e2, axis (all unit, right-handed). */
    static double[][] basis(double[] axis) {
        double[] a = normalize(axis);
        // any vector not parallel to the axis; camera z works since the axis is near camera -y
        double[] ref = Math.abs(a[2]) < 0.9 ? new double[]{0, 0, 1} : new double[]{1, 0, 0};
        double[] e1 = normalize(DotTurntable.cross(ref, a));
        double[] e2 = DotTurntable.cross(a, e1);
        return new double[][]{e1, e2, a};
    }

    public static PointCloud toTableFrame(PointCloud c, double[] axis, double[] origin) {
        double[][] b = basis(axis);
        var xyz = new float[c.count * 3];
        float[] nor = c.normals == null ? null : new float[c.count * 3];
        for (int i = 0; i < c.count; i++) {
            double x = c.xyz[3 * i] - origin[0];
            double y = c.xyz[3 * i + 1] - origin[1];
            double z = c.xyz[3 * i + 2] - origin[2];
            for (int r = 0; r < 3; r++) {
                xyz[3 * i + r] = (float) (b[r][0] * x + b[r][1] * y + b[r][2] * z);
            }
            if (nor != null) {
                double nx = c.normals[3 * i];
                double ny = c.normals[3 * i + 1];
                double nz = c.normals[3 * i + 2];
                for (int r = 0; r < 3; r++) {
                    nor[3 * i + r] = (float) (b[r][0] * nx + b[r][1] * ny + b[r][2] * nz);
                }
            }
        }
        return PointCloud.of(xyz, c.rgb.clone(), nor, c.count);
    }

    /**
     * For display in the camera-style viewer (y down, z away): table frame (x, y, z-up) becomes
     * (x, -z, y), a proper rotation, so the object stands upright on screen.
     */
    public static PointCloud forDisplay(PointCloud t) {
        var xyz = new float[t.count * 3];
        for (int i = 0; i < t.count; i++) {
            xyz[3 * i] = t.xyz[3 * i];
            xyz[3 * i + 1] = -t.xyz[3 * i + 2];
            xyz[3 * i + 2] = t.xyz[3 * i + 1];
        }
        return PointCloud.of(xyz, t.rgb, null, t.count);
    }

    /**
     * Adds a flat layer of downward-facing points at height z0 under the object's footprint, so
     * surface reconstruction closes the open bottom with a flat base instead of a bulge.
     * The footprint is where points exist between z0 and z0 + band, closed and hole-filled on a grid.
     */
    public static PointCloud addBaseCap(PointCloud t, double z0, double band, double grid) {
        double minX = Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;
        int inBand = 0;
        for (int i = 0; i < t.count; i++) {
            double z = t.xyz[3 * i + 2];
            if (z >= z0 && z <= z0 + band) {
                minX = Math.min(minX, t.xyz[3 * i]);
                maxX = Math.max(maxX, t.xyz[3 * i]);
                minY = Math.min(minY, t.xyz[3 * i + 1]);
                maxY = Math.max(maxY, t.xyz[3 * i + 1]);
                inBand++;
            }
        }
        if (inBand < 10) {
            return t;
        }
        int pad = 3;
        int w = (int) Math.ceil((maxX - minX) / grid) + 1 + 2 * pad;
        int h = (int) Math.ceil((maxY - minY) / grid) + 1 + 2 * pad;
        var occ = new boolean[w * h];
        for (int i = 0; i < t.count; i++) {
            double z = t.xyz[3 * i + 2];
            if (z >= z0 && z <= z0 + band) {
                int gx = (int) ((t.xyz[3 * i] - minX) / grid) + pad;
                int gy = (int) ((t.xyz[3 * i + 1] - minY) / grid) + pad;
                occ[gy * w + gx] = true;
            }
        }
        occ = erode(dilate(occ, w, h, 2), w, h, 2); // close small gaps in the outline
        var outside = new boolean[w * h]; // flood fill from the border: anything unreached is inside
        var q = new ArrayDeque<Integer>();
        q.add(0);
        outside[0] = true;
        while (!q.isEmpty()) {
            int i = q.poll();
            int x = i % w;
            int y = i / w;
            int[] nb = {x > 0 ? i - 1 : -1, x < w - 1 ? i + 1 : -1, y > 0 ? i - w : -1, y < h - 1 ? i + w : -1};
            for (int j : nb) {
                if (j >= 0 && !outside[j] && !occ[j]) {
                    outside[j] = true;
                    q.add(j);
                }
            }
        }
        int cap = 0;
        for (int i = 0; i < w * h; i++) {
            if (!outside[i]) {
                cap++;
            }
        }
        int n = t.count + cap;
        float[] xyz = Arrays.copyOf(t.xyz, n * 3);
        float[] nor = t.normals != null ? Arrays.copyOf(t.normals, n * 3) : new float[n * 3];
        int[] rgb = Arrays.copyOf(t.rgb, n);
        int o = t.count;
        for (int i = 0; i < w * h; i++) {
            if (outside[i]) {
                continue;
            }
            int col = i % w; // grid cell of index i
            int row = i / w;
            xyz[3 * o] = (float) (minX + (col - pad + 0.5) * grid);
            xyz[3 * o + 1] = (float) (minY + (row - pad + 0.5) * grid);
            xyz[3 * o + 2] = (float) z0;
            nor[3 * o + 2] = -1;
            rgb[o] = 0x808080;
            o++;
        }
        return PointCloud.of(xyz, rgb, nor, n);
    }

    private static boolean[] dilate(boolean[] m, int w, int h, int r) {
        var o = new boolean[m.length];
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                if (!m[y * w + x]) {
                    continue;
                }
                for (int dy = -r; dy <= r; dy++) {
                    for (int dx = -r; dx <= r; dx++) {
                        int xx = x + dx;
                        int yy = y + dy;
                        if (xx >= 0 && yy >= 0 && xx < w && yy < h && dx * dx + dy * dy <= r * r) {
                            o[yy * w + xx] = true;
                        }
                    }
                }
            }
        }
        return o;
    }

    private static boolean[] erode(boolean[] m, int w, int h, int r) {
        var inv = new boolean[m.length];
        for (int i = 0; i < m.length; i++) {
            inv[i] = !m[i];
        }
        boolean[] d = dilate(inv, w, h, r);
        var o = new boolean[m.length];
        for (int i = 0; i < m.length; i++) {
            o[i] = !d[i];
        }
        return o;
    }

    private static double[] normalize(double[] v) {
        double n = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        return new double[]{v[0] / n, v[1] / n, v[2] / n};
    }
}
