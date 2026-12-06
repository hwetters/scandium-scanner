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

import scandium.CameraModel;
import scandium.DepthFrame;

/**
 * Finds the turntable's white marker dots in a depth map. The black disc returns no depth, so each
 * white dot shows up as a small, isolated, flat island of valid pixels. Returns their 3D centroids.
 */
public final class DotDetector {

    /** Pixel-count range of an island accepted as a dot. */
    public static final int MIN_PIXELS = 30;
    public static final int MAX_PIXELS = 800;

    /** Hidden constructor */
    private DotDetector() {
    	super();
    }

    public static float[] detect(DepthFrame f, CameraModel cam, double near, double far) {
        return detect(f, cam, near, far, null);
    }

    /**
     * As {@link #detect(DepthFrame, CameraModel, double, double)}; if {@code moments} is given, also
     * adds per dot the pixel means {u·raw, u, raw, v·raw, v}. From these the dot's centroid can be
     * recomputed exactly for any intrinsics: with z = s·raw + z0,
     * x = (s·mean(u·raw) + z0·mean(u) − cx·(s·mean(raw) + z0)) / fx, likewise y; z = s·mean(raw) + z0.
     */
    public static float[] detect(DepthFrame f, CameraModel cam, double near, double far, java.util.List<double[]> moments) {
        int w = f.width();
        int h = f.height();
        float[] raw = f.raw();
        var label = new int[w * h];
        var stack = new int[w * h];
        var out = new float[3 * 64];
        int found = 0;
        int next = 1;
        var p = new double[3];
        for (int start = 0; start < raw.length; start++) {
            if (raw[start] <= 0 || label[start] != 0) {
                continue;
            }
            // flood fill (4-connected), stopping early once too big to be a dot
            int sp = 0;
            stack[sp++] = start;
            label[start] = next;
            int size = 0;
            double sx = 0;
            double sy = 0;
            double sz = 0;
            double mur = 0;
            double mu = 0;
            double mr = 0;
            double mvr = 0;
            double mv = 0;
            double zmin = Double.MAX_VALUE;
            double zmax = -Double.MAX_VALUE;
            boolean inRange = true;
            boolean touchesBorder = false;
            while (sp > 0) {
                int i = stack[--sp];
                int x = i % w;
                int y = i / w;
                size++;
                if (size <= MAX_PIXELS) {
                    double z = cam.mm(raw[i]);
                    if (z < near || z > far) {
                        inRange = false;
                    }
                    cam.unproject(x, y, z, p);
                    mur += (double) x * raw[i];
                    mu += x;
                    mr += raw[i];
                    mvr += (double) y * raw[i];
                    mv += y;
                    sx += p[0];
                    sy += p[1];
                    sz += p[2];
                    zmin = Math.min(zmin, z);
                    zmax = Math.max(zmax, z);
                }
                if (x == 0 || y == 0 || x == w - 1 || y == h - 1) {
                    touchesBorder = true;
                }
                if (x > 0) {
                    sp = push(raw, label, stack, sp, i - 1, next);
                }
                if (x < w - 1) {
                    sp = push(raw, label, stack, sp, i + 1, next);
                }
                if (y > 0) {
                    sp = push(raw, label, stack, sp, i - w, next);
                }
                if (y < h - 1) {
                    sp = push(raw, label, stack, sp, i + w, next);
                }
            }
            next++;
            double meanZ = sz / Math.max(1, size);
            boolean flat = (zmax - zmin) < Math.max(1.0, meanZ * 0.03);
            if (size >= MIN_PIXELS && size <= MAX_PIXELS && inRange && flat && !touchesBorder) {
                if (3 * found + 3 > out.length) {
                    out = java.util.Arrays.copyOf(out, out.length * 2);
                }
                out[3 * found] = (float) (sx / size);
                out[3 * found + 1] = (float) (sy / size);
                out[3 * found + 2] = (float) (sz / size);
                if (moments != null) {
                    moments.add(new double[]{mur / size, mu / size, mr / size, mvr / size, mv / size});
                }
                found++;
            }
        }
        return java.util.Arrays.copyOf(out, 3 * found);
    }

    private static int push(float[] raw, int[] label, int[] stack, int sp, int j, int lab) {
        if (raw[j] > 0 && label[j] == 0) {
            label[j] = lab;
            stack[sp++] = j;
        }
        return sp;
    }
}
