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

/** Marker dots in model coordinates, refined by running averages as they are seen again. */
public final class DotMap {

    private float[] pos = new float[3 * 64];
    private int[] seen = new int[64];
    private int count;

    public int size() {
        return count;
    }

    public float[] positions() {
        return Arrays.copyOf(pos, 3 * count);
    }

    /** Index of the nearest dot within maxDist, or -1. Linear scan: there are only tens of dots. */
    public int nearest(double x, double y, double z, double maxDist) {
        double best = maxDist * maxDist;
        int idx = -1;
        for (int i = 0; i < count; i++) {
            double dx = pos[3 * i] - x;
            double dy = pos[3 * i + 1] - y;
            double dz = pos[3 * i + 2] - z;
            double d = dx * dx + dy * dy + dz * dz;
            if (d < best) {
                best = d;
                idx = i;
            }
        }
        return idx;
    }

    public float x(int i) {
        return pos[3 * i];
    }

    public float y(int i) {
        return pos[3 * i + 1];
    }

    public float z(int i) {
        return pos[3 * i + 2];
    }

    /** Adds dots (already in model coordinates): merges with an existing dot within mergeDist, else appends. */
    public void addAll(float[] dots, double mergeDist) {
        for (int k = 0; k + 2 < dots.length; k += 3) {
            int i = nearest(dots[k], dots[k + 1], dots[k + 2], mergeDist);
            if (i >= 0) {
                int n = Math.min(seen[i], 50); // cap so the average keeps adapting a little
                pos[3 * i] = (pos[3 * i] * n + dots[k]) / (n + 1);
                pos[3 * i + 1] = (pos[3 * i + 1] * n + dots[k + 1]) / (n + 1);
                pos[3 * i + 2] = (pos[3 * i + 2] * n + dots[k + 2]) / (n + 1);
                seen[i]++;
            } else {
                if (count == seen.length) {
                    seen = Arrays.copyOf(seen, count * 2);
                    pos = Arrays.copyOf(pos, count * 6);
                }
                pos[3 * count] = dots[k];
                pos[3 * count + 1] = dots[k + 1];
                pos[3 * count + 2] = dots[k + 2];
                seen[count] = 1;
                count++;
            }
        }
    }
}
