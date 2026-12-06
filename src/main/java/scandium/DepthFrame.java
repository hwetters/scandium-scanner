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
package scandium;

import java.util.List;

/** A depth map in raw device units; 0 means "no measurement". */
@SuppressWarnings("java:S6218") // a result holder: never compared or used as a key, so identity equality is fine
public record DepthFrame(int width, int height, float[] raw) {

    public static DepthFrame fromGray16le(byte[] data, int width, int height) {
        var raw = new float[width * height];
        for (int i = 0; i < raw.length; i++) {
            raw[i] = (data[2 * i] & 0xff) | ((data[2 * i + 1] & 0xff) << 8);
        }
        return new DepthFrame(width, height, raw);
    }

    public float at(int x, int y) {
        if (x < 0 || y < 0 || x >= width || y >= height) {
            return 0;
        }
        return raw[y * width + x];
    }

    /**
     * Temporal average to reduce noise. A pixel is kept when it is valid in at least
     * half the frames and the valid samples agree (otherwise it is likely an edge).
     */
    public static DepthFrame average(List<DepthFrame> frames) {
        if (frames.isEmpty()) {
            throw new IllegalArgumentException("no frames");
        }
        if (frames.size() == 1) {
            return frames.getFirst();
        }
        DepthFrame first = frames.getFirst();
        int n = first.raw.length;
        float[] out = new float[n];
        int need = (frames.size() + 1) / 2;
        for (int i = 0; i < n; i++) {
            double sum = 0;
            double sumSq = 0;
            int count = 0;
            for (DepthFrame f : frames) {
                float v = f.raw[i];
                if (v > 0) {
                    sum += v;
                    sumSq += (double) v * v;
                    count++;
                }
            }
            if (count > 0 && count >= need) {
                double mean = sum / count;
                double variance = Math.max(0, sumSq / count - mean * mean);
                // reject flickering pixels: std dev above 1% of value
                if (Math.sqrt(variance) <= mean * 0.01) {
                    out[i] = (float) mean;
                }
            }
        }
        return new DepthFrame(first.width, first.height, out);
    }
}
