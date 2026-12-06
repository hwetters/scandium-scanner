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

import java.awt.image.BufferedImage;
import java.util.Arrays;

/** Turbo colormap and depth/IR image rendering helpers. */
public final class Colormap {

    private static final int[] TURBO = new int[256];

    static {
        for (int i = 0; i < 256; i++) {
            double t = i / 255.0;
            double r = 0.13572138 + t * (4.61539260 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))));
            double g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))));
            double b = 0.10667330 + t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))));
            TURBO[i] = (clamp(r) << 16) | (clamp(g) << 8) | clamp(b);
        }
    }

    private Colormap() {
    }

    private static int clamp(double v) {
        return Math.clamp(Math.round(v * 255), 0, 255);
    }

    /** Turbo color for t in [0,1]. */
    public static int turbo(double t) {
        int i = (int) Math.round(Math.clamp(t, 0.0, 1.0) * 255);
        return TURBO[i];
    }

    /** Returns {low, high} raw values at the given percentiles of valid pixels, or null if none. */
    public static float[] percentileRange(DepthFrame f, double lowPct, double highPct) {
        var valid = new float[f.raw().length];
        int n = 0;
        for (float v : f.raw()) {
            if (v > 0) {
                valid[n++] = v;
            }
        }
        if (n == 0) {
            return null;
        }
        Arrays.sort(valid, 0, n);
        float lo = valid[(int) ((n - 1) * lowPct)];
        float hi = valid[(int) ((n - 1) * highPct)];
        if (hi <= lo) {
            hi = lo + 1;
        }
        return new float[]{lo, hi};
    }

    /** Colorizes depth: near = red, far = blue; invalid = black. */
    public static BufferedImage depthImage(DepthFrame f, float lo, float hi) {
        var img = new BufferedImage(f.width(), f.height(), BufferedImage.TYPE_INT_RGB);
        var px = new int[f.raw().length];
        float span = hi - lo;
        for (int i = 0; i < px.length; i++) {
            float v = f.raw()[i];
            px[i] = v > 0 ? turbo(1.0 - (v - lo) / span) : 0;
        }
        img.setRGB(0, 0, f.width(), f.height(), px, 0, f.width());
        return img;
    }

    /** 8-bit greyscale image from bytes at the given offset. */
    public static BufferedImage grayImage(byte[] data, int offset, int width, int height) {
        var img = new BufferedImage(width, height, BufferedImage.TYPE_BYTE_GRAY);
        byte[] dst = ((java.awt.image.DataBufferByte) img.getRaster().getDataBuffer()).getData();
        System.arraycopy(data, offset, dst, 0, width * height);
        return img;
    }

    /** RGB24 bytes to an image. */
    public static BufferedImage rgbImage(byte[] data, int width, int height) {
        var img = new BufferedImage(width, height, BufferedImage.TYPE_INT_RGB);
        var px = new int[width * height];
        for (int i = 0, j = 0; i < px.length; i++, j += 3) {
            px[i] = ((data[j] & 0xff) << 16) | ((data[j + 1] & 0xff) << 8) | (data[j + 2] & 0xff);
        }
        img.setRGB(0, 0, width, height, px, 0, width);
        return img;
    }
}
