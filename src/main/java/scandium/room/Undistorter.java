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

/**
 * Removes lens distortion from Kinect frames: resamples colour (bilinear) and registered depth
 * (nearest pixel, so depth edges are not blended) onto an ideal pinhole camera with the same focal
 * lengths and centre. Everything downstream (tracking, fusion) can then use a plain pinhole model.
 * The source position of every output pixel is computed once.
 */
final class Undistorter {

    private final int w;
    private final int h;
    /** Source pixel (bilinear base index) per output pixel, -1 outside the image. */
    private final int[] base;
    private final float[] fu;
    private final float[] fv;
    /** Nearest source pixel per output pixel, -1 outside. */
    private final int[] nearest;

    Undistorter(KinectCalibration c, int w, int h) {
        this.w = w;
        this.h = h;
        base = new int[w * h];
        fu = new float[w * h];
        fv = new float[w * h];
        nearest = new int[w * h];
        for (int v = 0; v < h; v++) {
            for (int u = 0; u < w; u++) {
                int i = v * w + u;
                double x = (u - c.cx()) / c.fx();
                double y = (v - c.cy()) / c.fy();
                double f = c.factor(x, y);
                double su = c.fx() * x * f + c.cx();
                double sv = c.fy() * y * f + c.cy();
                int iu = (int) Math.floor(su);
                int iv = (int) Math.floor(sv);
                if (iu < 0 || iv < 0 || iu >= w - 1 || iv >= h - 1) {
                    base[i] = -1;
                    nearest[i] = -1;
                    continue;
                }
                base[i] = iv * w + iu;
                fu[i] = (float) (su - iu);
                fv[i] = (float) (sv - iv);
                nearest[i] = (int) Math.round(sv) * w + (int) Math.round(su);
            }
        }
    }

    short[] depth(short[] src) {
        short[] out = new short[w * h];
        for (int i = 0; i < out.length; i++) {
            int s = nearest[i];
            out[i] = s < 0 ? 0 : src[s];
        }
        return out;
    }

    byte[] rgb(byte[] src) {
        byte[] out = new byte[w * h * 3];
        for (int i = 0; i < w * h; i++) {
            int b = base[i];
            if (b < 0) {
                continue;
            }
            float a = fu[i];
            float c = fv[i];
            for (int ch = 0; ch < 3; ch++) {
                float p00 = src[3 * b + ch] & 0xff;
                float p01 = src[3 * (b + 1) + ch] & 0xff;
                float p10 = src[3 * (b + w) + ch] & 0xff;
                float p11 = src[3 * (b + w + 1) + ch] & 0xff;
                float top = p00 + (p01 - p00) * a;
                float bot = p10 + (p11 - p10) * a;
                out[3 * i + ch] = (byte) Math.round(top + (bot - top) * c);
            }
        }
        return out;
    }
}
