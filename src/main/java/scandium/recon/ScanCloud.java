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

/** Points with unit normals (mm), as used for registration and fusion. */
public final class ScanCloud {

    public final float[] p;
    public final float[] n;
    public final int count;

    public ScanCloud(float[] p, float[] n, int count) {
        this.p = p;
        this.n = n;
        this.count = count;
    }

    /**
     * Back-projects a depth frame, keeping pixels in [near, far] mm whose neighbours (at distance
     * {@code step}) are valid and continuous. Normals come from central differences on the grid and
     * point towards the camera.
     */
    public static ScanCloud fromDepth(DepthFrame f, CameraModel cam, double near, double far, int step) {
        int w = f.width();
        int h = f.height();
        float[] raw = f.raw();
        int max = ((w + step - 1) / step) * ((h + step - 1) / step);
        float[] p = new float[max * 3];
        float[] n = new float[max * 3];
        int c = 0;
        var a = new double[3];
        var b = new double[3];
        var l = new double[3];
        var r = new double[3];
        var u = new double[3];
        var d = new double[3];
        for (int y = step; y < h - step; y += step) {
            for (int x = step; x < w - step; x += step) {
                double z = cam.mm(raw[y * w + x]);
                if (!(z >= near && z <= far)) {
                    continue;
                }
                double zl = cam.mm(raw[y * w + x - step]);
                double zr = cam.mm(raw[y * w + x + step]);
                double zu = cam.mm(raw[(y - step) * w + x]);
                double zd = cam.mm(raw[(y + step) * w + x]);
                double jump = Math.max(1.0, z * 0.01); // reject depth discontinuities (silhouettes)
                if (!ok(zl, z, near, far, jump) || !ok(zr, z, near, far, jump)
                        || !ok(zu, z, near, far, jump) || !ok(zd, z, near, far, jump)) {
                    continue;
                }
                cam.unproject(x, y, z, a);
                cam.unproject((double) x - step, y, zl, l);
                cam.unproject((double) x + step, y, zr, r);
                cam.unproject(x, (double) y - step, zu, u);
                cam.unproject(x, (double) y + step, zd, d);
                double dxx = r[0] - l[0];
                double dxy = r[1] - l[1];
                double dxz = r[2] - l[2];
                double dyx = d[0] - u[0];
                double dyy = d[1] - u[1];
                double dyz = d[2] - u[2];
                b[0] = dxy * dyz - dxz * dyy;
                b[1] = dxz * dyx - dxx * dyz;
                b[2] = dxx * dyy - dxy * dyx;
                double len = Math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
                if (len < 1e-12) {
                    continue;
                }
                // orient towards the camera (camera at origin looking along +z)
                double sign = (b[0] * a[0] + b[1] * a[1] + b[2] * a[2]) > 0 ? -1 : 1;
                p[3 * c] = (float) a[0];
                p[3 * c + 1] = (float) a[1];
                p[3 * c + 2] = (float) a[2];
                n[3 * c] = (float) (sign * b[0] / len);
                n[3 * c + 1] = (float) (sign * b[1] / len);
                n[3 * c + 2] = (float) (sign * b[2] / len);
                c++;
            }
        }
        return new ScanCloud(p, n, c);
    }

    private static boolean ok(double zn, double z, double near, double far, double jump) {
        return zn >= near && zn <= far && Math.abs(zn - z) <= jump;
    }

    /** Copy transformed by a rigid matrix. */
    public ScanCloud transformed(double[] m) {
        var q = new float[count * 3];
        var qn = new float[count * 3];
        for (int i = 0; i < count; i++) {
            double x = p[3 * i];
            double y = p[3 * i + 1];
            double z = p[3 * i + 2];
            q[3 * i] = (float) (m[0] * x + m[1] * y + m[2] * z + m[3]);
            q[3 * i + 1] = (float) (m[4] * x + m[5] * y + m[6] * z + m[7]);
            q[3 * i + 2] = (float) (m[8] * x + m[9] * y + m[10] * z + m[11]);
            double nx = n[3 * i];
            double ny = n[3 * i + 1];
            double nz = n[3 * i + 2];
            qn[3 * i] = (float) (m[0] * nx + m[1] * ny + m[2] * nz);
            qn[3 * i + 1] = (float) (m[4] * nx + m[5] * ny + m[6] * nz);
            qn[3 * i + 2] = (float) (m[8] * nx + m[9] * ny + m[10] * nz);
        }
        return new ScanCloud(q, qn, count);
    }
}
