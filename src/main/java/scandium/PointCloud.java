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

import java.io.BufferedOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;

/**
 * Points (mm, camera space: x right, y down, z forward) plus per-point RGB, with an optional
 * triangle mesh built from the depth grid.
 */
public final class PointCloud {

    public final float[] xyz;
    public final int[] rgb;
    public final int count;
    /** Triangles as point indices (3 per triangle); empty if no mesh was built. */
    public final int[] triangles;
    /** Unit normals (3 per point), or null. */
    public final float[] normals;

    private PointCloud(float[] xyz, int[] rgb, int count, int[] triangles, float[] normals) {
        this.xyz = xyz;
        this.rgb = rgb;
        this.count = count;
        this.triangles = triangles;
        this.normals = normals;
    }

    /** A plain point cloud with colors and optional normals. */
    public static PointCloud of(float[] xyz, int[] rgb, float[] normals, int count) {
        return new PointCloud(xyz, rgb, count, new int[0], normals);
    }

    /** A triangle mesh: vertices with colours and normals, 3 vertex indices per triangle. */
    public static PointCloud mesh(float[] xyz, int[] rgb, float[] normals, int count, int[] triangles) {
        return new PointCloud(xyz, rgb, count, triangles, normals);
    }

    /** Writes the triangles as binary STL (millimetres; no colours, which STL cannot hold). */
    public void writeStl(Path path) throws IOException {
        try (var out = new BufferedOutputStream(Files.newOutputStream(path), 1 << 20)) {
            byte[] header = new byte[80];
            byte[] title = "Scandium Scanner mesh, units mm".getBytes(StandardCharsets.US_ASCII);
            System.arraycopy(title, 0, header, 0, title.length);
            out.write(header);
            int n = triangles.length / 3;
            out.write(ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN).putInt(n).array());
            ByteBuffer bb = ByteBuffer.allocate(50).order(ByteOrder.LITTLE_ENDIAN);
            for (int t = 0; t < n; t++) {
                int a = triangles[3 * t];
                int b = triangles[3 * t + 1];
                int c = triangles[3 * t + 2];
                float ux = xyz[3 * b] - xyz[3 * a];
                float uy = xyz[3 * b + 1] - xyz[3 * a + 1];
                float uz = xyz[3 * b + 2] - xyz[3 * a + 2];
                float vx = xyz[3 * c] - xyz[3 * a];
                float vy = xyz[3 * c + 1] - xyz[3 * a + 1];
                float vz = xyz[3 * c + 2] - xyz[3 * a + 2];
                float nx = uy * vz - uz * vy;
                float ny = uz * vx - ux * vz;
                float nz = ux * vy - uy * vx;
                float l = (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
                if (l > 0) {
                    nx /= l;
                    ny /= l;
                    nz /= l;
                }
                bb.clear();
                bb.putFloat(nx).putFloat(ny).putFloat(nz);
                for (int v : new int[]{a, b, c}) {
                    bb.putFloat(xyz[3 * v]).putFloat(xyz[3 * v + 1]).putFloat(xyz[3 * v + 2]);
                }
                bb.putShort((short) 0);
                out.write(bb.array());
            }
        }
    }

    /**
     * Back-projects a depth frame.
     *
     * @param nearMm   discard points closer than this
     * @param farMm    discard points farther than this
     * @param step     pixel decimation (1 = every pixel)
     * @param withMesh also connect neighbouring pixels into triangles where depth is continuous
     */
    public static PointCloud fromDepth(DepthFrame f, CameraModel cam, double nearMm, double farMm,
                                       int step, boolean withMesh) {
        int gw = (f.width() + step - 1) / step;
        int gh = (f.height() + step - 1) / step;
        var index = new int[gw * gh];
        var xyz = new float[gw * gh * 3];
        var rgb = new int[gw * gh];
        var p = new double[3];
        int n = 0;
        for (int gy = 0; gy < gh; gy++) {
            for (int gx = 0; gx < gw; gx++) {
                int u = gx * step;
                int v = gy * step;
                float raw = f.raw()[v * f.width() + u];
                double z = cam.mm(raw);
                if (raw <= 0 || z < nearMm || z > farMm) {
                    index[gy * gw + gx] = -1;
                    continue;
                }
                cam.unproject(u, v, z, p);
                xyz[3 * n] = (float) p[0];
                xyz[3 * n + 1] = (float) p[1];
                xyz[3 * n + 2] = (float) p[2];
                rgb[n] = Colormap.turbo(1.0 - (z - nearMm) / Math.max(1e-6, farMm - nearMm));
                index[gy * gw + gx] = n++;
            }
        }
        var tris = new int[0];
        if (withMesh) {
            var t = new int[(gw - 1) * (gh - 1) * 6];
            int m = 0;
            for (int gy = 0; gy + 1 < gh; gy++) {
                for (int gx = 0; gx + 1 < gw; gx++) {
                    int a = index[gy * gw + gx];
                    int b = index[gy * gw + gx + 1];
                    int c = index[(gy + 1) * gw + gx];
                    int d = index[(gy + 1) * gw + gx + 1];
                    if (a >= 0 && b >= 0 && c >= 0 && continuous(xyz, a, b, c)) {
                        t[m++] = a;
                        t[m++] = c;
                        t[m++] = b;
                    }
                    if (b >= 0 && c >= 0 && d >= 0 && continuous(xyz, b, c, d)) {
                        t[m++] = b;
                        t[m++] = c;
                        t[m++] = d;
                    }
                }
            }
            tris = java.util.Arrays.copyOf(t, m);
        }
        return new PointCloud(xyz, rgb, n, tris, null);
    }

    /** No depth jump larger than 3% of the depth between triangle corners (avoids "curtains" at edges). */
    private static boolean continuous(float[] xyz, int a, int b, int c) {
        float za = xyz[3 * a + 2];
        float zb = xyz[3 * b + 2];
        float zc = xyz[3 * c + 2];
        float lo = Math.min(za, Math.min(zb, zc));
        float hi = Math.max(za, Math.max(zb, zc));
        return hi - lo <= lo * 0.03f;
    }

    /** Writes a binary little-endian PLY (vertices with colour, plus faces if present). */
    public void writePly(Path path) throws IOException {
        var h = new StringBuilder();
        h.append("ply\nformat binary_little_endian 1.0\n");
        h.append("comment Revopoint MINI capture, units mm\n");
        h.append("element vertex ").append(count).append('\n');
        h.append("property float x\nproperty float y\nproperty float z\n");
        if (normals != null) {
            h.append("property float nx\nproperty float ny\nproperty float nz\n");
        }
        h.append("property uchar red\nproperty uchar green\nproperty uchar blue\n");
        if (triangles.length > 0) {
            h.append("element face ").append(triangles.length / 3).append('\n');
            h.append("property list uchar int vertex_indices\n");
        }
        h.append("end_header\n");
        try (var os = new BufferedOutputStream(Files.newOutputStream(path), 1 << 16);
             var out = new DataOutputStream(os)) {
            out.write(h.toString().getBytes(StandardCharsets.US_ASCII));
            var bb = ByteBuffer.allocate(27).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < count; i++) {
                bb.clear();
                bb.putFloat(xyz[3 * i]).putFloat(xyz[3 * i + 1]).putFloat(xyz[3 * i + 2]);
                if (normals != null) {
                    bb.putFloat(normals[3 * i]).putFloat(normals[3 * i + 1]).putFloat(normals[3 * i + 2]);
                }
                int c = rgb[i];
                bb.put((byte) (c >> 16)).put((byte) (c >> 8)).put((byte) c);
                out.write(bb.array(), 0, bb.position());
            }
            var fb = ByteBuffer.allocate(13).order(ByteOrder.LITTLE_ENDIAN);
            for (int i = 0; i < triangles.length; i += 3) {
                fb.clear();
                fb.put((byte) 3).putInt(triangles[i]).putInt(triangles[i + 1]).putInt(triangles[i + 2]);
                out.write(fb.array(), 0, 13);
            }
        }
    }
}
