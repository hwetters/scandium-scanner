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
package scandium.view;

import java.io.BufferedReader;
import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Loads STL (binary or ASCII) and PLY (binary little endian or ASCII; points or meshes). */
public final class ModelIO {

	/** Hidden constructor */
    private ModelIO() {
    	super();
    }

    public static TriMesh load(Path path) throws IOException {
        String name = path.getFileName().toString().toLowerCase(Locale.ROOT);
        byte[] data = Files.readAllBytes(path);
        if (name.endsWith(".stl")) {
            return stl(data);
        }
        if (name.endsWith(".ply")) {
            return ply(data);
        }
        throw new IOException("Unsupported file type (use .stl or .ply): " + path.getFileName());
    }

    // ---------------------------------------------------------------- STL

    static TriMesh stl(byte[] d) throws IOException {
        if (d.length >= 84) {
            var bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN);
            long n = bb.getInt(80) & 0xffffffffL;
            if (84 + n * 50 == d.length) {
                float[] soup = new float[(int) n * 9];
                for (int t = 0; t < n; t++) {
                    int o = 84 + t * 50 + 12; // skip the facet normal
                    for (int k = 0; k < 9; k++) {
                        soup[t * 9 + k] = bb.getFloat(o + 4 * k);
                    }
                }
                return TriMesh.fromSoup(soup);
            }
        }
        // ASCII: collect "vertex x y z" lines
        var verts = new ArrayList<float[]>();
        try (var r = new BufferedReader(new InputStreamReader(new ByteArrayInputStream(d), StandardCharsets.US_ASCII))) {
            String line;
            while ((line = r.readLine()) != null) {
                line = line.trim();
                if (line.startsWith("vertex")) {
                    String[] p = line.split("\\s+");
                    verts.add(new float[]{Float.parseFloat(p[1]), Float.parseFloat(p[2]), Float.parseFloat(p[3])});
                }
            }
        }
        if (verts.isEmpty() || verts.size() % 3 != 0) {
            throw new IOException("Not a valid STL file");
        }
        var soup = new float[verts.size() * 3];
        for (int i = 0; i < verts.size(); i++) {
            System.arraycopy(verts.get(i), 0, soup, 3 * i, 3);
        }
        return TriMesh.fromSoup(soup);
    }

    // ---------------------------------------------------------------- PLY

    private record Prop(String name, String type, String countType, boolean list) {
    }

    private record Element(String name, int count, List<Prop> props) {
    }

    static TriMesh ply(byte[] d) throws IOException {
        int end = indexOf(d, "end_header".getBytes(StandardCharsets.US_ASCII));
        if (end < 0 || !new String(d, 0, Math.min(3, d.length), StandardCharsets.US_ASCII).equals("ply")) {
            throw new IOException("Not a PLY file");
        }
        int bodyStart = end + "end_header".length();
        while (bodyStart < d.length && (d[bodyStart] == '\r' || d[bodyStart] == '\n')) {
            bodyStart++;
            if (d[bodyStart - 1] == '\n') {
                break;
            }
        }
        String header = new String(d, 0, end, StandardCharsets.US_ASCII);
        String format = null;
        var elements = new ArrayList<Element>();
        for (String line : header.split("\r?\n")) {
            String[] p = line.trim().split("\\s+");
            switch (p[0]) {
                case "format" -> format = p[1];
                case "element" -> elements.add(new Element(p[1], Integer.parseInt(p[2]), new ArrayList<>()));
                case "property" -> {
                    Element e = elements.getLast();
                    if (p[1].equals("list")) {
                        e.props().add(new Prop(p[4], p[3], p[2], true));
                    } else {
                        e.props().add(new Prop(p[2], p[1], null, false));
                    }
                }
                default -> {
                    // comments, obj_info and unknown header lines carry nothing we need
                }
            }
        }
        if (format == null) {
            throw new IOException("PLY without format line");
        }
        Reader rd = switch (format) {
            case "binary_little_endian" -> new BinReader(d, bodyStart, ByteOrder.LITTLE_ENDIAN);
            case "binary_big_endian" -> new BinReader(d, bodyStart, ByteOrder.BIG_ENDIAN);
            case "ascii" -> new AsciiReader(d, bodyStart);
            default -> throw new IOException("Unsupported PLY format " + format);
        };
        float[] v = null;
        float[] n = null;
        int[] rgb = null;
        int[] tri = null;
        for (Element e : elements) {
            if (e.name().equals("vertex")) {
                v = new float[e.count() * 3];
                boolean hasN = e.props().stream().anyMatch(p -> p.name().equals("nx"));
                boolean hasC = e.props().stream().anyMatch(p -> p.name().equals("red"));
                n = hasN ? new float[e.count() * 3] : null;
                rgb = hasC ? new int[e.count()] : null;
                for (int i = 0; i < e.count(); i++) {
                    int r = 0;
                    int g = 0;
                    int b = 0;
                    for (Prop p : e.props()) {
                        if (p.list()) {
                            int c = (int) rd.read(p.countType());
                            for (int k = 0; k < c; k++) {
                                rd.read(p.type());
                            }
                            continue;
                        }
                        double val = rd.read(p.type());
                        switch (p.name()) {
                            case "x" -> v[3 * i] = (float) val;
                            case "y" -> v[3 * i + 1] = (float) val;
                            case "z" -> v[3 * i + 2] = (float) val;
                            case "nx" -> n[3 * i] = (float) val;
                            case "ny" -> n[3 * i + 1] = (float) val;
                            case "nz" -> n[3 * i + 2] = (float) val;
                            case "red" -> r = (int) val;
                            case "green" -> g = (int) val;
                            case "blue" -> b = (int) val;
                            default -> {
                                // other vertex properties (alpha, quality, …) are read and skipped
                            }
                        }
                    }
                    if (rgb != null) {
                        rgb[i] = (r << 16) | (g << 8) | b;
                    }
                }
            } else if (e.name().equals("face")) {
                var buf = new int[e.count() * 3];
                int m = 0;
                for (int i = 0; i < e.count(); i++) {
                    for (Prop p : e.props()) {
                        if (!p.list()) {
                            rd.read(p.type());
                            continue;
                        }
                        int c = (int) rd.read(p.countType());
                        var idx = new int[c];
                        for (int k = 0; k < c; k++) {
                            idx[k] = (int) rd.read(p.type());
                        }
                        if (p.name().startsWith("vertex_ind")) {
                            for (int k = 1; k + 1 < c; k++) { // fan-triangulate polygons
                                if (m + 3 > buf.length) {
                                    buf = java.util.Arrays.copyOf(buf, buf.length * 2);
                                }
                                buf[m++] = idx[0];
                                buf[m++] = idx[k];
                                buf[m++] = idx[k + 1];
                            }
                        }
                    }
                }
                tri = java.util.Arrays.copyOf(buf, m);
            } else {
                for (int i = 0; i < e.count(); i++) { // skip unknown elements
                    for (Prop p : e.props()) {
                        if (p.list()) {
                            int c = (int) rd.read(p.countType());
                            for (int k = 0; k < c; k++) {
                                rd.read(p.type());
                            }
                        } else {
                            rd.read(p.type());
                        }
                    }
                }
            }
        }
        if (v == null) {
            throw new IOException("PLY has no vertices");
        }
        return new TriMesh(v, n, rgb, tri);
    }

    private interface Reader {
        double read(String type) throws IOException;
    }

    private static final class BinReader implements Reader {
        private final ByteBuffer bb;

        BinReader(byte[] d, int start, ByteOrder order) {
            bb = ByteBuffer.wrap(d).order(order);
            bb.position(start);
        }

        @Override
        public double read(String type) throws IOException {
            try {
                return switch (type) {
                    case "char", "int8" -> bb.get();
                    case "uchar", "uint8" -> bb.get() & 0xff;
                    case "short", "int16" -> bb.getShort();
                    case "ushort", "uint16" -> bb.getShort() & 0xffff;
                    case "int", "int32" -> bb.getInt();
                    case "uint", "uint32" -> bb.getInt() & 0xffffffffL;
                    case "float", "float32" -> bb.getFloat();
                    case "double", "float64" -> bb.getDouble();
                    default -> throw new IOException("Unknown PLY type " + type);
                };
            } catch (java.nio.BufferUnderflowException _) {
                throw new IOException("PLY file is truncated");
            }
        }
    }

    private static final class AsciiReader implements Reader {
        private final String[] tokens;
        private int pos;

        AsciiReader(byte[] d, int start) {
            tokens = new String(d, start, d.length - start, StandardCharsets.US_ASCII).trim().split("\\s+");
        }

        @Override
        public double read(String type) throws IOException {
            if (pos >= tokens.length) {
                throw new IOException("PLY file is truncated");
            }
            return Double.parseDouble(tokens[pos++]);
        }
    }

    private static int indexOf(byte[] d, byte[] pat) {
        outer:
        for (int i = 0; i + pat.length <= Math.min(d.length, 1 << 16); i++) {
            for (int k = 0; k < pat.length; k++) {
                if (d[i + k] != pat[k]) {
                    continue outer;
                }
            }
            return i;
        }
        return -1;
    }
}
