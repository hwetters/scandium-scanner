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

import java.io.BufferedReader;
import java.io.File;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/**
 * Turns a point cloud (table frame, with normals) into a printable mesh using FreeCAD in headless
 * mode: Poisson surface reconstruction (Reverse Engineering workbench), trim below the table,
 * drop small loose pieces, close holes, write STL.
 */
public final class FreeCadMesher {

    public record Result(Path stl, int facets, boolean solid, int components, String log) {
    }

    private FreeCadMesher() {
    }

    /** Command prefix that runs FreeCAD's console executable, or null if none is found. */
    /** Headless FreeCAD command: the one set in Settings, else the detected one; null if none. */
    public static List<String> findFreeCadCmd() {
        String configured = AppSettings.get().freecadCmdCommand();
        return configured.isBlank() ? detectFreeCadCmd() : ExternalTools.split(configured);
    }

    /** Detected headless FreeCAD (FreeCADCmd) command, or null. */
    public static List<String> detectFreeCadCmd() {
        Path exe = findExecutable("freecadcmd", "FreeCADCmd");
        if (exe != null) {
            return List.of(exe.toString());
        }
        if (findExecutable(FLATPAK) != null && flatpakInstalled(FREECAD_FLATPAK)) {
            return List.of(FLATPAK, "run", "--command=FreeCADCmd", FREECAD_FLATPAK);
        }
        return null;
    }

    private static final String FREECAD_FLATPAK = "org.freecad.FreeCAD";
    /** The flatpak command, and the name of its data folder. */
    private static final String FLATPAK = "flatpak";

    private static String home() {
        return System.getProperty("user.home");
    }
    /** Flatpak's system installation, unless FLATPAK_SYSTEM_DIR says otherwise (as for flatpak itself). */
    private static final String DEFAULT_FLATPAK_SYSTEM_DIR = "/var/lib/flatpak";

    /**
     * An executable by one of the given names, searched in the PATH and in ~/.local/bin (where
     * user-installed commands live, but which a desktop session's PATH does not always include).
     */
    static Path findExecutable(String... names) {
        List<Path> dirs = new ArrayList<>();
        for (String d : System.getenv().getOrDefault("PATH", "").split(File.pathSeparator)) {
            if (!d.isBlank()) {
                dirs.add(Path.of(d));
            }
        }
        dirs.add(Path.of(home(), ".local", "bin"));
        for (Path d : dirs) {
            for (String n : names) {
                Path p = d.resolve(n);
                if (Files.isRegularFile(p) && Files.isExecutable(p)) {
                    return p;
                }
            }
        }
        return null;
    }

    /** Whether a Flatpak app is installed system-wide or for this user. */
    static boolean flatpakInstalled(String appId) {
        Path system = Path.of(System.getenv().getOrDefault("FLATPAK_SYSTEM_DIR", DEFAULT_FLATPAK_SYSTEM_DIR));
        String xdgData = System.getenv("XDG_DATA_HOME");
        Path data = xdgData != null && !xdgData.isBlank() ? Path.of(xdgData)
                : Path.of(home(), ".local", "share");
        return Files.isDirectory(system.resolve("app").resolve(appId))
                || Files.isDirectory(data.resolve(FLATPAK).resolve("app").resolve(appId));
    }

    /**
     * Opens a mesh in the FreeCAD GUI so that it is actually in front: FreeCAD is handed a small macro
     * (in ~/.cache/scandium, readable by the Flatpak) that imports the mesh into a document named after
     * the file, brings that document's 3D view to the front and fits it. Opening the STL directly
     * works too, but a freshly started FreeCAD 1.1 then puts its Start page on top.
     */
    public static void openInGui(Path mesh) throws IOException {
        List<String> gui = findFreeCadGui();
        if (gui == null) {
            throw new IOException("FreeCAD was not found.");
        }
        Path dir = Path.of(home(), ".cache", "scandium");
        Files.createDirectories(dir);
        Path macro = dir.resolve("open-in-freecad.FCMacro");
        String stem = mesh.getFileName().toString().replaceFirst("\\.[^.]*$", "");
        Files.writeString(macro, String.format(Locale.ROOT, """
                import FreeCAD, FreeCADGui, Mesh
                from PySide import QtCore, QtGui
                _path = %s
                _doc = FreeCAD.newDocument("Scan")
                _doc.Label = %s
                Mesh.insert(_path, _doc.Name)
                _doc.recompute()
                def _show(doc=_doc):
                    try:
                        mw = FreeCADGui.getMainWindow()
                        mdi = mw.findChild(QtGui.QMdiArea)
                        if mdi is not None:
                            for w in mdi.subWindowList():
                                if w.windowTitle().split(" : ")[0].rstrip("[*]") == doc.Label:
                                    mdi.setActiveSubWindow(w)
                        FreeCAD.setActiveDocument(doc.Name)
                        view = FreeCADGui.getDocument(doc.Name).ActiveView
                        view.viewIsometric()
                        view.fitAll()
                        mw.raise_()
                        mw.activateWindow()
                    except Exception as e:
                        FreeCAD.Console.PrintWarning("scandium: %%s\\n" %% e)
                # now, and again once a freshly started FreeCAD has opened its Start page
                QtCore.QTimer.singleShot(0, _show)
                QtCore.QTimer.singleShot(2500, _show)
                """, py(mesh.toAbsolutePath()), "'" + stem.replace("'", "") + "'"));
        var cmd = new ArrayList<String>(gui);
        cmd.add(macro.toString());
        new ProcessBuilder(cmd).redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.DISCARD).start();
    }

    /** FreeCAD GUI command: the one set in Settings, else the detected one; null if none. */
    public static List<String> findFreeCadGui() {
        String configured = AppSettings.get().freecadGuiCommand();
        return configured.isBlank() ? detectFreeCadGui() : ExternalTools.split(configured);
    }

    /**
     * Detected FreeCAD GUI command, or null. Uses --single-instance so the file opens in an already
     * running FreeCAD (as the desktop launcher does) instead of a second window.
     */
    public static List<String> detectFreeCadGui() {
        Path exe = findExecutable("freecad", "FreeCAD");
        if (exe != null) {
            return List.of(exe.toString(), "--single-instance");
        }
        if (findExecutable(FLATPAK) != null && flatpakInstalled(FREECAD_FLATPAK)) {
            return List.of(FLATPAK, "run", FREECAD_FLATPAK, "--single-instance");
        }
        return null;
    }

    /**
     * @param cloud       table-frame cloud with normals (base cap already added)
     * @param baseZ       table-frame height of the flat base; everything below is trimmed
     * @param octreeDepth Poisson depth (8 = coarse/fast, 9 = default, 10 = fine/slow)
     */
    public static Result mesh(PointCloud cloud, double baseZ, int octreeDepth, Path stl,
                              Consumer<String> progress, BooleanSupplier cancelled) throws IOException, InterruptedException {
        List<String> cmd = findFreeCadCmd();
        if (cmd == null) {
            throw new IOException("FreeCAD was not found (looked for freecadcmd/FreeCADCmd and the Flatpak).");
        }
        Path work = Files.createTempDirectory(stl.toAbsolutePath().getParent(), ".mesh-");
        try {
            Path ply = work.resolve("in.ply");
            progress.accept("Writing points for FreeCAD");
            cloud.writePly(ply);
            Path script = work.resolve("mesh.py");
            Files.writeString(script, script(ply, stl.toAbsolutePath(), baseZ, octreeDepth));
            var full = new ArrayList<String>(cmd);
            full.add(script.toString());
            progress.accept("FreeCAD: Poisson surface reconstruction (depth " + octreeDepth + ")");
            var p = new ProcessBuilder(full).redirectErrorStream(true).start();
            var log = new StringBuilder();
            var reader = new Thread(() -> {
                try (var r = new BufferedReader(new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8))) {
                    String line;
                    while ((line = r.readLine()) != null) {
                        synchronized (log) {
                            log.append(line).append('\n');
                        }
                        if (line.startsWith("STEP ")) {
                            progress.accept("FreeCAD: " + line.substring(5));
                        }
                    }
                } catch (IOException _) {
                    // process ended
                }
            }, "freecad-output");
            reader.setDaemon(true);
            reader.start();
            while (p.isAlive()) {
                if (cancelled.getAsBoolean()) {
                    p.destroyForcibly();
                    throw new InterruptedException("cancelled");
                }
                Thread.sleep(200);
            }
            reader.join(2000);
            String out;
            synchronized (log) {
                out = log.toString();
            }
            // FreeCAD's "saving…" progress has no trailing newline, so RESULT may sit mid-line
            java.util.regex.Matcher rm = java.util.regex.Pattern.compile("RESULT (\\d+) (True|False) (\\d+)").matcher(out);
            if (!rm.find() || !Files.exists(stl)) {
                throw new IOException("FreeCAD did not produce a mesh. Output:\n" + tail(out, 25));
            }
            return new Result(stl, Integer.parseInt(rm.group(1)), Boolean.parseBoolean(rm.group(2)),
                    Integer.parseInt(rm.group(3)), out);
        } finally {
            try (var files = Files.walk(work)) { // includes Python's __pycache__
                for (Path q : files.sorted(java.util.Comparator.reverseOrder()).toList()) {
                    Files.deleteIfExists(q);
                }
            }
        }
    }

    private static String tail(String s, int lines) {
        List<String> l = s.lines().toList();
        return String.join("\n", l.subList(Math.max(0, l.size() - lines), l.size()));
    }

    private static String py(Path p) {
        return "r'" + p.toString().replace("'", "\\'") + "'";
    }

    private static String script(Path in, Path out, double baseZ, int depth) {
        return String.format(Locale.ROOT, """
                import FreeCAD, Points, Mesh
                import ReverseEngineering as RE
                doc = FreeCAD.newDocument("scan")
                print("STEP loading points", flush=True)
                Points.insert(%s, "scan")
                pts = doc.Objects[0]
                print("STEP Poisson reconstruction of %%d points" %% pts.Points.CountPoints, flush=True)
                m = RE.poissonReconstruction(pts.Points, Normals=pts.Normal, OctreeDepth=%d)
                print("STEP trimming below the table and cleaning", flush=True)
                # trimByPlane removes the side the normal points to: cut away everything below the base
                m.trimByPlane(FreeCAD.Vector(0, 0, %.4f), FreeCAD.Vector(0, 0, -1))
                if m.CountFacets:
                    m.removeComponents(max(100, m.CountFacets // 100))
                    m.fillupHoles(1000)
                    # hole filling can leave degenerate slivers and stray triangles: clean up again so
                    # every remaining part is a closed, manifold solid (slicers reject anything else)
                    for name, args in (("fixDegenerations", (0.0,)), ("removeDuplicatedFacets", ()),
                                       ("removeDuplicatedPoints", ()), ("removeNonManifolds", ()),
                                       ("fixIndices", ())):
                        if hasattr(m, name):
                            getattr(m, name)(*args)
                    m.removeComponents(max(100, m.CountFacets // 500))
                    m.harmonizeNormals()
                print("STEP writing STL", flush=True)
                m.write(%s)
                print("RESULT %%d %%s %%d" %% (m.CountFacets, m.isSolid(), m.countComponents()), flush=True)
                """, py(in), depth, baseZ - 0.05, py(out));
    }
}
