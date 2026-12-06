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

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * External programs that open meshes (viewers, slicers): command-line handling and detection from
 * the desktop's application menu (.desktop files), so the defaults match what the user starts.
 */
public final class ExternalTools {

    /** A detected program: menu name and a command with {file} where the mesh path goes. */
    public record Tool(String name, String command) {
    }

    private ExternalTools() {
    }

    /**
     * Finds the first menu entry whose name matches (case-insensitive regex), preferring the user's
     * own entries, then system and Flatpak ones. Entries that are hidden, helpers (URL handlers,
     * "NoDisplay"), or whose program is missing are skipped. Returns null if none.
     */
    public static Tool detect(String nameRegex) {
        Pattern want = Pattern.compile(nameRegex, Pattern.CASE_INSENSITIVE);
        String home = System.getProperty("user.home");
        for (String dir : new String[]{home + "/.local/share/applications", "/usr/share/applications",
            "/var/lib/flatpak/exports/share/applications", home + "/.local/share/flatpak/exports/share/applications"}) {
            Path d = Path.of(dir);
            if (!Files.isDirectory(d)) {
                continue;
            }
            List<Path> files;
            try (Stream<Path> s = Files.list(d)) {
                files = s.filter(p -> p.toString().endsWith(".desktop")).sorted().toList();
            } catch (IOException _) {
                continue;
            }
            for (Path f : files) {
                Tool t = readEntry(f, want);
                if (t != null) {
                    return t;
                }
            }
        }
        return null;
    }

    private static Tool readEntry(Path file, Pattern want) {
        // keys of the [Desktop Entry] group; the first occurrence of a key counts
        java.util.Map<String, String> entry = new java.util.HashMap<>();
        boolean inMain = false;
        try {
            for (String raw : Files.readAllLines(file)) {
                String line = raw.strip();
                if (line.startsWith("[")) {
                    inMain = line.equals("[Desktop Entry]");
                } else if (inMain) {
                    int eq = line.indexOf('=');
                    if (eq >= 1) { // key=value with a non-empty key
                        entry.putIfAbsent(line.substring(0, eq).strip(), line.substring(eq + 1).strip());
                    }
                }
            }
        } catch (IOException | RuntimeException _) {
            return null;
        }
        String name = entry.get("Name");
        String exec = entry.get("Exec");
        String tryExec = entry.get("TryExec");
        boolean hidden = "true".equals(entry.get("NoDisplay")) || "true".equals(entry.get("Hidden"));
        if (name == null || exec == null || hidden || !want.matcher(name).find()
                || name.toLowerCase(Locale.ROOT).contains("url")) {
            return null;
        }
        if (tryExec != null && !tryExec.isBlank() && !executable(tryExec)) {
            return null;
        }
        return new Tool(name, toCommand(exec));
    }

    private static boolean executable(String program) {
        if (program.contains("/")) {
            return new File(program).canExecute();
        }
        for (String dir : System.getenv().getOrDefault("PATH", "/usr/bin").split(":")) {
            if (new File(dir, program).canExecute()) {
                return true;
            }
        }
        return false;
    }

    /** Desktop Exec line → our command: %f/%F/%u/%U become {file}; other field codes are dropped. */
    static String toCommand(String exec) {
        String c = exec.replaceAll("%[fFuU]", "{file}").replaceAll("%[a-zA-Z]", "").replace("%%", "%").strip();
        if (!c.contains("{file}")) {
            c = c + " {file}";
        }
        return c.replaceAll("\\s+", " ");
    }

    /** Splits a command line on spaces, keeping "quoted parts" together. */
    public static List<String> split(String line) {
        var out = new ArrayList<String>();
        var cur = new StringBuilder();
        boolean quoted = false;
        boolean any = false;
        for (char ch : line.trim().toCharArray()) {
            if (ch == '"') {
                quoted = !quoted;
                any = true;
            } else if (Character.isWhitespace(ch) && !quoted) {
                if (any) {
                    out.add(cur.toString());
                    cur.setLength(0);
                    any = false;
                }
            } else {
                cur.append(ch);
                any = true;
            }
        }
        if (any) {
            out.add(cur.toString());
        }
        return out;
    }

    /**
     * Name of the program a command runs: basename of the executable, skipping "env" and VAR=value
     * prefixes and an .AppImage extension; for "flatpak run … app.id" the last part of the app id.
     */
    public static String programName(String command) {
        List<String> parts = split(command);
        int i = 0;
        while (i < parts.size() && (parts.get(i).equals("env") || parts.get(i).endsWith("/env")
                || parts.get(i).matches("[A-Za-z_][A-Za-z0-9_]*=.*"))) {
            i++;
        }
        if (i >= parts.size()) {
            return "";
        }
        String first = parts.get(i);
        String base = first.substring(first.lastIndexOf('/') + 1);
        if (base.equals("flatpak")) {
            for (int k = i + 1; k < parts.size(); k++) {
                String t = parts.get(k);
                if (t.equals("run") || t.startsWith("-")) {
                    continue;
                }
                return t.substring(t.lastIndexOf('.') + 1);
            }
        }
        return base.replaceFirst("(?i)\\.appimage$", "");
    }

    /** Builds the process command: {file} replaced by the path (appended if absent). */
    public static List<String> commandFor(String command, Path file) {
        List<String> cmd = split(command);
        String f = file.toAbsolutePath().toString();
        if (programName(command).equalsIgnoreCase("f3d")) {
            // the app's models are Z-up (f3d assumes Y-up); PLY files carry the scanned colours, which
            // f3d otherwise maps through a colour scale. User-given options of the same name win.
            String all = String.join(" ", cmd);
            List<String> extra = new java.util.ArrayList<>();
            if (!all.contains("--up")) {
                extra.add("--up=+Z");
            }
            if (f.toLowerCase(java.util.Locale.ROOT).endsWith(".ply") && !all.contains("--coloring-array")) {
                extra.add("--scalar-coloring");
                extra.add("--coloring-array=RGB");
                extra.add("--coloring-component=-2");
            }
            cmd.addAll(1, extra);
        }
        boolean placed = false;
        for (int i = 0; i < cmd.size(); i++) {
            if (cmd.get(i).contains("{file}")) {
                cmd.set(i, cmd.get(i).replace("{file}", f));
                placed = true;
            }
        }
        if (!placed) {
            cmd.add(f);
        }
        return cmd;
    }
}
