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

import java.nio.file.Path;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.prefs.Preferences;

/**
 * User settings shared by the panels (File → Settings), stored with java.util.prefs. Listeners are told
 * about every change so buttons and labels can follow right away.
 */
public final class AppSettings {

    private static final AppSettings INSTANCE = new AppSettings();
    private static final Preferences PREFS = Preferences.userNodeForPackage(AppSettings.class);

    private final List<Runnable> listeners = new CopyOnWriteArrayList<>();

    /** Hidden constructor */
    private AppSettings() {
    	super();
    }

    public static AppSettings get() {
        return INSTANCE;
    }

    public void addListener(Runnable r) {
        listeners.add(r);
    }

    private void changed() {
        for (Runnable r : listeners) {
            r.run();
        }
    }

    // ---------------------------------------------------------------- files

    public Path outputDir() {
        return Path.of(PREFS.get("outputDir", System.getProperty("user.home") + "/3dscan-captures"));
    }

    public void setOutputDir(String dir) {
        PREFS.put("outputDir", dir);
        changed();
    }

    // ---------------------------------------------------------------- "open with" tools

    /** Number of configurable external programs (viewers, slicers). */
    public static final int TOOLS = 3;

    /**
     * Command of tool slot i; {file} is replaced by the mesh path. Never-set slots get defaults:
     * slot 0 the earlier "external viewer" setting or f3d, slot 1 PrusaSlicer and slot 2 UltiMaker
     * Cura as found in the application menu.
     */
    public String toolCommand(int i) {
        String v = PREFS.get("tool" + i + "Command", null);
        if (v != null) {
            return v;
        }
        return switch (i) {
            case 0 -> PREFS.get("viewerCommand", "f3d {file}");
            case 1 -> detected(1) == null ? "" : detected(1).command();
            case 2 -> detected(2) == null ? "" : detected(2).command();
            default -> "";
        };
    }

    /** Button label of tool slot i; empty = the program's name. */
    public String toolLabel(int i) {
        String v = PREFS.get("tool" + i + "Label", null);
        if (v != null) {
            return v;
        }
        return switch (i) {
            case 0 -> PREFS.get("viewerLabel", "");
            case 1, 2 -> detected(i) == null ? "" : detected(i).name();
            default -> "";
        };
    }

    public void setTool(int i, String command, String label) {
        PREFS.put("tool" + i + "Command", command);
        PREFS.put("tool" + i + "Label", label);
        changed();
    }

    private final ExternalTools.Tool[] detected = new ExternalTools.Tool[TOOLS];
    private final boolean[] detectedDone = new boolean[TOOLS];

    private synchronized ExternalTools.Tool detected(int i) {
        if (!detectedDone[i]) {
            detected[i] = switch (i) {
                case 1 -> ExternalTools.detect("prusa\\s*slicer");
                case 2 -> ExternalTools.detect("cura");
                default -> null;
            };
            detectedDone[i] = true;
        }
        return detected[i];
    }

    // ---------------------------------------------------------------- scanner

    /** Id of the scanner used last (profile to show when several or none are connected). */
    public String lastScanner() {
        return PREFS.get("lastScanner", null);
    }

    public void setLastScanner(String id) {
        PREFS.put("lastScanner", id);
    }

    // ---------------------------------------------------------------- FreeCAD

    /** Command that starts the FreeCAD GUI with a file argument; empty = detect automatically. */
    public String freecadGuiCommand() {
        return PREFS.get("freecadGui", "");
    }

    public void setFreecadGuiCommand(String cmd) {
        PREFS.put("freecadGui", cmd);
        changed();
    }

    /** Command that runs a FreeCAD Python script headless (FreeCADCmd); empty = detect automatically. */
    public String freecadCmdCommand() {
        return PREFS.get("freecadCmd", "");
    }

    public void setFreecadCmdCommand(String cmd) {
        PREFS.put("freecadCmd", cmd);
        changed();
    }
}
