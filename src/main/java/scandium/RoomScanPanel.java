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

import java.awt.Component;
import java.awt.Dimension;
import java.awt.FlowLayout;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.Insets;
import java.awt.image.BufferedImage;
import java.io.IOException;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.Locale;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.prefs.Preferences;

import javax.swing.JButton;
import javax.swing.JCheckBox;
import javax.swing.JFileChooser;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JProgressBar;
import javax.swing.JSpinner;
import javax.swing.JToggleButton;
import javax.swing.SpinnerNumberModel;
import javax.swing.SwingUtilities;
import javax.swing.Timer;

import scandium.kinect.Freenect;
import scandium.room.RoomBuilder;
import scandium.room.RoomRecording;

/**
 * Room scan mode: sweep a Kinect (Xbox 360, model 1414) across a room, then build a coloured 3D
 * model of it. Independent of the Revopoint scanner; both can be connected at the same time.
 */
public final class RoomScanPanel extends JPanel {

    /** What the panel needs from the main window. */
    public record Host(JFrame frame, scandium.view.ModelViewer cloudView, Consumer<String> status,
                       ImagePanel preview, Runnable showPreview, Supplier<Path> outputDir,
                       Consumer<Path> showModelFile) {
    }

    private static final Preferences PREFS = Preferences.userNodeForPackage(RoomScanPanel.class).node("room");
    private static final int COUNTDOWN_S = 3;

    private final transient Host host;
    private final WrapText deviceInfo = new WrapText("");
    private String shownInfo = "";
    private final JToggleButton live = new JToggleButton("Start Kinect");
    private final JSpinner tilt = new JSpinner(new SpinnerNumberModel(0, -27, 27, 1));
    private final JToggleButton recordButton = new JToggleButton("Record sweep");
    private final JCheckBox timed = new JCheckBox("Stop after", PREFS.getBoolean("timed", true));
    private final JSpinner duration = new JSpinner(new SpinnerNumberModel(PREFS.getInt("durationSeconds", 45), 5, 600, 5));
    private final JCheckBox autoSave = new JCheckBox("Save recording", PREFS.getBoolean("autoSave", true));
    private final JCheckBox autoBuild = new JCheckBox("Build room model", PREFS.getBoolean("autoBuild", true));
    private final JProgressBar recBar = new JProgressBar(0, 1000);
    private final JSpinner voxel = new JSpinner(new SpinnerNumberModel(PREFS.getDouble("voxelMm", 10.0), 4.0, 40.0, 1.0));
    private final JButton build = new JButton("Build room model");
    private final JButton cancel = new JButton("Cancel");
    private final JProgressBar progress = new JProgressBar(0, 1000);
    private final WrapText result = new WrapText("");
    private final JButton export = new JButton("Export room model (PLY)…");
    private final JButton meshButton = new JButton("Generate mesh…");
    private final JButton openFreeCad = new JButton("Open in FreeCAD");
    /** The external tools set up in File → Settings (same slots as in the 360° scan tab). */
    private final JButton[] openTools = new JButton[AppSettings.TOOLS];
    /** Last built model (keeps the volume, so a mesh can be made from it). */
    private transient RoomBuilder.Result built;
    private transient Path lastMesh;
    private final JButton saveRec = new JButton("Save recording…");
    private final JButton loadRec = new JButton("Load recording…");

    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile Thread captureThread;
    private volatile boolean capturing;
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile Freenect kinect;
    private volatile int wantedTilt = Integer.MIN_VALUE;
    /** Recording state, read by the capture thread. */
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile RoomRecording recording;
    private volatile long recordStartNanos;
    private volatile boolean countingDown;
    private transient RoomRecording last;
    private transient PointCloud model;
    private volatile boolean busy;
    private volatile boolean cancelled;
    private final Timer recordTimer = new Timer(200, _ -> recordTick());

    public RoomScanPanel(Host host) {
        super(new GridBagLayout());
        this.host = host;

        live.setToolTipText("Start or stop the Kinect: shows its colour and depth images in the Kinect tab");
        live.addActionListener(_ -> {
            if (live.isSelected()) {
                startCapture();
            } else {
                stopCapture();
            }
        });
        tilt.setToolTipText("Tilt the Kinect's head with its motor (degrees, relative to level)");
        tilt.addChangeListener(_ -> wantedTilt = (Integer) tilt.getValue());
        recordButton.setToolTipText("Record a sweep. The Kinect's light turns yellow for " + COUNTDOWN_S
                + " s (hold still), then green while recording");
        recordButton.addActionListener(_ -> {
            if (recordButton.isSelected()) {
                startRecording();
            } else {
                stopRecording();
            }
        });
        timed.setToolTipText("Stop recording automatically after the given time");
        duration.setToolTipText("Recording time in seconds");
        timed.addActionListener(_ -> PREFS.putBoolean("timed", timed.isSelected()));
        duration.addChangeListener(_ -> PREFS.putInt("durationSeconds", (Integer) duration.getValue()));
        autoSave.setToolTipText("Save the recording as room-<date-time> in the output folder");
        autoBuild.setToolTipText("Build the room model as soon as recording stops");
        autoSave.addActionListener(_ -> PREFS.putBoolean("autoSave", autoSave.isSelected()));
        autoBuild.addActionListener(_ -> PREFS.putBoolean("autoBuild", autoBuild.isSelected()));
        recBar.setStringPainted(true);
        recBar.setVisible(false);
        voxel.setToolTipText("Size of the model's grid cells: smaller keeps more detail but also more noise "
                + "and takes more memory; 10 mm suits the Kinect at room distances");
        voxel.addChangeListener(_ -> PREFS.putDouble("voxelMm", ((Number) voxel.getValue()).doubleValue()));
        build.setToolTipText("Track the Kinect's movement through the recording and fuse all frames into one model");
        build.addActionListener(_ -> buildAsync());
        cancel.setToolTipText("Stop building");
        cancel.addActionListener(_ -> cancelled = true);
        cancel.setEnabled(false);
        progress.setStringPainted(true);
        progress.setString("");
        export.setToolTipText("Save the room model as a coloured point cloud with normals (PLY, millimetres, Z up)");
        meshButton.setToolTipText("Turn the room model into a coloured triangle mesh and save it: PLY keeps the "
                + "colours (Blender, FreeCAD, f3d), STL has the shape only. The mesh is open where the scan ends.");
        meshButton.addActionListener(_ -> generateMesh());
        openFreeCad.setToolTipText("Open the last generated mesh in FreeCAD");
        openFreeCad.addActionListener(_ -> openInFreeCad());
        export.addActionListener(_ -> exportModel());
        saveRec.setToolTipText("Save the recorded frames, to build again later (about 45 MB per second)");
        saveRec.addActionListener(_ -> saveRecording());
        loadRec.setToolTipText("Open a saved room recording");
        loadRec.addActionListener(_ -> loadRecording());

        addRow(note("<b>A coloured 3D model of a room</b> with a Kinect for Xbox 360: start the Kinect, "
                + "record while slowly sweeping it across the room, then build. Plenty of light and slow, "
                + "steady movement matter most; the tracking follows the texture in the colour image."));
        addRow(deviceInfo);
        JPanel liveRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        liveRow.add(live);
        liveRow.add(new JLabel("Tilt"));
        ((JSpinner.DefaultEditor) tilt.getEditor()).getTextField().setColumns(3);
        liveRow.add(tilt);
        liveRow.add(new JLabel("°"));
        addRow(liveRow);
        addRow(recordButton);
        JPanel timedRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        timedRow.add(timed);
        ((JSpinner.DefaultEditor) duration.getEditor()).getTextField().setColumns(4);
        timedRow.add(duration);
        timedRow.add(new JLabel("s"));
        addRow(timedRow);
        addRow(new JLabel("After recording, automatically:"));
        JPanel autoRow = new JPanel(new java.awt.GridLayout(1, 2, 4, 0));
        autoRow.add(autoSave);
        autoRow.add(autoBuild);
        addRow(autoRow);
        addRow(recBar);
        JPanel recRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        recRow.add(saveRec);
        recRow.add(loadRec);
        addRow(recRow);
        JPanel voxRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        voxRow.add(new JLabel("Detail (grid cell)"));
        ((JSpinner.DefaultEditor) voxel.getEditor()).getTextField().setColumns(3);
        voxRow.add(voxel);
        voxRow.add(new JLabel("mm"));
        voxRow.setToolTipText(voxel.getToolTipText());
        addRow(voxRow);
        addRow(build);
        JPanel buildRow = new JPanel(new java.awt.BorderLayout(4, 0));
        buildRow.add(progress, java.awt.BorderLayout.CENTER);
        buildRow.add(cancel, java.awt.BorderLayout.EAST);
        addRow(buildRow);
        addRow(result);
        addRow(export);
        JPanel meshRow = new JPanel(new WrapLayout(FlowLayout.LEFT, 4, 2));
        meshRow.add(meshButton);
        meshRow.add(openFreeCad);
        for (int i = 0; i < openTools.length; i++) {
            final int slot = i;
            openTools[i] = new JButton();
            openTools[i].addActionListener(_ -> openWithTool(slot));
            meshRow.add(openTools[i]);
        }
        AppSettings.get().addListener(() -> SwingUtilities.invokeLater(this::updateButtons));
        addRow(meshRow);
        addRow(note("Needs libfreenect (Fedora package libfreenect) and access to the Kinect's USB devices "
                + "(see the user manual). The Revopoint scanner is not used in this mode."));
        new Timer(2000, _ -> updateDeviceInfo()).start();
        updateDeviceInfo();
        updateButtons();
        setAlignmentX(Component.LEFT_ALIGNMENT);
    }

    private void addRow(Component c) {
        GridBagConstraints g = new GridBagConstraints();
        g.gridx = 0;
        g.weightx = 1;
        g.fill = GridBagConstraints.HORIZONTAL;
        g.anchor = GridBagConstraints.WEST;
        g.insets = new Insets(2, 0, 2, 0);
        super.add(c, g);
    }

    @Override
    public Dimension getMaximumSize() {
        return new Dimension(Integer.MAX_VALUE, getPreferredSize().height);
    }

    private static WrapText note(String text) {
        return new WrapText(text.replace("<b>", "**").replace("</b>", "**"));
    }

    private void updateDeviceInfo() {
        String text;
        if (!Freenect.libraryAvailable()) {
            text = "libfreenect is not installed: `sudo dnf install libfreenect`.";
        } else if (capturing) {
            text = "**Kinect running.** Its colour and depth images are in the Kinect tab on the left.";
        } else if (Freenect.connected()) {
            scandium.room.KinectCalibration c = scandium.room.KinectCalibration.load(Freenect.serial());
            text = "Kinect connected" + (c.calibrated() ? ", calibrated (lens distortion is corrected)."
                    : ", not calibrated: typical camera values are used.");
        } else {
            text = "No Kinect found. Connect it with its power adapter (the camera needs the adapter's 12 V).";
        }
        if (!text.equals(shownInfo)) {
            shownInfo = text;
            deviceInfo.setMarkup(text);
        }
        live.setEnabled(capturing || (Freenect.libraryAvailable() && Freenect.connected()));
    }

    private void updateButtons() {
        boolean rec = recording != null;
        recordButton.setEnabled(capturing && !busy);
        build.setEnabled(last != null && last.size() > 1 && !busy && !rec);
        saveRec.setEnabled(last != null && last.size() > 0 && !busy && !rec);
        loadRec.setEnabled(!busy && !rec);
        export.setEnabled(model != null && !busy);
        meshButton.setEnabled(built != null && !busy);
        boolean hasMesh = lastMesh != null && java.nio.file.Files.exists(lastMesh);
        openFreeCad.setEnabled(hasMesh && !busy && FreeCadMesher.findFreeCadGui() != null);
        openFreeCad.setToolTipText(FreeCadMesher.findFreeCadGui() == null ? "FreeCAD was not found"
                : hasMesh ? "Open " + lastMesh.getFileName() + " in FreeCAD" : "Generate a mesh first");
        AppSettings st = AppSettings.get();
        String what = hasMesh ? lastMesh.getFileName().toString() : "the mesh (generate one first)";
        for (int i = 0; i < openTools.length; i++) {
            if (openTools[i] == null) {
                continue;
            }
            String command = st.toolCommand(i);
            String label = st.toolLabel(i).trim();
            String prog = ExternalTools.programName(command);
            openTools[i].setVisible(!command.isBlank());
            openTools[i].setEnabled(hasMesh && !busy);
            openTools[i].setText(!label.isEmpty() ? label : prog.isEmpty() ? "Tool " + (i + 1) : prog);
            openTools[i].setToolTipText("Open " + what + " with: " + command + "  (set up in File → Settings)");
        }
        cancel.setEnabled(busy);
        voxel.setEnabled(!busy);
    }

    // ---------------------------------------------------------------- capture

    private void startCapture() {
        capturing = true;
        host.showPreview().run();
        host.preview().setPlaceholder("Starting the Kinect…");
        captureThread = Thread.ofPlatform().name("kinect").daemon().start(this::captureLoop);
        updateDeviceInfo();
        updateButtons();
    }

    private void stopCapture() {
        if (recording != null) {
            stopRecording();
        }
        capturing = false;
        Thread t = captureThread;
        if (t != null) {
            try {
                t.join(2000);
            } catch (InterruptedException _) {
                Thread.currentThread().interrupt();
            }
        }
        live.setSelected(false);
        updateDeviceInfo();
        updateButtons();
    }

    private void captureLoop() {
        try (Freenect k = Freenect.open()) {
            kinect = k;
            k.led(Freenect.LED_GREEN);
            int shownTilt = Integer.MIN_VALUE;
            long lastPreview = 0;
            while (capturing) {
                int want = wantedTilt;
                if (want != shownTilt && want != Integer.MIN_VALUE) {
                    k.tilt(want);
                    shownTilt = want;
                }
                Freenect.Frame f = k.grab();
                RoomRecording rec = recording;
                if (rec != null && !countingDown) {
                    if (MemoryGuard.get().level() != MemoryGuard.Level.OK) {
                        SwingUtilities.invokeLater(() -> {
                            stopRecording();
                            host.status().accept("Recording stopped: memory is getting low.");
                        });
                    } else {
                        rec.add(f.depthMm(), f.rgb(), (f.nanos() - recordStartNanos) / 1e9, f.accel());
                    }
                }
                if (f.nanos() - lastPreview > 66_000_000L) { // ~15 previews per second are plenty
                    lastPreview = f.nanos();
                    BufferedImage img = previewImage(f);
                    SwingUtilities.invokeLater(() -> host.preview().setImage(img));
                }
            }
            k.led(Freenect.LED_OFF);
        } catch (RuntimeException | LinkageError e) {
            SwingUtilities.invokeLater(() -> {
                host.status().accept("Kinect: " + e.getMessage());
                host.preview().setImage(null);
                host.preview().setPlaceholder("Kinect not available: " + e.getMessage());
            });
        } finally {
            kinect = null;
            capturing = false;
            SwingUtilities.invokeLater(() -> {
                live.setSelected(false);
                updateDeviceInfo();
                updateButtons();
            });
        }
    }

    /** Colour image and depth (near = warm, far = cool, black = unknown) side by side. */
    private static BufferedImage previewImage(Freenect.Frame f) {
        int w = Freenect.W;
        int h = Freenect.H;
        BufferedImage img = new BufferedImage(2 * w, h, BufferedImage.TYPE_INT_RGB);
        int[] row = new int[2 * w];
        byte[] c = f.rgb();
        short[] d = f.depthMm();
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                int i = y * w + x;
                row[x] = ((c[3 * i] & 0xff) << 16) | ((c[3 * i + 1] & 0xff) << 8) | (c[3 * i + 2] & 0xff);
                int mm = d[i] & 0xffff;
                row[w + x] = mm == 0 ? 0 : java.awt.Color.HSBtoRGB(
                        (float) Math.clamp((mm - 500) / 4000.0, 0.0, 0.75), 0.9f, 1f);
            }
            img.setRGB(0, y, 2 * w, 1, row, 0, 2 * w);
        }
        return img;
    }

    // ---------------------------------------------------------------- recording

    private void startRecording() {
        if (!capturing) {
            recordButton.setSelected(false);
            return;
        }
        RoomRecording rec = new RoomRecording(Freenect.W, Freenect.H,
                scandium.room.KinectCalibration.load(Freenect.serial()));
        countingDown = true;
        recording = rec;
        recordStartNanos = System.nanoTime() + COUNTDOWN_S * 1_000_000_000L;
        Freenect k = kinect;
        if (k != null) {
            k.led(Freenect.LED_YELLOW);
        }
        recordButton.setText("Stop recording");
        recBar.setVisible(true);
        recordTimer.start();
        updateButtons();
    }

    private void recordTick() {
        RoomRecording rec = recording;
        if (rec == null) {
            recordTimer.stop();
            return;
        }
        double secs = (System.nanoTime() - recordStartNanos) / 1e9;
        if (countingDown) {
            if (secs >= 0) {
                countingDown = false;
                Freenect k = kinect;
                if (k != null) {
                    k.led(Freenect.LED_GREEN);
                }
            }
            recBar.setValue(0);
            recBar.setString(String.format(Locale.ROOT, "Hold still… recording starts in %.0f s", Math.ceil(-secs)));
            return;
        }
        int total = (Integer) duration.getValue();
        if (timed.isSelected() && secs >= total) {
            stopRecording();
            return;
        }
        recBar.setValue(timed.isSelected() ? (int) Math.min(1000, 1000 * secs / total) : 0);
        recBar.setString(timed.isSelected() ? String.format(Locale.ROOT, "%.0f s of %d s", Math.floor(secs), total)
                : String.format(Locale.ROOT, "%.0f s", Math.floor(secs)));
        host.status().accept(String.format(Locale.ROOT, "Recording room sweep: %d frames, %d MB", rec.size(),
                rec.bytes() >> 20));
    }

    private void stopRecording() {
        RoomRecording rec = recording;
        recording = null;
        countingDown = false;
        recordTimer.stop();
        recordButton.setSelected(false);
        recordButton.setText("Record sweep");
        recBar.setVisible(false);
        Freenect k = kinect;
        if (k != null) {
            k.led(Freenect.LED_GREEN);
        }
        if (rec == null || rec.size() < 2) {
            host.status().accept("Recording stopped before any frames were taken.");
            updateButtons();
            return;
        }
        last = rec;
        model = null;
        built = null;
        host.status().accept(String.format(Locale.ROOT, "Recorded %d frames in %.0f s.", rec.size(), rec.duration()));
        updateButtons();
        if (autoSave.isSelected() || autoBuild.isSelected()) {
            String stamp = stamp();
            boolean save = autoSave.isSelected();
            boolean buildIt = autoBuild.isSelected();
            runBusy(() -> {
                if (save) {
                    Path dir = host.outputDir().get().resolve("room-" + stamp);
                    status("Saving the recording to " + dir + "…");
                    rec.save(dir);
                    status("Recording saved to " + dir);
                }
                if (buildIt) {
                    buildNow(rec);
                }
            });
        }
    }

    // ---------------------------------------------------------------- building

    private interface Work {
        void run() throws Exception;
    }

    private void runBusy(Work w) {
        busy = true;
        cancelled = false;
        updateButtons();
        Thread.ofPlatform().name("room-build").start(() -> {
            try {
                w.run();
            } catch (RoomBuilder.CancelledException _) {
                status("Building cancelled.");
            } catch (OutOfMemoryError e) {
                MemoryGuard.get().outOfMemory(e, "building the room model");
            } catch (Exception e) {
                SwingUtilities.invokeLater(() -> JOptionPane.showMessageDialog(host.frame(), e.toString(), "Error",
                        JOptionPane.ERROR_MESSAGE));
            } finally {
                SwingUtilities.invokeLater(() -> {
                    busy = false;
                    progress.setValue(0);
                    progress.setString("");
                    updateButtons();
                });
            }
        });
    }

    private void buildAsync() {
        RoomRecording rec = last;
        if (rec != null) {
            runBusy(() -> buildNow(rec));
        }
    }

    private void buildNow(RoomRecording rec) {
        double vox = ((Number) voxel.getValue()).doubleValue();
        RoomBuilder.Params p = new RoomBuilder.Params(vox, 450, 4000, 3);
        RoomBuilder.Result r = RoomBuilder.build(rec, p, (stage, frac) -> SwingUtilities.invokeLater(() -> {
            progress.setValue((int) (frac * 1000));
            progress.setString(stage);
        }), () -> cancelled);
        String text = String.format(Locale.ROOT,
                "**%,d points** from %d frames in %.1f s. The Kinect moved %.1f m in total "
                        + "and turned %.0f° from where it started%s.",
                r.cloud().count, r.frames(), r.seconds(), r.pathMm() / 1000,
                Math.toDegrees(scandium.recon.Mat4.angle(r.finalPose())),
                r.notTracked() == 0 ? "; every frame was tracked"
                        : String.format(Locale.ROOT, "; %d frames could not be tracked (blur or too little texture) "
                        + "and were bridged", r.notTracked()))
                + (r.loopsClosed() > 0 ? String.format(Locale.ROOT, " %d places were recognised as seen before; "
                        + "matching them corrected the path by up to %.1f° and %.0f mm.", r.loopsClosed(),
                        r.correctionDeg(), r.correctionMm()) : "");
        SwingUtilities.invokeLater(() -> {
            model = r.cloud();
            built = r;
            result.setMarkup(text);
            host.cloudView().setCloud(r.cloud(), scandium.view.ModelViewer.Up.Z, "Room model");
            host.status().accept("Room model built.");
            updateButtons();
        });
    }

    // ---------------------------------------------------------------- files

    private void exportModel() {
        PointCloud m = model;
        if (m == null) {
            return;
        }
        JFileChooser fc = new JFileChooser(host.outputDir().get().toFile());
        fc.setSelectedFile(host.outputDir().get().resolve("room-model-" + stamp() + ".ply").toFile());
        if (fc.showSaveDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path out = fc.getSelectedFile().toPath();
        try {
            m.writePly(out);
            host.status().accept("Room model saved to " + out);
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Saving failed:\n" + e, "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    private void generateMesh() {
        RoomBuilder.Result r = built;
        if (r == null) {
            return;
        }
        Path dir = host.outputDir().get();
        JFileChooser fc = new JFileChooser(dir.toFile());
        fc.setDialogTitle("Save the room mesh (.ply with colours, or .stl)");
        fc.setSelectedFile(dir.resolve("room-mesh-" + stamp() + ".ply").toFile());
        if (fc.showSaveDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path chosen = fc.getSelectedFile().toPath();
        String name = chosen.getFileName().toString().toLowerCase(Locale.ROOT);
        Path out = name.endsWith(".ply") || name.endsWith(".stl") ? chosen
                : chosen.resolveSibling(chosen.getFileName() + ".ply");
        runBusy(() -> {
            status("Generating the mesh…");
            PointCloud m = r.mesh();
            java.nio.file.Files.createDirectories(out.toAbsolutePath().getParent());
            if (out.getFileName().toString().toLowerCase(Locale.ROOT).endsWith(".stl")) {
                m.writeStl(out);
            } else {
                m.writePly(out);
            }
            int tris = m.triangles.length / 3;
            SwingUtilities.invokeLater(() -> {
                lastMesh = out;
                host.cloudView().setModel(new scandium.view.TriMesh(m.xyz, m.normals, m.rgb, m.triangles),
                        scandium.view.ModelViewer.Up.Z, "Room mesh", false);
                host.status().accept(String.format(Locale.ROOT, "Mesh with %,d triangles saved to %s", tris, out));
                updateButtons();
            });
        });
    }

    /** Runs the external tool of the given slot on the last generated mesh. */
    private void openWithTool(int slot) {
        java.util.List<String> cmd = ExternalTools.commandFor(AppSettings.get().toolCommand(slot), lastMesh);
        try {
            new ProcessBuilder(cmd).redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.DISCARD).start();
            host.status().accept("Opening " + lastMesh.getFileName() + " with " + openTools[slot].getText() + "…");
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Could not run \"" + String.join(" ", cmd) + "\":\n"
                    + e.getMessage(), "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    private void openInFreeCad() {
        try {
            FreeCadMesher.openInGui(lastMesh);
            host.status().accept("Opening " + lastMesh.getFileName() + " in FreeCAD…");
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Could not start FreeCAD:\n" + e.getMessage());
        }
    }

    private void saveRecording() {
        RoomRecording rec = last;
        if (rec == null) {
            return;
        }
        Path dir = host.outputDir().get().resolve("room-" + stamp());
        runBusy(() -> {
            status("Saving the recording to " + dir + "…");
            rec.save(dir);
            status("Recording saved to " + dir);
        });
    }

    private void loadRecording() {
        JFileChooser fc = new JFileChooser(host.outputDir().get().toFile());
        fc.setFileSelectionMode(JFileChooser.DIRECTORIES_ONLY);
        fc.setDialogTitle("Open a saved room recording folder");
        if (fc.showOpenDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path dir = fc.getSelectedFile().toPath();
        if (!RoomRecording.isRecording(dir)) {
            JOptionPane.showMessageDialog(host.frame(), "That folder does not contain a room recording.");
            return;
        }
        runBusy(() -> {
            status("Loading " + dir + "…");
            RoomRecording rec = RoomRecording.load(dir);
            if (!rec.camera().calibrated()) {
                // recorded before this Kinect was calibrated: use its calibration now
                scandium.room.KinectCalibration c = scandium.room.KinectCalibration.load(Freenect.serial());
                if (c.calibrated()) {
                    rec.setCamera(c);
                }
            }
            SwingUtilities.invokeLater(() -> {
                last = rec;
                model = null;
                built = null;
                result.setMarkup("");
                host.status().accept(String.format(Locale.ROOT, "Loaded a room recording: %d frames, %.0f s.",
                        rec.size(), rec.duration()));
            });
            if (autoBuild.isSelected()) {
                buildNow(rec); // as after recording: model, export and mesh are then available right away
            }
        });
    }

    /**
     * A mesh opened elsewhere (File → Open model) can be opened in FreeCAD and the external tools
     * from here; generating a new mesh still needs a model built from a recording.
     */
    public void meshOpened(Path file) {
        lastMesh = file;
        updateButtons();
    }

    private void status(String s) {
        SwingUtilities.invokeLater(() -> host.status().accept(s));
    }

    private static String stamp() {
        return LocalDateTime.now().format(DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss"));
    }

    /** Stops the Kinect (when the application closes). */
    public void shutdown() {
        capturing = false;
    }
}
