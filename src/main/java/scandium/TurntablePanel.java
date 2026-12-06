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
import java.io.BufferedOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JFileChooser;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JOptionPane;
import javax.swing.JPanel;
import javax.swing.JProgressBar;
import javax.swing.JToggleButton;
import javax.swing.SwingUtilities;

import scandium.recon.TurntableReconstructor;

/**
 * "Turntable 360" controls: record a full turn of a motorized dotted turntable, build a merged
 * model, show it in the 3D view and export it. Recordings (unique depth frames + arrival times) can
 * be saved and loaded so a turn can be reprocessed later.
 */
public final class TurntablePanel extends JPanel {

    private static final long serialVersionUID = 1L;

	/** What the panel needs from the main window. */
    public record Host(JFrame frame, scandium.view.ModelViewer cloudView, Consumer<Boolean> setLive3d,
                       Consumer<String> status, DoubleSupplier nearMm, DoubleSupplier farMm,
                       Supplier<CameraModel> camera, Consumer<CameraModel> applyCamera,
                       Supplier<Path> outputDir, BooleanSupplier depthStreaming, Consumer<Path> showModelFile,
                       Supplier<ScannerProfile> profile) {
    }

    private final transient Host host;
    /** Scanner the current frames were recorded with (from the active profile, or a loaded recording). */
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile ScannerProfile recordedWith;

    /**
     * Calibration to build with: the active one if the frames come from the active scanner (it may
     * have been recalibrated since), otherwise the calibration stored with the recording.
     */
    private CameraModel buildCamera() {
        ScannerProfile rec = recordedWith;
        ScannerProfile active = host.profile().get();
        if (rec == null || (active != null && active.id.equals(rec.id))) {
            return host.camera().get();
        }
        host.status().accept("Building with the calibration of " + rec.name + ", the scanner this was recorded with");
        return rec.camera.copy();
    }
    private final JToggleButton recordButton = new JToggleButton("● Record turn");
    private static final java.util.prefs.Preferences PREFS = java.util.prefs.Preferences.userNodeForPackage(TurntablePanel.class);
    private final javax.swing.JCheckBox timed = new javax.swing.JCheckBox("Stop after", PREFS.getBoolean("timed", false));
    private final javax.swing.JSpinner duration = new javax.swing.JSpinner(
            new javax.swing.SpinnerNumberModel(PREFS.getInt("durationSeconds", 120), 5, 3600, 5));
    /** Checks the timed stop and refreshes the countdown while recording. */
    private final javax.swing.Timer recordTimer = new javax.swing.Timer(250, _ -> recordTick());
    private final JLabel recInfo = new JLabel("No recording");
    /** Recording time while recording: fills up towards "Stop after", otherwise just counts seconds. */
    private final JProgressBar recBar = new JProgressBar(0, 1000);
    private final JButton build = new JButton("Build 360° model");
    private final JButton cancel = new JButton("Cancel");
    private final JProgressBar progress = new JProgressBar(0, 1000);
    private final JButton export = new JButton("Export model (PLY)…");
    private final JButton useFocal = new JButton("Use focal length from 360° model");
    private final JButton printable = new JButton("Generate mesh (STL)…");
    private final JButton openFreeCad = new JButton("Open in FreeCAD");
    /** One "open with" button per configured external tool (File → Settings). */
    private final JButton[] openTools = new JButton[AppSettings.TOOLS];
    private final javax.swing.JCheckBox autoSave = new javax.swing.JCheckBox("Save recording", PREFS.getBoolean("autoSave", false));
    private final javax.swing.JCheckBox autoBuild = new javax.swing.JCheckBox("Build 360° model", PREFS.getBoolean("autoBuild", false));
    private final javax.swing.JCheckBox autoExport = new javax.swing.JCheckBox("Export model (PLY)", PREFS.getBoolean("autoExport", false));
    private final javax.swing.JCheckBox autoMesh = new javax.swing.JCheckBox("Generate mesh (STL)", PREFS.getBoolean("autoMesh", false));
    /** The printable mesh made last (what the open buttons open). */
    private transient Path lastMesh;
    private final JButton saveRec = new JButton("Save recording…");
    private final JButton loadRec = new JButton("Load…");
    private final WrapText result = new WrapText("");

    /** Recorded frames: in memory while there is room, spooled to disk when memory runs low. */
    private final transient FrameStore frames = new FrameStore();
    private float[] lastRaw;
    private final List<Double> times = new ArrayList<>();
    private volatile boolean recording;
    private boolean depthAvailable;
    private boolean busy; // building a model or a mesh
    private long startNanos;
    private long lastLabelNanos;
    private final AtomicBoolean cancelFlag = new AtomicBoolean();
    @SuppressWarnings("java:S3077") // replaced as a whole, never changed after publishing: volatile is enough
    private transient volatile TurntableReconstructor.Result model;

    public TurntablePanel(Host host) {
        super(new GridBagLayout());
        this.host = host;
        setBorder(BorderFactory.createEmptyBorder());
        progress.setStringPainted(true);
        progress.setString("");
        progress.setVisible(false);
        cancel.setVisible(false);
        export.setEnabled(false);
        printable.setEnabled(false);
        useFocal.setEnabled(false);
        saveRec.setEnabled(false);
        build.setEnabled(false);

        recordButton.addActionListener(_ -> {
            if (recordButton.isSelected()) {
                startRecording();
            } else {
                stopRecording();
            }
        });
        build.addActionListener(_ -> buildModel());
        recordButton.setToolTipText("Start/stop recording depth frames while the table turns (one or more full turns)");
        build.setToolTipText("Align and merge the recorded frames into a 360° point cloud (shown in the 3D viewer)");
        cancel.setToolTipText("Stop building the model or the mesh");
        export.setToolTipText("Save the 360° point cloud (with normals) as a PLY file, Z up");
        useFocal.setToolTipText("Use the focal length that the last 360° model estimated from the turntable dots. "
                + "Only offered for an uncalibrated camera; with \"Use MINI calibration\" it stays off.");
        saveRec.setToolTipText("Save the recorded frames and their times, to rebuild the model later");
        loadRec.setToolTipText("Load a saved recording (a turn-… folder)");
        recInfo.setToolTipText("The recording held in memory; the status bar shows its frame count and where it is kept");
        recBar.setStringPainted(true);
        recBar.setVisible(false);
        recBar.setToolTipText("Recording time; the status bar shows the frame count");
        cancel.addActionListener(_ -> cancelFlag.set(true));
        export.addActionListener(_ -> exportModel());
        printable.addActionListener(_ -> makePrintable());
        useFocal.addActionListener(_ -> applyFocal());
        saveRec.addActionListener(_ -> saveRecording());
        loadRec.addActionListener(_ -> loadRecording());

        JPanel recRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        recRow.add(saveRec);
        recRow.add(loadRec);
        JPanel buildRow = new JPanel(new java.awt.BorderLayout(4, 0));
        buildRow.add(progress, java.awt.BorderLayout.CENTER);
        buildRow.add(cancel, java.awt.BorderLayout.EAST);

        addRow(note("<b>A complete model all the way round:</b> put the object on the spinning dotted table, "
                + "start the depth stream, then record at least one full turn. Several turns are averaged into "
                + "a smoother, more complete model."));
        addRow(recordButton);
        JPanel timedRow = new JPanel(new FlowLayout(FlowLayout.LEFT, 4, 0));
        timedRow.add(timed);
        ((javax.swing.JSpinner.DefaultEditor) duration.getEditor()).getTextField().setColumns(4);
        timedRow.add(duration);
        timedRow.add(new JLabel("s"));
        timed.setToolTipText("Stop recording automatically after the given time (you can still stop earlier)");
        duration.setToolTipText("Recording time in seconds; one turn of the table takes about a minute");
        ((javax.swing.JSpinner.DefaultEditor) duration.getEditor()).getTextField().setToolTipText(duration.getToolTipText());
        timed.addActionListener(_ -> PREFS.putBoolean("timed", timed.isSelected()));
        duration.addChangeListener(_ -> PREFS.putInt("durationSeconds", (Integer) duration.getValue()));
        addRow(timedRow);
        JLabel autoTitle = new JLabel("After recording, automatically:");
        autoTitle.setToolTipText("Steps run one after the other as soon as recording stops; files go to the output "
                + "folder with matching default names");
        addRow(autoTitle);
        JPanel autoBox = new JPanel(new java.awt.GridLayout(2, 2, 4, 0));
        autoSave.setToolTipText("Save the recorded frames as turn-<date-time> in the output folder");
        autoBuild.setToolTipText("Build the 360° model (needed for exporting and meshing)");
        autoExport.setToolTipText("Save the 360° point cloud as model-<date-time>.ply in the output folder");
        autoMesh.setToolTipText("Generate the printable mesh as mesh-<date-time>.stl in the output folder (uses FreeCAD)");
        for (javax.swing.JCheckBox c : new javax.swing.JCheckBox[]{autoSave, autoBuild, autoExport, autoMesh}) {
            autoBox.add(c);
            c.addActionListener(_ -> autoChanged());
        }
        addRow(autoBox);
        autoChanged();
        addRow(recInfo);
        addRow(recBar);
        addRow(recRow);
        addRow(build);
        addRow(buildRow);
        addRow(result);
        addRow(export);
        addRow(printable);
        JPanel openRow = new JPanel(new WrapLayout(FlowLayout.LEFT, 4, 2));
        openRow.add(openFreeCad);
        for (int i = 0; i < openTools.length; i++) {
            final int slot = i;
            openTools[i] = new JButton();
            openTools[i].addActionListener(_ -> openWithTool(slot));
            openRow.add(openTools[i]);
        }
        addRow(openRow);
        openFreeCad.addActionListener(_ -> openInFreeCad());
        AppSettings.get().addListener(() -> SwingUtilities.invokeLater(() -> {
            updateOpenButtons();
            updateMeshButton();
        }));
        updateOpenButtons();
        updateRecordButton(); // disabled until the scanner delivers depth frames
        updateMeshButton();   // explains what is needed until a model is built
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

    /** Grow with the content (result text appears later), never stretch vertically in the BoxLayout. */
    @Override
    public Dimension getMaximumSize() {
        return new Dimension(Integer.MAX_VALUE, getPreferredSize().height);
    }

    /** Help text that wraps with the panel width; {@code <b>}…{@code </b>} is bold, {@code <br>} a line break. */
    private static WrapText note(String text) {
        return new WrapText(text.replace("<b>", "**").replace("</b>", "**").replace("<br>", "\n"));
    }

    // ------------------------------------------------------------- recording

    /** Timed stop and countdown, on the EDT; runs on the clock, so it also stops if frames stall. */
    private void recordTick() {
        if (!recording) {
            recordTimer.stop();
            return;
        }
        double secs = (System.nanoTime() - startNanos) / 1e9;
        if (timed.isSelected() && secs >= (Integer) duration.getValue()) {
            stopRecording();
            host.status().accept(String.format(Locale.ROOT, "Recording stopped after %d s as set.", (Integer) duration.getValue()));
            return;
        }
        updateRecordingText();
    }

    private void updateRecordingText() {
        if (!recording) {
            return;
        }
        double secs = (System.nanoTime() - startNanos) / 1e9;
        if (timed.isSelected()) {
            int total = (Integer) duration.getValue();
            recBar.setValue((int) Math.min(1000, 1000 * secs / total));
            recBar.setString(String.format(Locale.ROOT, "%.0f s of %d s", Math.floor(secs), total));
        } else {
            recBar.setValue(0);
            recBar.setString(String.format(Locale.ROOT, "%.0f s", Math.floor(secs)));
        }
    }

    /** Called twice a second by the main window: are depth frames arriving right now? */
    public void setDepthAvailable(boolean available) {
        depthAvailable = available;
        updateRecordButton();
    }

    /** Record needs live depth frames; stopping is always possible; nothing while building. */
    private void updateRecordButton() {
        boolean enabled = !busy && (recording || depthAvailable);
        recordButton.setEnabled(enabled);
        recordButton.setToolTipText(recording ? "Stop recording"
                : busy ? "Wait until the model or mesh is finished"
                : depthAvailable ? "Start recording depth frames while the table turns (one or more full turns)"
                : "Start the scanner in Depth mode first (Scanner tab)");
    }

    /** Called for every depth frame (any thread). Keeps frames that differ from the previous one. */
    /**
     * @param nanos when the frame was received from the scanner (System.nanoTime clock); the
     *              turntable angles are computed from these times
     */
    public void offer(DepthFrame f, long nanos) {
        if (!recording) {
            return;
        }
        synchronized (frames) {
            if (lastRaw != null && Arrays.equals(lastRaw, f.raw())) {
                return;
            }
            lastRaw = f.raw();
            if (MemoryGuard.get().level() != MemoryGuard.Level.OK) {
                frames.setSpillMode(true); // memory is getting low: further frames go to disk
            }
            try {
                frames.add(f);
            } catch (IOException e) {
                recording = false;
                SwingUtilities.invokeLater(() -> {
                    stopRecording();
                    JOptionPane.showMessageDialog(host.frame(), "Recording stopped: could not write to the spool file:\n"
                            + e.getMessage(), "Error", JOptionPane.ERROR_MESSAGE);
                });
                return;
            }
            times.add((nanos - startNanos) / 1e9);
        }
        long now = System.nanoTime();
        if (now - lastLabelNanos > 250_000_000L) {
            lastLabelNanos = now;
            SwingUtilities.invokeLater(this::updateRecordingText);
        }
    }

    private void startRecording() {
        if (!host.depthStreaming().getAsBoolean()) {
            recordButton.setSelected(false);
            JOptionPane.showMessageDialog(host.frame(), "Start the scanner in Depth mode first.");
            return;
        }
        synchronized (frames) {
            frames.clear();
            times.clear();
            lastRaw = null;
        }
        model = null;
        recordedWith = host.profile().get();
        startNanos = System.nanoTime();
        recording = true;
        recordTimer.start();
        recordButton.setText("■ Stop recording");
        build.setEnabled(false);
        saveRec.setEnabled(false);
        recInfo.setText("Recording…");
        recInfo.setVisible(false);
        recBar.setValue(0);
        recBar.setString("0 s");
        recBar.setVisible(true);
        revalidate();
    }

    /** Stops recording, keeping what was recorded. Safe from any thread. */
    public void stopRecording() {
        recording = false;
        SwingUtilities.invokeLater(recordTimer::stop);
        SwingUtilities.invokeLater(() -> {
            recordButton.setSelected(false);
            recordButton.setText("● Record turn");
            int n;
            double secs;
            synchronized (frames) {
                n = frames.size();
                secs = times.isEmpty() ? 0 : times.getLast();
            }
            recBar.setVisible(false);
            recInfo.setVisible(true);
            recInfo.setText(n == 0 ? "No recording" : String.format(Locale.ROOT, "Recorded %.0f s", secs));
            revalidate();
            build.setEnabled(n >= 2);
            saveRec.setEnabled(n >= 2);
            if (n >= 2 && (autoSave.isSelected() || autoBuild.isSelected())) {
                runAutomaticSteps();
            }
        });
    }

    // ------------------------------------------------------------- reconstruction

    private void buildModel() {
        beginBusy(false);
        Thread t = new Thread(() -> {
            try {
                var r = buildNow();
                SwingUtilities.invokeLater(() -> showModel(r));
            } catch (TurntableReconstructor.CancelledException _) {
                SwingUtilities.invokeLater(() -> host.status().accept("Model building cancelled."));
            } catch (OutOfMemoryError e) {
                MemoryGuard.get().outOfMemory(e, "building the 360° model");
            } catch (RuntimeException e) {
                SwingUtilities.invokeLater(() -> JOptionPane.showMessageDialog(host.frame(),
                        "Building the model failed:\n" + e, "Error", JOptionPane.ERROR_MESSAGE));
            } finally {
                SwingUtilities.invokeLater(this::endBusy);
            }
        }, "turntable-build");
        t.start();
    }

    /** Builds the 360° model from the recorded frames on the calling (background) thread. */
    private TurntableReconstructor.Result buildNow() {
        List<DepthFrame> fs;
        double[] ts;
        synchronized (frames) {
            fs = frames.asList(); // frames on disk are read when the reconstruction needs them
            ts = times.size() == frames.size() && !times.isEmpty()
                    ? times.stream().mapToDouble(Double::doubleValue).toArray() : null;
        }
        CameraModel cam = buildCamera();
        var params = TurntableReconstructor.Params.defaults(host.nearMm().getAsDouble(), host.farMm().getAsDouble());
        SwingUtilities.invokeLater(() -> progress.setIndeterminate(false));
        var r = TurntableReconstructor.reconstruct(fs, ts, cam, params,
                (stage, frac) -> SwingUtilities.invokeLater(() -> {
                    progress.setValue((int) (frac * 1000));
                    progress.setString(stage);
                }), cancelFlag::get);
        model = r;
        return r;
    }

    /** Shows progress and Cancel, blocks the other actions. EDT only. */
    private void beginBusy(boolean indeterminate) {
        cancelFlag.set(false);
        busy = true;
        build.setEnabled(false);
        printable.setEnabled(false);
        updateRecordButton();
        progress.setValue(0);
        progress.setString("");
        progress.setIndeterminate(indeterminate);
        progress.setVisible(true);
        cancel.setVisible(true);
        revalidate();
    }

    private void endBusy() {
        progress.setIndeterminate(false);
        progress.setVisible(false);
        cancel.setVisible(false);
        build.setEnabled(frames.size() >= 2);
        busy = false;
        updateMeshButton(); // after busy is cleared, or it would stay disabled
        updateRecordButton();
        revalidate();
    }

    private void showModel(TurntableReconstructor.Result r) {
        host.setLive3d().accept(false);
        host.cloudView().setCloud(r.cloud(), scandium.view.ModelViewer.Up.Z, "360° model (points)");
        host.cloudView().resetView();
        export.setEnabled(true);
        updateMeshButton();
        useFocal.setEnabled(r.focalFactor() != 1.0);
        useFocal.setText(String.format(Locale.ROOT, "Use focal length from 360° model (%.0f px)", r.camera().fx));
        String used = r.framesUsed() < r.frames()
                ? String.format(Locale.ROOT, "%d of the %d recorded frames (frames more than a quarter turn after "
                        + "the last complete turn are left out, since their angle can only be guessed)",
                        r.framesUsed(), r.frames())
                : String.format(Locale.ROOT, "all %d recorded frames", r.frames());
        result.setMarkup("**" + String.format(Locale.ROOT, "%,d points", r.cloud().count) + "** from " + used
                + ", via " + r.method() + ".\n" + r.details());
        host.status().accept(String.format(Locale.ROOT, "360° model built: %,d points. Shown in the 3D view.", r.cloud().count));
        revalidate();
        if (r.method().equals("table dots") && r.revolutionFrame() < 0) {
            JOptionPane.showMessageDialog(host.frame(), String.format(Locale.ROOT,
                    "<html><div style='width:340px'>The recording does not cover a full turn of the table "
                            + "(about %.0f° of 360°), so part of the object is missing from the model.<br><br>"
                            + "Record again and stop only after the table has turned all the way round "
                            + "and a little more.</div></html>", r.totalDegrees()),
                    "Incomplete turn", JOptionPane.WARNING_MESSAGE);
        }
    }

    private void exportModel() {
        TurntableReconstructor.Result r = model;
        if (r == null) {
            return;
        }
        Path dir = host.outputDir().get();
        JFileChooser fc = new JFileChooser(dir.toFile());
        fc.setSelectedFile(dir.resolve("model-" + stamp() + ".ply").toFile());
        if (fc.showSaveDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path out = fc.getSelectedFile().toPath();
        try {
            Files.createDirectories(out.toAbsolutePath().getParent());
            r.cloud().writePly(out);
            host.status().accept("Model saved to " + out);
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Saving failed:\n" + e, "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    private void makePrintable() {
        TurntableReconstructor.Result r = model;
        if (r == null) {
            return;
        }
        Path dir = host.outputDir().get();
        JFileChooser fc = new JFileChooser(dir.toFile());
        fc.setSelectedFile(dir.resolve("mesh-" + stamp() + ".stl").toFile());
        if (fc.showSaveDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path out = fc.getSelectedFile().toPath();
        beginBusy(true);
        Thread t = new Thread(() -> {
            try {
                var res = meshNow(r, out);
                SwingUtilities.invokeLater(() -> meshDone(res));
            } catch (InterruptedException _) {
                Thread.currentThread().interrupt();
                SwingUtilities.invokeLater(() -> host.status().accept("Meshing cancelled."));
            } catch (OutOfMemoryError e) {
                MemoryGuard.get().outOfMemory(e, "preparing the mesh");
            } catch (IOException | RuntimeException e) {
                SwingUtilities.invokeLater(() -> JOptionPane.showMessageDialog(host.frame(),
                        "Meshing failed:\n" + e.getMessage(), "Error", JOptionPane.ERROR_MESSAGE));
            } finally {
                SwingUtilities.invokeLater(this::endBusy);
            }
        }, "freecad-mesh");
        t.start();
    }

    /** Generates and saves the printable mesh on the calling (background) thread. */
    private FreeCadMesher.Result meshNow(TurntableReconstructor.Result r, Path out)
            throws IOException, InterruptedException {
        SwingUtilities.invokeLater(() -> progress.setIndeterminate(true));
        Files.createDirectories(out.toAbsolutePath().getParent());
        var capped = scandium.recon.TableFrame.addBaseCap(r.cloud(), r.baseZ(), 2.0, 0.5);
        // Depth 9 for all scans: with multi-turn clouds the averaging happens in the points and
        // depth 9 gives the smoothest surface; depth 10 mostly reproduces residual noise.
        return FreeCadMesher.mesh(capped, r.baseZ(), 9, out,
                msg -> SwingUtilities.invokeLater(() -> progress.setString(msg)), cancelFlag::get);
    }

    // ------------------------------------------------------------- automatic steps

    /** Export and mesh need the model, so they imply "build"; remembers the choices. */
    private void autoChanged() {
        boolean needsModel = autoExport.isSelected() || autoMesh.isSelected();
        if (needsModel) {
            autoBuild.setSelected(true);
        }
        autoBuild.setEnabled(!needsModel);
        PREFS.putBoolean("autoSave", autoSave.isSelected());
        PREFS.putBoolean("autoBuild", autoBuild.isSelected());
        PREFS.putBoolean("autoExport", autoExport.isSelected());
        PREFS.putBoolean("autoMesh", autoMesh.isSelected());
    }

    /**
     * Runs the ticked steps one after the other in the background: save recording, build model,
     * export PLY, generate STL, all in the output folder with one shared date-time in the names.
     * Cancel stops the chain; a failing step is reported and the remaining steps are skipped.
     */
    private void runAutomaticSteps() {
        boolean save = autoSave.isSelected();
        boolean buildIt = autoBuild.isSelected();
        boolean doExport = autoExport.isSelected();
        boolean mesh = autoMesh.isSelected() && FreeCadMesher.findFreeCadCmd() != null;
        if (autoMesh.isSelected() && !mesh) {
            host.status().accept("Mesh skipped: FreeCAD was not found (see File → Settings).");
        }
        String st = stamp();
        Path dir = host.outputDir().get();
        beginBusy(false);
        Thread t = new Thread(() -> {
            String step = "";
            List<String> done = new ArrayList<>();
            try {
                if (save) {
                    step = "saving the recording";
                    setStage("Saving recording…");
                    Path target = dir.resolve("turn-" + st);
                    writeRecording(target);
                    done.add(target.getFileName().toString());
                }
                if (buildIt && !cancelFlag.get()) {
                    step = "building the 360° model";
                    var r = buildNow();
                    SwingUtilities.invokeLater(() -> showModel(r));
                    if (doExport && !cancelFlag.get()) {
                        step = "exporting the model";
                        setStage("Exporting model…");
                        Path ply = dir.resolve("model-" + st + ".ply");
                        Files.createDirectories(dir);
                        r.cloud().writePly(ply);
                        done.add(ply.getFileName().toString());
                    }
                    if (mesh && !cancelFlag.get()) {
                        step = "generating the mesh";
                        var res = meshNow(r, dir.resolve("mesh-" + st + ".stl"));
                        SwingUtilities.invokeLater(() -> meshDone(res));
                        done.add(res.stl().getFileName().toString());
                    }
                }
                String msg = (cancelFlag.get() ? "Automatic steps cancelled" : "Automatic steps done")
                        + (done.isEmpty() ? "." : ": saved " + String.join(", ", done) + " in " + dir);
                SwingUtilities.invokeLater(() -> host.status().accept(msg));
            } catch (TurntableReconstructor.CancelledException | InterruptedException e) {
                if (e instanceof InterruptedException) {
                    Thread.currentThread().interrupt();
                }
                SwingUtilities.invokeLater(() -> host.status().accept("Automatic steps cancelled."));
            } catch (OutOfMemoryError e) {
                MemoryGuard.get().outOfMemory(e, step);
            } catch (IOException | RuntimeException e) {
                String failed = step;
                SwingUtilities.invokeLater(() -> JOptionPane.showMessageDialog(host.frame(),
                        "Automatic step failed while " + failed + ":\n" + e.getMessage()
                                + "\nThe remaining steps were skipped.", "Error", JOptionPane.ERROR_MESSAGE));
            } finally {
                SwingUtilities.invokeLater(this::endBusy);
            }
        }, "turntable-auto");
        t.start();
    }

    private void setStage(String text) {
        SwingUtilities.invokeLater(() -> {
            progress.setIndeterminate(true);
            progress.setString(text);
        });
    }

    private void meshDone(FreeCadMesher.Result res) {
        lastMesh = res.stl();
        host.status().accept(String.format(Locale.ROOT, "Mesh saved: %s (%,d triangles, %s, %d part%s)", res.stl(),
                res.facets(), res.solid() ? "closed" : "not fully closed", res.components(),
                res.components() == 1 ? "" : "s"));
        host.showModelFile().accept(res.stl()); // inspect it right away in the built-in viewer
        updateOpenButtons();
    }

    /**
     * "Generate mesh" needs a built model and FreeCAD (it does the processing); without FreeCAD the
     * button stays disabled and its tooltip says why.
     */
    private void updateMeshButton() {
        boolean freecad = FreeCadMesher.findFreeCadCmd() != null;
        printable.setEnabled(model != null && freecad && !busy);
        printable.setToolTipText(!freecad
                ? "Needs FreeCAD for its processing, but FreeCAD was not found. Install FreeCAD, or set its "
                        + "command in File → Settings."
                : model == null ? "Build a 360° model first"
                : "Build a closed mesh with a flat base, ready for 3D printing, and save it as STL. "
                        + "FreeCAD does the processing (Poisson surface reconstruction) in the background.");
    }

    /** A mesh opened with File → Open model: the Open in… buttons then work on it. */
    public void meshOpened(Path file) {
        lastMesh = file;
        updateOpenButtons();
    }

    private void updateOpenButtons() {
        boolean has = lastMesh != null && Files.exists(lastMesh);
        String what = has ? lastMesh.getFileName().toString() : "the mesh (generate one first)";
        openFreeCad.setEnabled(has && FreeCadMesher.findFreeCadGui() != null);
        openFreeCad.setToolTipText("Open " + what + " in FreeCAD");
        AppSettings st = AppSettings.get();
        for (int i = 0; i < openTools.length; i++) {
            String command = st.toolCommand(i);
            String label = st.toolLabel(i).trim();
            String prog = ExternalTools.programName(command);
            openTools[i].setVisible(!command.isBlank());
            openTools[i].setEnabled(has);
            openTools[i].setText(!label.isEmpty() ? label : prog.isEmpty() ? "Tool " + (i + 1) : prog);
            openTools[i].setToolTipText("Open " + what + " with: " + command + "  (set up in File → Settings)");
        }
        revalidate();
    }

    private void openInFreeCad() {
        try {
            FreeCadMesher.openInGui(lastMesh);
            host.status().accept("Opening " + lastMesh.getFileName() + " in FreeCAD…");
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Could not start FreeCAD:\n" + e.getMessage());
        }
    }

    /** Runs the external tool of the given slot on the last saved mesh. */
    private void openWithTool(int slot) {
        List<String> cmd = ExternalTools.commandFor(AppSettings.get().toolCommand(slot), lastMesh);
        try {
            new ProcessBuilder(cmd).redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.DISCARD).start();
            host.status().accept("Opening " + lastMesh.getFileName() + " with " + openTools[slot].getText() + "…");
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Could not run \"" + String.join(" ", cmd) + "\":\n"
                    + e.getMessage(), "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    private void applyFocal() {
        TurntableReconstructor.Result r = model;
        if (r != null) {
            host.applyCamera().accept(r.camera());
            useFocal.setEnabled(false);
        }
    }

    // ------------------------------------------------------------- save / load

    private void saveRecording() {
        Path dir = host.outputDir().get().resolve("turn-" + stamp());
        JFileChooser fc = new JFileChooser(host.outputDir().get().toFile());
        fc.setSelectedFile(dir.toFile());
        fc.setDialogTitle("Save recording as folder");
        if (fc.showSaveDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path target = fc.getSelectedFile().toPath();
        try {
            writeRecording(target);
            host.status().accept("Recording saved to " + target);
        } catch (IOException e) {
            JOptionPane.showMessageDialog(host.frame(), "Saving failed:\n" + e, "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    /** Writes the recorded frames and their times into a recording folder (any thread). */
    private void writeRecording(Path target) throws IOException {
        List<Double> ts;
        int count;
        synchronized (frames) {
            ts = new ArrayList<>(times);
            count = frames.size();
        }
        Files.createDirectories(target);
        try (OutputStream out = new BufferedOutputStream(Files.newOutputStream(target.resolve("frames_640x400_u16le.raw")), 1 << 20)) {
            byte[] buf = new byte[640 * 400 * 2];
            for (int k = 0; k < count; k++) {
                short[] raw = frames.raw(k);
                for (int i = 0; i < raw.length; i++) {
                    buf[2 * i] = (byte) raw[i];
                    buf[2 * i + 1] = (byte) (raw[i] >> 8);
                }
                out.write(buf);
            }
        }
        StringBuilder sb = new StringBuilder();
        for (double t : ts) {
            sb.append(String.format(Locale.ROOT, "%.6f%n", t));
        }
        Files.writeString(target.resolve("times.txt"), sb.toString());
        ScannerProfile p = recordedWith;
        if (p != null) {
            // identity and calibration of the scanner, so the recording can be rebuilt correctly later
            ScannerProfile active = host.profile().get();
            ScannerProfile snapshot = ScannerProfile.copyOf(p, active != null && active.id.equals(p.id)
                    ? host.camera().get() : p.camera);
            snapshot.writeTo(target.resolve("scanner.properties"));
        }
    }

    /** The "use estimated focal length" action; shown in the Calibration window, state managed here. */
    public JButton useFocalButton() {
        return useFocal;
    }

    /** Asks for a saved recording folder and loads it (File menu and the Load… button). */
    public void loadRecording() {
        JFileChooser fc = new JFileChooser(host.outputDir().get().toFile());
        fc.setFileSelectionMode(JFileChooser.DIRECTORIES_ONLY);
        fc.setDialogTitle("Open a saved turntable recording folder");
        if (fc.showOpenDialog(host.frame()) != JFileChooser.APPROVE_OPTION) {
            return;
        }
        Path dir = fc.getSelectedFile().toPath();
        try {
            Path tp = dir.resolve("times.txt");
            List<Double> ts = new ArrayList<>();
            if (Files.exists(tp)) {
                for (String line : Files.readAllLines(tp)) {
                    if (!line.isBlank()) {
                        ts.add(Double.parseDouble(line.trim()));
                    }
                }
            }
            int n;
            synchronized (frames) {
                frames.clear();
                lastRaw = null;
                readFrames(dir.resolve("frames_640x400_u16le.raw"), frames);
                n = frames.size();
                if (ts.size() != n) {
                    ts.clear(); // no usable timing: angles will come from dot tracking
                }
                times.clear();
                times.addAll(ts);
            }
            // older recordings have no scanner.properties: they are built with the active calibration
            recordedWith = ScannerProfile.readFrom(dir.resolve("scanner.properties"));
            recInfo.setText((ts.isEmpty() ? "Loaded a recording (no timing)"
                    : String.format(Locale.ROOT, "Loaded a recording of %.0f s", ts.getLast()))
                    + (recordedWith != null ? " made with " + recordedWith.name : ""));
            build.setEnabled(n >= 2);
            saveRec.setEnabled(false);
        } catch (IOException | RuntimeException e) {
            JOptionPane.showMessageDialog(host.frame(), "Loading failed:\n" + e, "Error", JOptionPane.ERROR_MESSAGE);
        }
    }

    /** Streams a saved recording into the store frame by frame (it may spill to disk while loading). */
    static void readFrames(Path file, FrameStore store) throws IOException {
        int fb = 640 * 400 * 2;
        try (var in = new java.io.BufferedInputStream(Files.newInputStream(file), 1 << 20)) {
            byte[] buf = new byte[fb];
            while (in.readNBytes(buf, 0, fb) == fb) {
                if (MemoryGuard.get().level() != MemoryGuard.Level.OK) {
                    store.setSpillMode(true);
                }
                store.add(DepthFrame.fromGray16le(buf, 640, 400));
            }
        }
    }

    /** Status-bar text: where the recorded frames are (memory / disk); empty when nothing is recorded. */
    public String storageSummary() {
        return frames.summary();
    }

    public java.nio.file.Path spoolFile() {
        return frames.spoolFile();
    }

    /** Called when memory is critically low: move recorded frames to disk, keep recording. */
    public void spillToDisk() {
        try {
            frames.spillAll();
        } catch (IOException _) {
            stopRecording(); // cannot spill: stop growing, keep what is there
        }
    }

    private static String stamp() {
        return LocalDateTime.now().format(DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss"));
    }
}
