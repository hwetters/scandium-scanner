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
package scandium.v4l2;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_INT;
import static java.lang.foreign.ValueLayout.JAVA_LONG;
import static java.lang.foreign.ValueLayout.JAVA_SHORT;

import java.io.IOException;
import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.StructLayout;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.lang.invoke.VarHandle;

/**
 * A V4L2 video capture device driven directly through the Linux kernel API with the Foreign
 * Function &amp; Memory API: no ffmpeg process, frames are read from kernel buffers mapped into
 * memory (mmap streaming I/O), and every frame carries the kernel's capture timestamp on the
 * monotonic clock, which is the clock {@link System#nanoTime()} uses on Linux.
 *
 * <p>Struct offsets are for 64-bit Linux (x86_64 and aarch64).
 */
public final class V4l2Device implements AutoCloseable {

    /** FourCC pixel formats used by the scanner. */
    public static final int FMT_Y16 = fourcc('Y', '1', '6', ' ');
    public static final int FMT_YUYV = fourcc('Y', 'U', 'Y', 'V');
    public static final int FMT_MJPEG = fourcc('M', 'J', 'P', 'G');

    // ioctl request codes: _IOC(dir, 'V', nr, size)
    private static final long VIDIOC_S_FMT = 0xC0D05605L;
    private static final long VIDIOC_REQBUFS = 0xC0145608L;
    private static final long VIDIOC_QUERYBUF = 0xC0585609L;
    private static final long VIDIOC_QBUF = 0xC058560FL;
    private static final long VIDIOC_DQBUF = 0xC0585611L;
    private static final long VIDIOC_STREAMON = 0x40045612L;
    private static final long VIDIOC_STREAMOFF = 0x40045613L;

    private static final int V4L2_BUF_TYPE_VIDEO_CAPTURE = 1;
    private static final int V4L2_MEMORY_MMAP = 1;
    private static final int V4L2_BUF_FLAG_TIMESTAMP_MASK = 0xe000;
    private static final int V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC = 0x2000;
    private static final int V4L2_BUF_FLAG_ERROR = 0x40;

    private static final int O_RDWR = 2;
    private static final int O_NONBLOCK = 0x800;
    private static final int O_CLOEXEC = 0x80000;
    private static final int PROT_READ = 1;
    private static final int MAP_SHARED = 1;
    private static final short POLLIN = 1;
    private static final short POLLERR = 8;
    private static final short POLLHUP = 0x10;
    private static final short POLLNVAL = 0x20;
    private static final int EAGAIN = 11;
    private static final int EINTR = 4;

    private static final int FORMAT_SIZE = 208;
    private static final int REQBUFS_SIZE = 20;
    private static final int BUFFER_SIZE = 88;

    // ---------------------------------------------------------------- libc bindings

    private static final Linker LINKER = Linker.nativeLinker();
    private static final SymbolLookup LIBC = LINKER.defaultLookup();
    private static final StructLayout CALL_STATE = Linker.Option.captureStateLayout();
    private static final VarHandle ERRNO = CALL_STATE.varHandle(MemoryLayout.PathElement.groupElement("errno"));
    private static final Linker.Option ERRNO_OPT = Linker.Option.captureCallState("errno");

    private static final MethodHandle OPEN = LINKER.downcallHandle(LIBC.find("open").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, JAVA_INT), ERRNO_OPT, Linker.Option.firstVariadicArg(2));
    private static final MethodHandle IOCTL = LINKER.downcallHandle(LIBC.find("ioctl").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, JAVA_INT, JAVA_LONG, ADDRESS), ERRNO_OPT, Linker.Option.firstVariadicArg(2));
    private static final MethodHandle MMAP = LINKER.downcallHandle(LIBC.find("mmap").orElseThrow(),
            FunctionDescriptor.of(ADDRESS, ADDRESS, JAVA_LONG, JAVA_INT, JAVA_INT, JAVA_INT, JAVA_LONG), ERRNO_OPT);
    private static final MethodHandle MUNMAP = LINKER.downcallHandle(LIBC.find("munmap").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG));
    private static final MethodHandle CLOSE = LINKER.downcallHandle(LIBC.find("close").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, JAVA_INT));
    private static final MethodHandle POLL = LINKER.downcallHandle(LIBC.find("poll").orElseThrow(),
            FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_LONG, JAVA_INT), ERRNO_OPT);

    // ---------------------------------------------------------------- state

    private final String path;
    private final Arena arena = Arena.ofShared();
    private final MemorySegment callState = arena.allocate(CALL_STATE);
    private final MemorySegment buf = arena.allocate(BUFFER_SIZE, 8);
    private final MemorySegment pollfd = arena.allocate(8, 4);
    private final int fd;
    private final MemorySegment[] buffers;
    private final int width;
    private final int height;
    private final int sizeImage;
    private boolean streaming;
    private boolean closed;

    /** One captured frame; {@code data} is only valid until {@link V4l2Device#release(Frame)}. */
    public record Frame(MemorySegment data, long timestampNanos, int sequence, int index, boolean error) {
    }

    private V4l2Device(String path, int fd, MemorySegment[] buffers, int width, int height, int sizeImage) {
        this.path = path;
        this.fd = fd;
        this.buffers = buffers;
        this.width = width;
        this.height = height;
        this.sizeImage = sizeImage;
    }

    public int width() {
        return width;
    }

    public int height() {
        return height;
    }

    /** Bytes per frame as reported by the driver (for compressed formats: the maximum). */
    public int sizeImage() {
        return sizeImage;
    }

    /**
     * Opens the device, sets the format, maps {@code bufferCount} kernel buffers and starts streaming.
     *
     * @throws IOException if the device or the format is not available
     */
    public static V4l2Device open(String path, int width, int height, int fourcc, int bufferCount) throws IOException {
        Arena a = Arena.ofShared();
        MemorySegment state = a.allocate(CALL_STATE);
        int fd;
        try {
            fd = (int) OPEN.invokeExact(state, a.allocateFrom(path), O_RDWR | O_NONBLOCK | O_CLOEXEC, 0);
        } catch (Throwable t) {
            a.close();
            throw new IOException("open " + path + ": " + t, t);
        }
        if (fd < 0) {
            int err = (int) ERRNO.get(state, 0L);
            a.close();
            throw new IOException("Cannot open " + path + " (errno " + err + ")");
        }
        a.close();
        return setup(path, fd, width, height, fourcc, bufferCount); // owns fd from here on
    }

    /**
     * Sets up an open device. Owns {@code fd}: if anything fails, everything taken so far (mapped
     * buffers, the device's native memory, the file descriptor) is released before the exception is
     * rethrown. This matters for this scanner: it resets on USB at every mode switch, so opening
     * during a reset fails now and then.
     */
    private static V4l2Device setup(String path, int fd, int width, int height, int fourcc, int count)
            throws IOException {
        MemorySegment[] buffers = null;
        V4l2Device dev = null;
        try (Arena a = Arena.ofConfined()) {
            MemorySegment state = a.allocate(CALL_STATE);
            // ---- format
            MemorySegment fmt = a.allocate(FORMAT_SIZE, 8);
            fmt.set(JAVA_INT, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE);
            fmt.set(JAVA_INT, 8, width);
            fmt.set(JAVA_INT, 12, height);
            fmt.set(JAVA_INT, 16, fourcc);
            fmt.set(JAVA_INT, 20, 1); // V4L2_FIELD_NONE
            ioctl(fd, VIDIOC_S_FMT, fmt, state, "VIDIOC_S_FMT");
            int w = fmt.get(JAVA_INT, 8);
            int h = fmt.get(JAVA_INT, 12);
            int pf = fmt.get(JAVA_INT, 16);
            int sizeImage = fmt.get(JAVA_INT, 28);
            if (pf != fourcc || w != width || h != height) {
                throw new IOException(String.format("%s: format %s %dx%d not supported (driver offers %s %dx%d)",
                        path, fourccName(fourcc), width, height, fourccName(pf), w, h));
            }
            // ---- buffers
            MemorySegment req = a.allocate(REQBUFS_SIZE, 4);
            req.set(JAVA_INT, 0, count);
            req.set(JAVA_INT, 4, V4L2_BUF_TYPE_VIDEO_CAPTURE);
            req.set(JAVA_INT, 8, V4L2_MEMORY_MMAP);
            ioctl(fd, VIDIOC_REQBUFS, req, state, "VIDIOC_REQBUFS");
            int n = req.get(JAVA_INT, 0);
            if (n < 2) {
                throw new IOException(path + ": driver granted only " + n + " buffers");
            }
            buffers = new MemorySegment[n];
            MemorySegment b = a.allocate(BUFFER_SIZE, 8);
            for (int i = 0; i < n; i++) {
                b.fill((byte) 0);
                b.set(JAVA_INT, 0, i);
                b.set(JAVA_INT, 4, V4L2_BUF_TYPE_VIDEO_CAPTURE);
                b.set(JAVA_INT, 60, V4L2_MEMORY_MMAP);
                ioctl(fd, VIDIOC_QUERYBUF, b, state, "VIDIOC_QUERYBUF");
                long offset = Integer.toUnsignedLong(b.get(JAVA_INT, 64));
                long length = Integer.toUnsignedLong(b.get(JAVA_INT, 72));
                buffers[i] = mmap(path, fd, offset, length, state);
                ioctl(fd, VIDIOC_QBUF, b, state, "VIDIOC_QBUF");
            }
            dev = new V4l2Device(path, fd, buffers, w, h, sizeImage);
            MemorySegment type = a.allocate(JAVA_INT);
            type.set(JAVA_INT, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE);
            ioctl(fd, VIDIOC_STREAMON, type, state, "VIDIOC_STREAMON");
            dev.streaming = true;
            return dev;
        } catch (IOException | RuntimeException e) {
            if (dev != null) {
                dev.close(); // buffers, native memory and fd
            } else {
                release(fd, buffers);
            }
            throw e;
        }
    }

    /** Maps one kernel buffer of the device into memory (read only). */
    private static MemorySegment mmap(String path, int fd, long offset, long length, MemorySegment state)
            throws IOException {
        MemorySegment addr;
        try {
            addr = (MemorySegment) MMAP.invokeExact(state, MemorySegment.NULL, length, PROT_READ, MAP_SHARED,
                    fd, offset);
        } catch (Throwable t) {
            throw new IOException("mmap: " + t, t);
        }
        if (addr.address() == -1L) {
            throw new IOException(path + ": mmap failed (errno " + (int) ERRNO.get(state, 0L) + ")");
        }
        return addr.reinterpret(length);
    }

    /** Unmaps the buffers mapped so far and closes the file descriptor (setup failed early). */
    private static void release(int fd, MemorySegment[] buffers) {
        if (buffers != null) {
            for (MemorySegment b : buffers) {
                if (b != null) {
                    munmap(b);
                }
            }
        }
        closeFd(fd);
    }

    /**
     * Waits up to {@code timeoutMs} for the next frame. Returns null on timeout.
     *
     * @throws IOException when the device is gone (unplugged or reset) or reports an error
     */
    public synchronized Frame next(int timeoutMs) throws IOException {
        if (closed) {
            throw new IOException(path + " is closed");
        }
        pollfd.set(JAVA_INT, 0, fd);
        pollfd.set(JAVA_SHORT, 4, POLLIN);
        pollfd.set(JAVA_SHORT, 6, (short) 0);
        int r;
        try {
            r = (int) POLL.invokeExact(callState, pollfd, 1L, timeoutMs);
        } catch (Throwable t) {
            throw new IOException("poll: " + t, t);
        }
        if (r < 0) {
            int err = (int) ERRNO.get(callState, 0L);
            if (err == EINTR) {
                return null;
            }
            throw new IOException(path + ": poll failed (errno " + err + ")");
        }
        if (r == 0) {
            return null;
        }
        short revents = pollfd.get(JAVA_SHORT, 6);
        if ((revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (revents & POLLIN) == 0) {
            throw new IOException(path + ": device error or disconnected");
        }
        buf.fill((byte) 0);
        buf.set(JAVA_INT, 4, V4L2_BUF_TYPE_VIDEO_CAPTURE);
        buf.set(JAVA_INT, 60, V4L2_MEMORY_MMAP);
        int rc;
        try {
            rc = (int) IOCTL.invokeExact(callState, fd, VIDIOC_DQBUF, buf);
        } catch (Throwable t) {
            throw new IOException("DQBUF: " + t, t);
        }
        if (rc < 0) {
            int err = (int) ERRNO.get(callState, 0L);
            if (err == EAGAIN || err == EINTR) {
                return null;
            }
            throw new IOException(path + ": VIDIOC_DQBUF failed (errno " + err + ")");
        }
        int index = buf.get(JAVA_INT, 0);
        int bytesUsed = buf.get(JAVA_INT, 8);
        int flags = buf.get(JAVA_INT, 12);
        long sec = buf.get(JAVA_LONG, 24);
        long usec = buf.get(JAVA_LONG, 32);
        int sequence = buf.get(JAVA_INT, 56);
        long ts = (flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC
                ? sec * 1_000_000_000L + usec * 1000L : System.nanoTime();
        return new Frame(buffers[index].asSlice(0, bytesUsed), ts, sequence, index,
                (flags & V4L2_BUF_FLAG_ERROR) != 0);
    }

    /** Hands the frame's buffer back to the driver. */
    public synchronized void release(Frame f) throws IOException {
        if (closed) {
            return;
        }
        buf.fill((byte) 0);
        buf.set(JAVA_INT, 0, f.index());
        buf.set(JAVA_INT, 4, V4L2_BUF_TYPE_VIDEO_CAPTURE);
        buf.set(JAVA_INT, 60, V4L2_MEMORY_MMAP);
        ioctl(fd, VIDIOC_QBUF, buf, callState, "VIDIOC_QBUF");
    }

    @Override
    /**
     * Stops streaming, unmaps the buffers and closes the device. Errors are ignored: the device
     * may already be gone (unplugged or reset).
     */
    public synchronized void close() {
        if (closed) {
            return;
        }
        closed = true;
        try {
            if (streaming) {
                MemorySegment type = arena.allocate(JAVA_INT);
                type.set(JAVA_INT, 0, V4L2_BUF_TYPE_VIDEO_CAPTURE);
                streamOff(callState, fd, type);
            }
            for (MemorySegment b : buffers) {
                munmap(b);
            }
            closeFd(fd);
        } finally {
            arena.close();
        }
    }

    // The native calls below return their int result on purpose: invokeExact needs the exact call
    // type, and called as a plain statement (return type void) it throws WrongMethodTypeException
    // instead of calling. Errors are reported as -1; callers that release resources ignore them.

    private static int streamOff(MemorySegment state, int fd, MemorySegment type) {
        try {
            return (int) IOCTL.invokeExact(state, fd, VIDIOC_STREAMOFF, type);
        } catch (Throwable _) {
            return -1;
        }
    }

    private static int munmap(MemorySegment b) {
        try {
            return (int) MUNMAP.invokeExact(b, b.byteSize());
        } catch (Throwable _) {
            return -1;
        }
    }

    private static int closeFd(int fd) {
        try {
            return (int) CLOSE.invokeExact(fd);
        } catch (Throwable _) {
            return -1;
        }
    }

    private static void ioctl(int fd, long request, MemorySegment arg, MemorySegment state, String name)
            throws IOException {
        int rc;
        try {
            rc = (int) IOCTL.invokeExact(state, fd, request, arg);
        } catch (Throwable t) {
            throw new IOException(name + ": " + t, t);
        }
        if (rc < 0) {
            throw new IOException(name + " failed (errno " + (int) ERRNO.get(state, 0L) + ")");
        }
    }

    private static int fourcc(char a, char b, char c, char d) {
        return a | (b << 8) | (c << 16) | (d << 24);
    }

    static String fourccName(int f) {
        return "" + (char) (f & 0xff) + (char) ((f >> 8) & 0xff) + (char) ((f >> 16) & 0xff) + (char) ((f >> 24) & 0xff);
    }
}
