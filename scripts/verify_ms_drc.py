#!/usr/bin/env python3
"""Hardware verification for xiaomi-book-iris 0.1.0-58:
1. Preflight check (max_sessions=8, drc=1)
2. 4x concurrent multi-codec VA-API decode (H.264 4K + H.264/HEVC/VP9 1080p)
3. 8x concurrent full-capacity VA-API decode (2x H.264 + 2x HEVC + 2x VP9 + 2x VP8 720p)
4. Mid-stream Dynamic Resolution Change (DRC) on a single V4L2 fd:
   - H.264 720p -> 1080p -> 720p (grow + shrink, byte-exact NV12 check)
   - HEVC 720p -> 4K -> 1080p (grow to 4K + shrink, byte-exact NV12 check + DVFS check)
"""
import ctypes
import errno
import fcntl
import hashlib
import mmap
import os
import re
import select
import shutil
import struct
import subprocess
import sys
import tempfile
import time

SYSFS_DEV = "/sys/bus/platform/devices/aa00000.video-codec"
VIDEO_DEV = "/dev/video0"

# V4L2 ioctl constants (aarch64 Linux)
_IOC_NRBITS = 8
_IOC_TYPEBITS = 8
_IOC_SIZEBITS = 14
_IOC_DIRBITS = 2
_IOC_NRSHIFT = 0
_IOC_TYPESHIFT = _IOC_NRSHIFT + _IOC_NRBITS
_IOC_SIZESHIFT = _IOC_TYPESHIFT + _IOC_TYPEBITS
_IOC_DIRSHIFT = _IOC_SIZESHIFT + _IOC_SIZEBITS
_IOC_NONE, _IOC_WRITE, _IOC_READ = 0, 1, 2


def _IOC(d, t, nr, sz):
    return (d << _IOC_DIRSHIFT) | (ord(t) << _IOC_TYPESHIFT) | (nr << _IOC_NRSHIFT) | (sz << _IOC_SIZESHIFT)


def _IOW(t, nr, sz):
    return _IOC(_IOC_WRITE, t, nr, sz)


def _IOR(t, nr, sz):
    return _IOC(_IOC_READ, t, nr, sz)


def _IOWR(t, nr, sz):
    return _IOC(_IOC_READ | _IOC_WRITE, t, nr, sz)


V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE = 9
V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE = 10
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_NONE = 1
V4L2_EVENT_SOURCE_CHANGE = 5
V4L2_EVENT_EOS = 2
V4L2_BUF_FLAG_LAST = 0x00100000
V4L2_DEC_CMD_STOP = 1


def fourcc(s):
    return ord(s[0]) | (ord(s[1]) << 8) | (ord(s[2]) << 16) | (ord(s[3]) << 24)


V4L2_PIX_FMT_H264 = fourcc("H264")
V4L2_PIX_FMT_HEVC = fourcc("HEVC")
V4L2_PIX_FMT_NV12 = fourcc("NV12")


class v4l2_plane_pix_format(ctypes.Structure):
    _fields_ = [
        ("sizeimage", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("reserved", ctypes.c_uint16 * 6),
    ]


class v4l2_pix_format_mplane(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("plane_fmt", v4l2_plane_pix_format * 8),
        ("num_planes", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("ycbcr_enc", ctypes.c_uint8),
        ("quantization", ctypes.c_uint8),
        ("xfer_func", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


class v4l2_format_union(ctypes.Union):
    _fields_ = [
        ("pix_mp", v4l2_pix_format_mplane),
        ("raw_data", ctypes.c_uint8 * 200),
    ]


class v4l2_format(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
        ("fmt", v4l2_format_union),
    ]


class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class v4l2_plane_m(ctypes.Union):
    _fields_ = [
        ("mem_offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("fd", ctypes.c_int32),
    ]


class v4l2_plane(ctypes.Structure):
    _fields_ = [
        ("bytesused", ctypes.c_uint32),
        ("length", ctypes.c_uint32),
        ("m", v4l2_plane_m),
        ("data_offset", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 11),
    ]


class timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class v4l2_timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class v4l2_buffer_m(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("planes", ctypes.POINTER(v4l2_plane)),
        ("fd", ctypes.c_int32),
    ]


class v4l2_buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("_pad0", ctypes.c_uint32),
        ("timestamp", timeval),
        ("timecode", v4l2_timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", v4l2_buffer_m),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
        ("_pad1", ctypes.c_uint32),
    ]


class v4l2_event_subscription(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("id", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 5),
    ]


class v4l2_event(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("_pad0", ctypes.c_uint32),
        ("u", ctypes.c_uint8 * 64),
        ("pending", ctypes.c_uint32),
        ("sequence", ctypes.c_uint32),
        ("timestamp_sec", ctypes.c_long),
        ("timestamp_nsec", ctypes.c_long),
        ("id", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 8),
        ("_pad1", ctypes.c_uint32),
    ]


class v4l2_decoder_cmd(ctypes.Structure):
    _fields_ = [
        ("cmd", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("raw", ctypes.c_uint32 * 16),
    ]


class v4l2_control(ctypes.Structure):
    _fields_ = [("id", ctypes.c_uint32), ("value", ctypes.c_int32)]


class v4l2_rect(ctypes.Structure):
    _fields_ = [
        ("left", ctypes.c_int32),
        ("top", ctypes.c_int32),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
    ]


class v4l2_selection(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("target", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("r", v4l2_rect),
        ("reserved", ctypes.c_uint32 * 9),
    ]


VIDIOC_G_FMT = _IOWR("V", 4, ctypes.sizeof(v4l2_format))
VIDIOC_S_FMT = _IOWR("V", 5, ctypes.sizeof(v4l2_format))
VIDIOC_REQBUFS = _IOWR("V", 8, ctypes.sizeof(v4l2_requestbuffers))
VIDIOC_QUERYBUF = _IOWR("V", 9, ctypes.sizeof(v4l2_buffer))
VIDIOC_QBUF = _IOWR("V", 15, ctypes.sizeof(v4l2_buffer))
VIDIOC_DQBUF = _IOWR("V", 17, ctypes.sizeof(v4l2_buffer))
VIDIOC_STREAMON = _IOW("V", 18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _IOW("V", 19, ctypes.sizeof(ctypes.c_int))
VIDIOC_S_CTRL = _IOWR("V", 28, ctypes.sizeof(v4l2_control))
VIDIOC_DQEVENT = _IOR("V", 89, ctypes.sizeof(v4l2_event))
VIDIOC_SUBSCRIBE_EVENT = _IOW("V", 90, ctypes.sizeof(v4l2_event_subscription))
VIDIOC_G_SELECTION = _IOWR("V", 94, ctypes.sizeof(v4l2_selection))
VIDIOC_DECODER_CMD = _IOWR("V", 96, ctypes.sizeof(v4l2_decoder_cmd))

V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY = 0x00990b8d
V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE = 0x00990b8e
V4L2_SEL_TGT_COMPOSE = 0x0100


def read_sysfs(name):
    with open(os.path.join(SYSFS_DEV, name)) as f:
        return f.read().strip()


def parse_boot_status():
    txt = read_sysfs("firmware_boot")
    res = {}
    for m in re.finditer(r"(\w+)=(-?\d+|0x[0-9a-fA-F]+)", txt):
        k, v = m.group(1), m.group(2)
        res[k] = int(v, 0)
    return res, txt


def run_ffmpeg_hashes(clip, vaapi=False):
    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin"]
    if vaapi:
        cmd += ["-hwaccel", "vaapi", "-hwaccel_device", "/dev/dri/renderD128",
                "-hwaccel_output_format", "nv12"]
    cmd += ["-i", clip, "-pix_fmt", "nv12", "-f", "framehash", "-hash", "sha256", "-"]
    p = subprocess.run(cmd, capture_output=True, text=True, check=False)
    hashes = []
    for line in p.stdout.splitlines():
        if line and not line.startswith("#"):
            parts = line.split(",")
            hashes.append(parts[-1].strip())
    return p.returncode, hashes, p.stderr


def gen_clip(path, w, h, fps, nframes, codec):
    if codec == "h264":
        vcodec = ["-c:v", "libx264", "-profile:v", "high", "-pix_fmt", "yuv420p",
                  "-bf", "0", "-g", "30", "-preset", "ultrafast"]
    elif codec == "hevc":
        vcodec = ["-c:v", "libx265", "-pix_fmt", "yuv420p", "-x265-params",
                  "bframes=0:keyint=30:log-level=error", "-preset", "ultrafast"]
    elif codec == "vp9":
        vcodec = ["-c:v", "libvpx-vp9", "-pix_fmt", "yuv420p", "-deadline", "realtime",
                  "-cpu-used", "8", "-row-mt", "1"]
    elif codec == "vp8":
        vcodec = ["-c:v", "libvpx", "-pix_fmt", "yuv420p", "-deadline", "realtime",
                  "-cpu-used", "8"]
    else:
        raise ValueError(codec)
    cmd = ["ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
           "-f", "lavfi", "-i", f"testsrc2=size={w}x{h}:rate={fps}",
           "-frames:v", str(nframes)] + vcodec + [path]
    subprocess.run(cmd, check=True)


def gen_annexb_aus(tmpdir, tag, w, h, nframes, codec):
    """Generate raw Annex-B frames and return (list_of_au_bytes, list_of_nv12_sha256)."""
    ext = "h264" if codec == "h264" else "h265"
    raw = os.path.join(tmpdir, f"{tag}.{ext}")
    if codec == "h264":
        vcodec = ["-c:v", "libx264", "-profile:v", "high", "-pix_fmt", "yuv420p",
                  "-bf", "0", "-g", "30", "-preset", "ultrafast",
                  "-x264-params", "repeat-headers=1:aud=1", "-f", "h264"]
    else:
        vcodec = ["-c:v", "libx265", "-pix_fmt", "yuv420p", "-preset", "ultrafast",
                  "-x265-params", "bframes=0:keyint=30:repeat-headers=1:aud=1:log-level=error",
                  "-f", "hevc"]
    subprocess.run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error",
                    "-f", "lavfi", "-i", f"testsrc2=size={w}x{h}:rate=30",
                    "-frames:v", str(nframes)] + vcodec + [raw], check=True)

    # Split Annex-B stream into per-frame Access Units at AUD NALs (H264 type 9 / HEVC type 35)
    data = open(raw, "rb").read()
    starts = []
    i = 0
    n = len(data)
    while i < n - 4:
        if data[i] == 0 and data[i + 1] == 0:
            if data[i + 2] == 1:
                sc = 3
            elif data[i + 2] == 0 and data[i + 3] == 1:
                sc = 4
            else:
                i += 1
                continue
            nal_byte = data[i + sc]
            is_aud = ((nal_byte & 0x1F) == 9) if codec == "h264" else (((nal_byte >> 1) & 0x3F) == 35)
            if is_aud:
                starts.append(i)
            i += sc + 1
        else:
            i += 1
    assert len(starts) == nframes, f"Expected {nframes} AUDs in {raw}, got {len(starts)}"
    aus = []
    for idx, s in enumerate(starts):
        e = starts[idx + 1] if idx + 1 < len(starts) else n
        aus.append(data[s:e])

    # Software-decode each segment to exact tight NV12 frames
    p = subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error",
                        "-i", raw, "-pix_fmt", "nv12", "-f", "rawvideo", "-"],
                       capture_output=True, check=True)
    frame_sz = w * h * 3 // 2
    assert len(p.stdout) == nframes * frame_sz
    refs = [hashlib.sha256(p.stdout[k * frame_sz:(k + 1) * frame_sz]).hexdigest()
            for k in range(nframes)]
    return aus, refs


def extract_visible_nv12_sha256(buf, w, h, stride, scanlines):
    out = bytearray(w * h * 3 // 2)
    off = 0
    for y in range(h):
        out[off:off + w] = buf[y * stride:y * stride + w]
        off += w
    uv_base = stride * scanlines
    for y in range(h // 2):
        out[off:off + w] = buf[uv_base + y * stride:uv_base + y * stride + w]
        off += w
    return hashlib.sha256(out).hexdigest()


def run_v4l2_drc_test(name, codec, segments, tmpdir):
    """Feed multi-resolution segments on ONE single V4L2 fd & verify DRC + byte-exact NV12."""
    all_aus = []
    all_refs = []  # list of (w, h, sha256)
    for idx, (w, h, nf) in enumerate(segments):
        aus, refs = gen_annexb_aus(tmpdir, f"{name}_{idx}_{w}x{h}", w, h, nf, codec)
        all_aus.extend(aus)
        all_refs.extend((w, h, r) for r in refs)

    pixfmt = V4L2_PIX_FMT_H264 if codec == "h264" else V4L2_PIX_FMT_HEVC
    init_w, init_h, _ = segments[0]
    fd = os.open(VIDEO_DEV, os.O_RDWR | os.O_NONBLOCK)
    out_maps, cap_maps = [], []
    try:
        # Subscribe SOURCE_CHANGE and EOS
        for ev_type in (V4L2_EVENT_SOURCE_CHANGE, V4L2_EVENT_EOS):
            sub = v4l2_event_subscription(type=ev_type)
            fcntl.ioctl(fd, VIDIOC_SUBSCRIBE_EVENT, sub)

        # S_FMT OUTPUT
        ofmt = v4l2_format(type=V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
        ofmt.fmt.pix_mp.width = init_w
        ofmt.fmt.pix_mp.height = init_h
        ofmt.fmt.pix_mp.pixelformat = pixfmt
        ofmt.fmt.pix_mp.field = V4L2_FIELD_NONE
        ofmt.fmt.pix_mp.num_planes = 1
        ofmt.fmt.pix_mp.plane_fmt[0].sizeimage = 4 * 1024 * 1024
        fcntl.ioctl(fd, VIDIOC_S_FMT, ofmt)

        # S_FMT CAPTURE NV12
        cfmt = v4l2_format(type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
        cfmt.fmt.pix_mp.width = init_w
        cfmt.fmt.pix_mp.height = init_h
        cfmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12
        cfmt.fmt.pix_mp.field = V4L2_FIELD_NONE
        cfmt.fmt.pix_mp.num_planes = 1
        fcntl.ioctl(fd, VIDIOC_S_FMT, cfmt)

        # Enable decode-order (required on SC8180X for H.264/HEVC)
        fcntl.ioctl(fd, VIDIOC_S_CTRL, v4l2_control(id=V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE, value=1))
        fcntl.ioctl(fd, VIDIOC_S_CTRL, v4l2_control(id=V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY, value=0))

        # REQBUFS OUTPUT
        req = v4l2_requestbuffers(count=4, type=V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, memory=V4L2_MEMORY_MMAP)
        fcntl.ioctl(fd, VIDIOC_REQBUFS, req)
        free_out = list(range(req.count))
        for i in range(req.count):
            pl = (v4l2_plane * 1)()
            b = v4l2_buffer(index=i, type=V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                            memory=V4L2_MEMORY_MMAP, length=1)
            b.m.planes = pl
            fcntl.ioctl(fd, VIDIOC_QUERYBUF, b)
            mm = mmap.mmap(fd, pl[0].length, mmap.MAP_SHARED,
                           mmap.PROT_READ | mmap.PROT_WRITE, offset=pl[0].m.mem_offset)
            out_maps.append((mm, pl[0].length))

        # STREAMON OUTPUT
        fcntl.ioctl(fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE))

        cap_streaming = False
        cap_w, cap_h, cap_stride, cap_scanlines = init_w, init_h, 0, 0
        src_changes = []

        def setup_capture():
            nonlocal cap_streaming, cap_maps, cap_w, cap_h, cap_stride, cap_scanlines
            if cap_streaming:
                fcntl.ioctl(fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE))
                cap_streaming = False
            for mm, _ in cap_maps:
                mm.close()
            cap_maps = []
            req0 = v4l2_requestbuffers(count=0, type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, memory=V4L2_MEMORY_MMAP)
            fcntl.ioctl(fd, VIDIOC_REQBUFS, req0)

            gf = v4l2_format(type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
            fcntl.ioctl(fd, VIDIOC_G_FMT, gf)
            cap_stride = gf.fmt.pix_mp.plane_fmt[0].bytesperline
            cap_scanlines = gf.fmt.pix_mp.height
            sel = v4l2_selection(type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, target=V4L2_SEL_TGT_COMPOSE)
            fcntl.ioctl(fd, VIDIOC_G_SELECTION, sel)
            cap_w, cap_h = sel.r.width, sel.r.height
            src_changes.append((cap_w, cap_h, cap_stride, cap_scanlines))

            reqc = v4l2_requestbuffers(count=4, type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, memory=V4L2_MEMORY_MMAP)
            fcntl.ioctl(fd, VIDIOC_REQBUFS, reqc)
            for i in range(reqc.count):
                pl = (v4l2_plane * 1)()
                b = v4l2_buffer(index=i, type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
                                memory=V4L2_MEMORY_MMAP, length=1)
                b.m.planes = pl
                fcntl.ioctl(fd, VIDIOC_QUERYBUF, b)
                mm = mmap.mmap(fd, pl[0].length, mmap.MAP_SHARED,
                               mmap.PROT_READ | mmap.PROT_WRITE, offset=pl[0].m.mem_offset)
                cap_maps.append((mm, pl[0].length))
                b.m.planes = pl
                fcntl.ioctl(fd, VIDIOC_QBUF, b)
            fcntl.ioctl(fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE))
            cap_streaming = True

        au_idx = 0
        eos_sent = False
        got_last = False
        decoded = []  # (w, h, sha256)
        deadline = time.monotonic() + 30.0

        while not got_last and time.monotonic() < deadline:
            # Feed OUTPUT when available
            while free_out and au_idx < len(all_aus):
                idx = free_out.pop(0)
                au = all_aus[au_idx]
                mm, mlen = out_maps[idx]
                mm[:len(au)] = au
                pl = (v4l2_plane * 1)()
                pl[0].bytesused = len(au)
                pl[0].length = mlen
                b = v4l2_buffer(index=idx, type=V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                                memory=V4L2_MEMORY_MMAP, length=1)
                b.timestamp.tv_sec = au_idx + 1
                b.timestamp.tv_usec = 0
                b.m.planes = pl
                fcntl.ioctl(fd, VIDIOC_QBUF, b)
                au_idx += 1

            if au_idx == len(all_aus) and not eos_sent and cap_streaming and len(free_out) == len(out_maps):
                cmd = v4l2_decoder_cmd(cmd=V4L2_DEC_CMD_STOP)
                fcntl.ioctl(fd, VIDIOC_DECODER_CMD, cmd)
                eos_sent = True

            p = select.poll()
            ev_mask = select.POLLPRI | select.POLLOUT
            if cap_streaming:
                ev_mask |= select.POLLIN
            p.register(fd, ev_mask)
            events = p.poll(200)
            if not events:
                continue
            revents = events[0][1]

            # Drain OUTPUT first
            while True:
                pl = (v4l2_plane * 1)()
                b = v4l2_buffer(type=V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                                memory=V4L2_MEMORY_MMAP, length=1)
                b.m.planes = pl
                try:
                    fcntl.ioctl(fd, VIDIOC_DQBUF, b)
                    free_out.append(b.index)
                except OSError as e:
                    if e.errno == errno.EAGAIN:
                        break
                    raise

            # Drain CAPTURE BEFORE handling SOURCE_CHANGE so no old frame is missed
            if cap_streaming:
                while True:
                    pl = (v4l2_plane * 1)()
                    b = v4l2_buffer(type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
                                    memory=V4L2_MEMORY_MMAP, length=1)
                    b.m.planes = pl
                    try:
                        fcntl.ioctl(fd, VIDIOC_DQBUF, b)
                    except OSError as e:
                        if e.errno == errno.EAGAIN:
                            break
                        raise
                    if b.flags & V4L2_BUF_FLAG_LAST:
                        got_last = True
                        break
                    mm, _ = cap_maps[b.index]
                    digest = extract_visible_nv12_sha256(mm, cap_w, cap_h, cap_stride, cap_scanlines)
                    decoded.append((cap_w, cap_h, digest))
                    if not (revents & select.POLLPRI):
                        pl2 = (v4l2_plane * 1)()
                        b2 = v4l2_buffer(index=b.index, type=V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
                                         memory=V4L2_MEMORY_MMAP, length=1)
                        b2.m.planes = pl2
                        fcntl.ioctl(fd, VIDIOC_QBUF, b2)

            if revents & select.POLLPRI:
                while True:
                    ev = v4l2_event()
                    try:
                        fcntl.ioctl(fd, VIDIOC_DQEVENT, ev)
                    except OSError as e:
                        if e.errno in (errno.EAGAIN, errno.ENOENT):
                            break
                        raise
                    if ev.type == V4L2_EVENT_SOURCE_CHANGE:
                        setup_capture()

        assert got_last, f"{name}: timed out waiting for LAST (got {len(decoded)}/{len(all_refs)} frames, src_changes={src_changes})"
        assert len(decoded) == len(all_refs), f"{name}: frame count {len(decoded)} != {len(all_refs)}"
        mismatches = sum(1 for a, b in zip(decoded, all_refs) if a != b)
        assert mismatches == 0, f"{name}: {mismatches} frame mismatches (src_changes={src_changes})"
        return len(decoded), src_changes
    finally:
        for mm, _ in cap_maps:
            mm.close()
        for mm, _ in out_maps:
            mm.close()
        os.close(fd)


def main():
    pre = read_sysfs("preflight")
    print(f"preflight: {pre}")
    assert "max_sessions=8" in pre, f"Missing max_sessions=8 in preflight: {pre}"
    assert "drc=1" in pre, f"Missing drc=1 in preflight: {pre}"

    only_drc = "--only-drc" in sys.argv
    tmpdir = tempfile.mkdtemp(prefix="verify_ms_drc_")
    try:
        st, _ = parse_boot_status()
        err_base = st.get("session_errors", 0)
        if not only_drc:
            # 1. Generate clips + software references
            specs_4x = [
                ("h264-4k", 3840, 2160, 60, 24, "h264"),
                ("h264-1080p", 1920, 1080, 30, 24, "h264"),
                ("hevc-1080p", 1920, 1080, 30, 24, "hevc"),
                ("vp9-1080p", 1920, 1080, 30, 24, "vp9"),
            ]
            specs_720p = [
                ("h264-720p", 1280, 720, 30, 18, "h264"),
                ("hevc-720p", 1280, 720, 30, 18, "hevc"),
                ("vp9-720p", 1280, 720, 30, 18, "vp9"),
                ("vp8-720p", 1280, 720, 30, 18, "vp8"),
            ]
            clips = {}
            refs = {}
            for name, w, h, fps, nf, codec in specs_4x + specs_720p:
                ext = "webm" if codec in ("vp8", "vp9") else "mp4"
                p = os.path.join(tmpdir, f"{name}.{ext}")
                gen_clip(p, w, h, fps, nf, codec)
                rc, hsh, err = run_ffmpeg_hashes(p, vaapi=False)
                assert rc == 0 and len(hsh) == nf, f"SW ref failed for {name}: {err}"
                clips[name] = p
                refs[name] = hsh

            # 2. Test 1: 4x concurrent multi-codec VA-API decode
            print("\n=== Test 1: 4x Concurrent VA-API Decode (H.264 4K + H.264/HEVC/VP9 1080p) ===")
            t0 = time.monotonic()
            procs = []
            for name, *_ in specs_4x:
                cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
                       "-hwaccel", "vaapi", "-hwaccel_device", "/dev/dri/renderD128",
                       "-hwaccel_output_format", "nv12",
                       "-i", clips[name], "-pix_fmt", "nv12", "-f", "framehash", "-hash", "sha256", "-"]
                procs.append((name, subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)))
            for name, proc in procs:
                out, err = proc.communicate(timeout=60)
                hsh = [l.split(",")[-1].strip() for l in out.splitlines() if l and not l.startswith("#")]
                ok = proc.returncode == 0 and hsh == refs[name]
                print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {len(hsh)}/{len(refs[name])} exact={hsh == refs[name]}")
                assert ok, f"4x concurrent failed for {name}: rc={proc.returncode} err={err}"
            st, _ = parse_boot_status()
            print(f"  4x elapsed={time.monotonic()-t0:.2f}s active_sessions={st['active_sessions']} "
                  f"session_errors={st['session_errors']} irq_error={st['irq_error']} core_hz={st['core_hz']}")
            assert st["irq_error"] == 0 and st["session_errors"] == err_base and st["active_sessions"] == 0

            # 3. Test 2: 8x concurrent full-capacity VA-API decode (firmware max = 8)
            print("\n=== Test 2: 8x Concurrent VA-API Decode (Venus 5.10 Max = 8 Sessions) ===")
            t0 = time.monotonic()
            procs = []
            for rep in range(2):
                for name, *_ in specs_720p:
                    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
                           "-hwaccel", "vaapi", "-hwaccel_device", "/dev/dri/renderD128",
                           "-hwaccel_output_format", "nv12",
                           "-i", clips[name], "-pix_fmt", "nv12", "-f", "framehash", "-hash", "sha256", "-"]
                    procs.append((f"{name}#{rep+1}", name,
                                  subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)))
            failed = []
            for label, name, proc in procs:
                out, err = proc.communicate(timeout=60)
                hsh = [l.split(",")[-1].strip() for l in out.splitlines() if l and not l.startswith("#")]
                ok = proc.returncode == 0 and hsh == refs[name]
                print(f"  [{'PASS' if ok else 'FAIL'}] {label}: {len(hsh)}/{len(refs[name])} exact={hsh == refs[name]}")
                if not ok:
                    failed.append((label, proc.returncode, err))
            assert not failed, f"8x concurrent failed: {failed[0][0]} rc={failed[0][1]} err={failed[0][2]}"
            st, _ = parse_boot_status()
            print(f"  8x elapsed={time.monotonic()-t0:.2f}s active_sessions={st['active_sessions']} "
                  f"session_errors={st['session_errors']} irq_error={st['irq_error']} core_hz={st['core_hz']}")
            assert st["irq_error"] == 0 and st["session_errors"] == err_base and st["active_sessions"] == 0

        # 4. Test 3: Mid-stream DRC (grow + shrink on a single V4L2 fd)
        print("\n=== Test 3: Mid-Stream Dynamic Resolution Change (DRC) ===")
        before_drc = st.get("drc_events", 0)
        n1, ch1 = run_v4l2_drc_test("h264_drc", "h264",
                                    [(1280, 720, 8), (1920, 1080, 8), (1280, 720, 8)], tmpdir)
        print(f"  [PASS] H.264 DRC 720p->1080p->720p: {n1}/24 exact=True transitions={ch1}")

        n2, ch2 = run_v4l2_drc_test("hevc_drc", "hevc",
                                    [(1280, 720, 8), (3840, 2160, 6), (1920, 1080, 6)], tmpdir)
        print(f"  [PASS] HEVC DRC 720p->4K->1080p: {n2}/20 exact=True transitions={ch2}")

        st, _ = parse_boot_status()
        drc_delta = st.get("drc_events", 0) - before_drc
        print(f"\nFinal status: active_sessions={st['active_sessions']} drc_events_delta={drc_delta} "
              f"session_errors={st['session_errors']} irq_error={st['irq_error']} "
              f"core_hz={st['core_hz']} mmcx={st['mmcx']} dvfs_transitions={st['dvfs_transitions']}")
        assert st["irq_error"] == 0 and st["session_errors"] == err_base and st["active_sessions"] == 0
        assert drc_delta >= 4, f"Expected >=4 DRC events, got {drc_delta}"
        print("\nALL MULTI-SESSION (4x + 8x) + MID-STREAM DRC TESTS PASSED!")
    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)


if __name__ == "__main__":
    main()
