#!/usr/bin/env python3
"""Fetch the parts of the ColoRadar dataset that DBE-Radar needs.

The per-sequence archives ("kitti" folder of the public share linked from
https://arpg.colorado.edu/coloradar/) are 4 to 6 GB each and mostly hold the
cascade radar, heatmaps and lidar. This script reads the central directory of
the remote zip and downloads only the chosen folders with HTTP range requests.
Every sequence is fetched complete (all frames), never cut. No account needed.

usage: fetch_data.py <dataset dir> [--lidar] [--sequences a b ...]
"""
import argparse
import http.cookiejar
import io
import os
import struct
import sys
import time
import urllib.parse
import urllib.request
import zipfile
import zlib

HOST = "https://o365coloradoedu-my.sharepoint.com"
USER = "/personal/chhe5305_colorado_edu"
SHARE = (HOST + "/:f:/g" + USER +
         "/Em9OXSOuarJCnm2Oyfr_6XgBtgLbtFuUOmjKKHSD-h5q_w?e=zHt1st")
ROOT = USER + "/Documents/ColoRadar/"
SEQUENCES = [
    "12_21_2020_ec_hallways_run0",
    "2_28_2021_outdoors_run0",
    "2_24_2021_aspen_run11",
    "2_23_2021_edgar_army_run2",
]
FOLDERS = ["imu/", "groundtruth/", "vicon/", "single_chip/adc_samples/",
           "single_chip/pointclouds/"]
CHUNK = 16 << 20


class Share:
    """Anonymous session on the public share."""

    def __init__(self):
        self.opener = None
        self.login()

    def login(self):
        jar = http.cookiejar.CookieJar()
        self.opener = urllib.request.build_opener(
            urllib.request.HTTPCookieProcessor(jar))
        self.opener.addheaders = [("User-Agent", "Mozilla/5.0")]
        self.opener.open(SHARE, timeout=60).read()

    def get(self, path, start=None, end=None):
        url = (HOST + USER + "/_layouts/15/download.aspx?SourceUrl=" +
               urllib.parse.quote(ROOT + path))
        headers = {}
        if start is not None:
            headers["Range"] = "bytes=%d-%d" % (start, end)
        for attempt in range(8):
            try:
                req = urllib.request.Request(url, headers=headers)
                with self.opener.open(req, timeout=120) as resp:
                    data = resp.read()
                    size = resp.headers.get("Content-Range", "/0")
                if start is not None and len(data) != end - start + 1:
                    raise OSError("short read")
                return data, int(size.split("/")[1])
            except OSError as err:
                print("  retry %d: %s" % (attempt + 1, err), flush=True)
                time.sleep(5 * (attempt + 1))
                self.login()
        sys.exit("download failed: " + path)


class RemoteFile(io.RawIOBase):
    """Seekable read-only view of a remote file, for zipfile."""

    def __init__(self, share, path):
        super().__init__()
        self.share, self.path, self.pos = share, path, 0
        self.size = share.get(path, 0, 0)[1]

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = [0, self.pos, self.size][whence] + offset
        return self.pos

    def readinto(self, buf):
        end = min(self.size, self.pos + len(buf))
        if end <= self.pos:
            return 0
        data = self.share.get(self.path, self.pos, end - 1)[0]
        buf[:len(data)] = data
        self.pos += len(data)
        return len(data)


def safe_target(out, name):
    target = os.path.realpath(os.path.join(out, name))
    if not target.startswith(os.path.realpath(out) + os.sep):
        sys.exit("unsafe path in archive: " + name)
    return target


def unpack(info, blob, target):
    """Write one member, given the bytes from its local header on."""
    nlen, xlen = struct.unpack("<HH", blob[26:30])
    body = blob[30 + nlen + xlen:][:info.compress_size]
    if info.compress_type == zipfile.ZIP_DEFLATED:
        body = zlib.decompress(body, -15)
    if len(body) != info.file_size or zlib.crc32(body) != info.CRC:
        sys.exit("CRC error: " + info.filename)
    os.makedirs(os.path.dirname(target), exist_ok=True)
    with open(target + ".part", "wb") as out:
        out.write(body)
    os.replace(target + ".part", target)


def fetch_sequence(share, seq, out, folders):
    remote = RemoteFile(share, "kitti/%s.zip" % seq)
    with zipfile.ZipFile(io.BufferedReader(remote, 1 << 20)) as arc:
        infos = sorted(arc.infolist(), key=lambda i: i.header_offset)
        limit = arc.start_dir
    ends = [i.header_offset for i in infos[1:]] + [limit]
    todo = []
    for info, end in zip(infos, ends):
        rel = info.filename[len(seq) + 1:]
        if info.is_dir() or not any(rel.startswith(f) for f in folders):
            continue
        target = safe_target(out, info.filename)
        if (os.path.exists(target) and
                os.path.getsize(target) == info.file_size):
            continue
        todo.append((info, end, target))
    total = sum(end - info.header_offset for info, end, _ in todo)
    print("%s: %d files to fetch, %.0f MB" % (seq, len(todo), total / 1e6),
          flush=True)
    # group neighbouring members into requests of about CHUNK bytes
    group = []
    for item in todo + [None]:
        if group and (item is None or
                      item[0].header_offset != group[-1][1] or
                      item[1] - group[0][0].header_offset > CHUNK):
            start = group[0][0].header_offset
            data = share.get(remote.path, start, group[-1][1] - 1)[0]
            for info, _, target in group:
                unpack(info, data[info.header_offset - start:], target)
            group = []
        if item is not None:
            group.append(item)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out")
    parser.add_argument("--lidar", action="store_true",
                        help="also fetch the lidar scans (3.2 GB more)")
    parser.add_argument("--sequences", nargs="+", default=SEQUENCES)
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    share = Share()
    with zipfile.ZipFile(io.BytesIO(share.get("utils/calib.zip")[0])) as arc:
        for info in arc.infolist():
            if not info.is_dir():
                target = safe_target(args.out, info.filename)
                os.makedirs(os.path.dirname(target), exist_ok=True)
                with open(target, "wb") as out:
                    out.write(arc.read(info))
    folders = FOLDERS + (["lidar/"] if args.lidar else [])
    for seq in args.sequences:
        fetch_sequence(share, seq, args.out, folders)
    print("done", flush=True)


if __name__ == "__main__":
    main()
