#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Stephen Cox
# SPDX-License-Identifier: Apache-2.0
"""Bundle the web UI into one gzipped HTML file for the firmware image.

usage: build_web.py <shell.html> <out.html.gz> [out.html]

Resolves include markers, relative to the including file:
    <!--@include path-->     /*@include path*/     //@include path   (on a line of its own)
Each source file's leading indentation is dropped, blank lines are removed,
and the result is gzipped deterministically (mtime 0), so an unchanged UI
gives an identical image. Run by main/CMakeLists.txt on every build that
touches main/www/src; the optional plain output is for inspection.
"""
import gzip
import os
import re
import sys

MARKER = re.compile(r'^\s*(?:<!--@include\s+(\S+?)\s*-->|/\*@include\s+(\S+?)\s*\*/|//@include\s+(\S+))\s*$')


def expand(path, seen=()):
    if path in seen:
        raise SystemExit(f"include loop: {' -> '.join(seen + (path,))}")
    out = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            m = MARKER.match(line)
            if m:
                inc = next(g for g in m.groups() if g)
                out.append(expand(os.path.join(os.path.dirname(path), inc), seen + (path,)))
                continue
            stripped = line.strip()
            if stripped:
                out.append(stripped + '\n')
    return ''.join(out)


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    html = expand(sys.argv[1]).encode('utf-8')
    with open(sys.argv[2], 'wb') as f:
        f.write(gzip.compress(html, compresslevel=9, mtime=0))
    if len(sys.argv) > 3:
        with open(sys.argv[3], 'wb') as f:
            f.write(html)
    print(f"web UI: {len(html)} bytes, {os.path.getsize(sys.argv[2])} gzipped")


if __name__ == '__main__':
    main()
