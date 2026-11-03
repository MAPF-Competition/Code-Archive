#!/usr/bin/env python3
"""
Minimal HTTP static-file server with HTTP Range support.

`python -m http.server` returns full body on Range request (ignores header).
For viewer_lazy.html we need 206 partial content (70 KB per tick).

POST /save?path=gg_viz/**.flow записывает тело запроса в файл (для
gg_editor.html: сохранение ручной раскраски без скачивания).

Usage:
  python3 scripts/serve_viewer.py [port] [--directory DIR]
"""
from __future__ import annotations

import argparse
import os
import sys
import mimetypes
from http.server import HTTPServer, SimpleHTTPRequestHandler
from urllib.parse import urlparse, parse_qs


class RangeHandler(SimpleHTTPRequestHandler):
    def send_head(self):
        path = self.translate_path(self.path)
        if os.path.isdir(path):
            return super().send_head()
        try:
            f = open(path, 'rb')
        except OSError:
            self.send_error(404, 'File not found')
            return None
        try:
            st = os.fstat(f.fileno())
        except OSError:
            f.close()
            self.send_error(500, 'stat failed')
            return None
        size = st.st_size
        ctype = mimetypes.guess_type(path)[0] or 'application/octet-stream'

        range_hdr = self.headers.get('Range')
        if range_hdr and range_hdr.startswith('bytes='):
            try:
                spec = range_hdr[len('bytes='):].split(',')[0]
                start_s, _, end_s = spec.partition('-')
                start = int(start_s) if start_s else None
                end = int(end_s) if end_s else None
                if start is None and end is not None:
                    start = max(0, size - end)
                    end = size - 1
                elif end is None:
                    end = size - 1
                if start is None or start >= size or end >= size or start > end:
                    raise ValueError('out of range')
                length = end - start + 1
                f.seek(start)
                self.send_response(206)
                self.send_header('Content-Type', ctype)
                self.send_header('Accept-Ranges', 'bytes')
                self.send_header('Content-Length', str(length))
                self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                # Serve only the requested slice.
                # Wrap so that copyfile (in caller) sends only `length` bytes.
                return _BoundedReader(f, length)
            except (ValueError, IndexError):
                f.close()
                self.send_response(416)
                self.send_header('Content-Range', f'bytes */{size}')
                self.end_headers()
                return None
        # Full body fallback.
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('Content-Length', str(size))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        return f

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path != '/save':
            self.send_error(404, 'only /save')
            return
        rel = (parse_qs(parsed.query).get('path') or [''])[0]
        rel = os.path.normpath(rel).lstrip('/')
        if not rel.startswith('gg_viz') or not rel.endswith('.flow') or '..' in rel:
            self.send_error(403, 'path must be gg_viz/**.flow')
            return
        length = int(self.headers.get('Content-Length') or 0)
        if length <= 0 or length > 64 * 1024 * 1024:
            self.send_error(400, 'bad length')
            return
        data = self.rfile.read(length)
        os.makedirs(os.path.dirname(rel), exist_ok=True)
        with open(rel, 'wb') as handle:
            handle.write(data)
        body = rel.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/plain')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        # Quiet — print only errors via log_error (default).
        if args and args[1].startswith(('4', '5')):
            sys.stderr.write('%s - - %s\n' % (self.address_string(), fmt % args))


class _BoundedReader:
    """File-like with bounded read so SimpleHTTPRequestHandler.copyfile stops at length."""
    def __init__(self, f, length):
        self._f = f
        self._left = length

    def read(self, n=-1):
        if self._left <= 0:
            return b''
        if n is None or n < 0 or n > self._left:
            n = self._left
        data = self._f.read(n)
        self._left -= len(data)
        return data

    def close(self):
        try:
            self._f.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('port', nargs='?', type=int, default=8766)
    ap.add_argument('--directory', default='.')
    args = ap.parse_args()

    os.chdir(args.directory)
    addr = ('127.0.0.1', args.port)
    srv = HTTPServer(addr, RangeHandler)
    print(f'Serving {os.getcwd()} on http://{addr[0]}:{addr[1]} (Range-aware)',
          file=sys.stderr)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
