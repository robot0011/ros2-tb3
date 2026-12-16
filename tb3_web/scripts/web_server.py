#!/usr/bin/env python3
"""Serve the built TB3 web dashboard on the local network interface."""

import argparse
import functools
import http.server
import os
import sys


class DashboardHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def log_message(self, fmt, *args):
        # Keep the ROS launch terminal quiet for every asset request.
        if args and str(args[0]).startswith(('4', '5')):
            super().log_message(fmt, *args)


class ReusableThreadingHTTPServer(http.server.ThreadingHTTPServer):
    allow_reuse_address = True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, help='directory to serve')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8000)
    args = parser.parse_args(argv)

    directory = os.path.abspath(args.directory)
    if not os.path.isfile(os.path.join(directory, 'index.html')):
        print(
            f'web_server: {directory}/index.html not found; rebuild the dashboard',
            file=sys.stderr,
            flush=True,
        )
        return 1

    handler = functools.partial(DashboardHandler, directory=directory)
    server = ReusableThreadingHTTPServer((args.host, args.port), handler)
    print(
        f'tb3_web dashboard: http://{args.host}:{args.port} '
        f'(serving {directory})',
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
