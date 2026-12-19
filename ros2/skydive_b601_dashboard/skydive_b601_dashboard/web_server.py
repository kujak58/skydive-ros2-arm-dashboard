"""Serve the dashboard's static files (share/skydive_b601_dashboard/web) over HTTP.

The page then talks to rosbridge (WebSocket) and web_video_server (camera
streams) on the same host. Not a ROS node: plain Python, started by the launch.

    web_server --port 9080
"""

from __future__ import annotations

import argparse
import functools
import signal
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


class Handler(SimpleHTTPRequestHandler):
    def end_headers(self) -> None:
        # The page changes with every build: never serve a stale copy
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, format, *args) -> None:  # noqa: A002 - the base class's name
        pass  # one line per file request would drown the launch log


def web_root() -> Path:
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("skydive_b601_dashboard")) / "web"


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--port", type=int, default=9080)
    parser.add_argument("--address", default="")
    parser.add_argument("--root", type=Path, default=None, help="default: the package's web/")
    args, _ros_args = parser.parse_known_args(argv)  # ignore --ros-args from the launch
    root = args.root or web_root()
    handler = functools.partial(Handler, directory=str(root))
    server = ThreadingHTTPServer((args.address, args.port), handler)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    print(f"dashboard on http://{args.address or '0.0.0.0'}:{args.port}/ ({root})", flush=True)
    try:
        server.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
