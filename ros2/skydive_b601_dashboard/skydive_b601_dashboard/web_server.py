"""Serve the dashboard's static files (share/skydive_b601_dashboard/web) over HTTP.

The page then talks to rosbridge (WebSocket) and web_video_server (camera
streams) on the same host. Not a ROS node: plain Python, started by the launch.
It also serves config.json, the launch's choices the page needs:
{"control_mode": "easy" | "traditional"}.

    web_server --port 9080 --control-mode easy
"""

from __future__ import annotations

import argparse
import functools
import json
import signal
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

CONTROL_MODES = ("easy", "traditional")


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, page_config: dict | None = None, **kwargs) -> None:
        self.page_config = page_config or {}
        super().__init__(*args, **kwargs)

    def do_GET(self) -> None:  # noqa: N802 - the base class's name
        if self.path.split("?")[0] == "/config.json":
            body = json.dumps(self.page_config).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        super().do_GET()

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
    parser.add_argument(
        "--control-mode",
        choices=CONTROL_MODES,
        default="easy",
        help="the page's jog buttons: easy (relative to the arm) or traditional (base axes)",
    )
    args, _ros_args = parser.parse_known_args(argv)  # ignore --ros-args from the launch
    root = args.root or web_root()
    page_config = {"control_mode": args.control_mode}
    handler = functools.partial(Handler, directory=str(root), page_config=page_config)
    server = ThreadingHTTPServer((args.address, args.port), handler)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    print(
        f"dashboard on http://{args.address or '0.0.0.0'}:{args.port}/ ({root}), "
        f"{args.control_mode} control",
        flush=True,
    )
    try:
        server.serve_forever()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
