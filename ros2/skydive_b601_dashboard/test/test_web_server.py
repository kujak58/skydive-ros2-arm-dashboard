"""The dashboard's web server: the page's files, and config.json from the launch."""

import functools
import json
import threading
import urllib.request
from http.server import ThreadingHTTPServer

import pytest
from skydive_b601_dashboard.web_server import Handler


@pytest.fixture
def server(tmp_path):
    (tmp_path / "index.html").write_text("<!doctype html>page")
    handler = functools.partial(
        Handler, directory=str(tmp_path), page_config={"control_mode": "traditional"}
    )
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    yield f"http://127.0.0.1:{httpd.server_address[1]}"
    httpd.shutdown()
    httpd.server_close()


def test_config_json_tells_the_page_the_control_mode(server):
    with urllib.request.urlopen(f"{server}/config.json?t=1") as response:
        assert response.headers["Content-Type"] == "application/json"
        assert response.headers["Cache-Control"] == "no-store"
        assert json.loads(response.read()) == {"control_mode": "traditional"}
    with urllib.request.urlopen(f"{server}/index.html") as response:
        assert response.read() == b"<!doctype html>page"
