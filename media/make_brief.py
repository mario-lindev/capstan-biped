"""Print media/brief.html to media/16_brief.pdf with headless Chrome. Run: python media/make_brief.py"""
import os
import shutil
import subprocess
import threading
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).parents[1]
MAC = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
CHROME = os.environ.get("CHROME") or next((p for p in map(shutil.which, ("google-chrome", "chromium", "chrome")) if p), MAC)


class Files(SimpleHTTPRequestHandler):
    def translate_path(self, path):
        folder = {"/brief": ROOT / "media", "/fonts": ROOT / "public" / "fonts"}.get(os.path.dirname(path), ROOT / "media")
        return str(folder / os.path.basename(path))

    def log_message(self, *_):
        pass


server = ThreadingHTTPServer(("127.0.0.1", 0), partial(Files))
threading.Thread(target=server.serve_forever, daemon=True).start()
subprocess.run([CHROME, "--headless=new", "--no-pdf-header-footer", "--virtual-time-budget=10000", f"--print-to-pdf={ROOT / 'media' / '16_brief.pdf'}",
                f"http://127.0.0.1:{server.server_port}/brief.html"], check=True, stderr=subprocess.DEVNULL)
server.shutdown()
