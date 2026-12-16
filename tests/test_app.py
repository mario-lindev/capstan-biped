import json
import re
import unittest
from pathlib import Path

from app import PUBLIC, app


def get(query="", path="/", **extra):
    seen = {}
    start = lambda status, headers: seen.update(status=status, headers=dict(headers))
    body = b"".join(app({"PATH_INFO": path, "QUERY_STRING": query, **extra}, start))
    return seen["status"], body, seen["headers"]


def simulate(query=""):
    status, body, _ = get(query, "/api/simulate")
    return status, json.loads(body)


class PageTests(unittest.TestCase):
    def test_page_and_everything_it_links_to(self):
        status, body, headers = get()
        self.assertEqual(status, "200 OK")
        self.assertIn("text/html", headers["Content-Type"])
        css = get(path="/site.css")[1].decode()
        links = re.findall(r'(?:src|href|poster)="(/[^"#]+)"', body.decode()) + re.findall(r"url\((/[^)]+)\)", css)
        self.assertGreater(len(links), 8)
        for link in links:
            self.assertEqual(get(path=link)[0], "200 OK", link)
        ids = set(re.findall(r'id="([^"]+)"', body.decode()))
        for anchor in re.findall(r'href="#([^"]+)"', body.decode()):
            self.assertIn(anchor, ids)

    def test_files_outside_public_are_not_served(self):
        for path in ("/x", "/../app.py", "/../../source/app.py", "//etc/passwd", "/media"):
            self.assertEqual(get(path=path)[0], "404 Not Found", path)

    def test_video_seeking(self):
        size = (PUBLIC / "site.css").stat().st_size
        status, body, headers = get(path="/site.css", HTTP_RANGE="bytes=10-19")
        self.assertEqual((status, len(body)), ("206 Partial Content", 10))
        self.assertEqual(headers["Content-Range"], f"bytes 10-19/{size}")
        self.assertEqual(len(get(path="/site.css", HTTP_RANGE="bytes=-5")[1]), 5)
        self.assertEqual(get(path="/site.css", HTTP_RANGE=f"bytes={size}-")[0], "416 Range Not Satisfiable")


class SimulatorTests(unittest.TestCase):
    def test_default_stays_taut(self):
        status, result = simulate()
        self.assertEqual((status, result["state"]), ("200 OK", "taut"))
        self.assertEqual(len(result["time"]), len(result["tight"]))
        self.assertLess(len(json.dumps(result)), 60_000)

    def test_each_failure_is_named(self):
        self.assertEqual(simulate("pretension=60&load=12")[1]["state"], "slack")
        self.assertEqual(simulate("pretension=60&load=6&ends=free")[1]["state"], "slips")
        self.assertEqual(simulate("frequency=1.5&amplitude=1&load=14&pretension=300")[1]["state"], "overloaded")

    def test_bad_input(self):
        for query in ("frequency=x", "pretension=9999", "ends=%3Cscript%3E", "amplitude=nan", "load=-1"):
            status, result = simulate(query)
            self.assertEqual(status, "400 Bad Request")
            self.assertNotIn("<script>", result["error"])


if __name__ == "__main__":
    unittest.main()
