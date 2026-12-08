import argparse
import mimetypes
from pathlib import Path
from urllib.parse import urlsplit, unquote
import os
from web_server import Handler, sim

class ProductionHandler(Handler):
    def do_GET(self):
        # ME696 v3.6 measurement assets
        request_path = unquote(urlsplit(self.path).path)

        if request_path.startswith("/assets/measurements/"):
            root = (
                Path(__file__).resolve().parent.parent
                / "05_Website/site/assets/measurements"
            ).resolve()

            relative = request_path[len("/assets/measurements/"):]
            target = (root / relative).resolve()

            if not target.is_relative_to(root):
                return self.send_error(403)

            if not target.is_file():
                return self.send_error(404)

            content_type = (
                mimetypes.guess_type(str(target))[0]
                or "application/octet-stream"
            )

            with target.open("rb") as stream:
                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.send_header(
                    "Content-Length", str(target.stat().st_size)
                )
                self.end_headers()
                shutil_copy = __import__("shutil").copyfileobj
                shutil_copy(stream, self.wfile)

            return

        if self.path == "/api/health":
            return self.reply({
                "status": "ok",
                "project": "ME696",
                "version": "3.1"
            })
        return super().do_GET()

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    port = int(os.environ.get("PORT", "8765"))

    print(
        f"ME696 website: http://{args.host}:{port}",
        flush=True
    )

    sim.ThreadingHTTPServer(
        (args.host, port),
        ProductionHandler
    ).serve_forever()
