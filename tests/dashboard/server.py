from http.server import ThreadingHTTPServer


class LocalServer(ThreadingHTTPServer):
    # Each test owns a real server. Poll for shutdown promptly so cleanup
    # doesn't wait up to half a second after the last request.
    def serve_forever(self, poll_interval: float = 0.01) -> None:
        super().serve_forever(poll_interval)
