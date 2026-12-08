"""Cooperative shutdown for the single-threaded ROS adapters."""

from contextlib import contextmanager
import signal


@contextmanager
def shutdown_request():
    """Let SIGINT and SIGTERM stop the executor without interrupting teardown."""
    stopped = False

    def request_shutdown(signum, frame):
        nonlocal stopped
        stopped = True

    previous = {sig: signal.signal(sig, request_shutdown) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield lambda: stopped
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
