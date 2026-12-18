"""Tiny stand-in for `fastapi` used ONLY by the offline tests (FastAPI is a thin layer over Starlette).
On the Pi the real FastAPI is used."""
import inspect
from starlette.applications import Starlette


def _wrap(fn):
    takes_request = len(inspect.signature(fn).parameters) > 0
    if inspect.iscoroutinefunction(fn):
        async def handler(request):
            return await (fn(request) if takes_request else fn())
    else:
        async def handler(request):
            return fn(request) if takes_request else fn()
    return handler


class FastAPI(Starlette):
    def __init__(self, lifespan=None):
        super().__init__(lifespan=lifespan)

    def _route(self, path, methods):
        def deco(fn):
            self.router.add_route(path, _wrap(fn), methods=methods)
            return fn
        return deco

    def get(self, path):
        return self._route(path, ["GET"])

    def post(self, path):
        return self._route(path, ["POST"])

    def websocket(self, path):
        def deco(fn):
            self.router.add_websocket_route(path, fn)
            return fn
        return deco
