"""Client for the opt-in live ORL viewer command bridge.

The live client is deliberately separate from :class:`Session`. ``Session``
owns a local headless document; ``LiveSession`` sends semantic commands to an
already-running ``orl_viewer`` process.
"""

from __future__ import annotations

import json
import socket
import struct
from typing import Any


class LiveControlError(RuntimeError):
    """A structured error returned by the running viewer."""

    def __init__(self, code: str, message: str, response: dict[str, Any]):
        super().__init__(f"{code}: {message}")
        self.code = code
        self.message = message
        self.response = response


class LiveConflictError(LiveControlError):
    """The caller's epoch or revision is stale."""


class LiveSession:
    """Connection-oriented client for a running ORL GUI."""

    def __init__(
        self,
        host: str,
        port: int,
        token: str,
        *,
        timeout: float = 10.0,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.token = token
        self.timeout = timeout
        self.schema_version: int | None = None
        self.epoch: int | None = None
        self.revision: int | None = None
        self._next_id = 1
        self._socket: socket.socket | None = None

    def connect(self) -> "LiveSession":
        if self._socket is None:
            self._socket = socket.create_connection(
                (self.host, self.port), self.timeout
            )
            self._socket.settimeout(self.timeout)
        return self

    @classmethod
    def from_endpoint_file(
        cls,
        path: str,
        *,
        timeout: float = 10.0,
    ) -> "LiveSession":
        with open(path, encoding="utf-8") as endpoint_file:
            endpoint = json.load(endpoint_file)
        return cls(
            str(endpoint["host"]),
            int(endpoint["port"]),
            str(endpoint["token"]),
            timeout=timeout,
        )

    def close(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            finally:
                self._socket = None

    def __enter__(self) -> "LiveSession":
        return self.connect()

    def __exit__(self, *_: object) -> None:
        self.close()

    def command(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        expected_epoch: int | None = None,
        expected_revision: int | None = None,
    ) -> Any:
        connection = self.connect()
        request: dict[str, Any] = {
            "id": self._next_id,
            "token": self.token,
            "method": method,
            "params": params or {},
        }
        self._next_id += 1
        if expected_epoch is not None:
            request["expected_epoch"] = expected_epoch
        if expected_revision is not None:
            request["expected_revision"] = expected_revision

        payload = json.dumps(
            request, separators=(",", ":"), ensure_ascii=False
        ).encode("utf-8")
        connection.sendall(struct.pack("!I", len(payload)) + payload)

        header = _receive_exact(connection, 4)
        (size,) = struct.unpack("!I", header)
        if size == 0 or size > 1024 * 1024:
            raise RuntimeError("Invalid live-control response size")
        response = json.loads(
            _receive_exact(connection, size).decode("utf-8")
        )
        self.schema_version = response.get("schema_version")
        self.epoch = response.get("epoch")
        self.revision = response.get("revision")
        if not response.get("ok", False):
            error = response.get("error", {})
            code = error.get("code", "remote_error")
            message = error.get("message", "Live-control request failed")
            error_type = (
                LiveConflictError if code == "conflict"
                else LiveControlError
            )
            raise error_type(code, message, response)
        return response.get("result", {})

    def _mutate(self, method: str, params: dict[str, Any] | None = None) -> Any:
        return self.command(
            method,
            params,
            expected_epoch=self.epoch,
            expected_revision=self.revision,
        )

    def get_session_info(self) -> dict[str, Any]:
        return self.command("get_session_info")

    def get_scene_snapshot(self, *, include_data: bool = False) -> dict[str, Any]:
        return dict(self.command(
            "get_scene_snapshot", {"include_data": include_data}
        ))

    def list_components(
        self,
        kind: str = "",
        *,
        include_data: bool = False,
    ) -> list[dict[str, Any]]:
        params: dict[str, Any] = {"include_data": include_data}
        if kind:
            params["kind"] = kind
        result = self.command("list_components", params)
        return list(result.get("components", []))

    def get_component(
        self,
        name: str,
        *,
        include_data: bool = False,
    ) -> dict[str, Any]:
        return dict(self.command(
            "get_component",
            {"name": name, "include_data": include_data},
        ))

    def get_selection(self) -> list[dict[str, Any]]:
        result = self.command("get_selection")
        return list(result.get("selection", []))

    def get_roles(self) -> list[dict[str, Any]]:
        result = self.command("get_roles")
        return list(result.get("roles", []))

    def get_scene_meshes(
        self,
        *,
        include_data: bool = False,
    ) -> list[dict[str, Any]]:
        result = self.command(
            "get_scene_meshes", {"include_data": include_data}
        )
        return list(result.get("meshes", []))

    def get_scene_objects(self) -> list[dict[str, Any]]:
        result = self.command("get_scene_objects")
        return list(result.get("objects", []))

    def get_graph(self, stage: str = "") -> list[dict[str, Any]]:
        params = {"stage": stage} if stage else {}
        result = self.command("get_graph", params)
        return list(result.get("graphs", []))

    def get_input_mappings(self) -> list[dict[str, Any]]:
        result = self.command("get_input_mappings")
        return list(result.get("mappings", []))

    def new_project(self) -> None:
        self._mutate("new_project")

    def save(self, path: str) -> None:
        self._mutate("save", {"path": path})

    def load(self, path: str) -> None:
        self._mutate("load", {"path": path})

    def create_joint(
        self,
        name: str | None = None,
        translation: tuple[float, float, float] | list[float] = (0, 0, 0),
        *,
        parent: str | None = None,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {"translation": list(translation)}
        if name is not None:
            params["name"] = name
        if parent is not None:
            params["parent"] = parent
        return dict(self._mutate("create_joint", params))

    def create_locator(
        self,
        name: str | None = None,
        translation: tuple[float, float, float] | list[float] = (0, 0, 0),
    ) -> dict[str, Any]:
        params: dict[str, Any] = {"translation": list(translation)}
        if name is not None:
            params["name"] = name
        return dict(self._mutate("create_locator", params))

    def create_controller(
        self,
        name: str | None = None,
        translation: tuple[float, float, float] | list[float] = (0, 0, 0),
        *,
        shape: str = "circle",
    ) -> dict[str, Any]:
        params: dict[str, Any] = {
            "translation": list(translation),
            "shape": shape,
        }
        if name is not None:
            params["name"] = name
        return dict(self._mutate("create_controller", params))

    def select(self, names: str | list[str], *, add: bool = False) -> None:
        values = [names] if isinstance(names, str) else names
        self._mutate("select", {"names": values, "add": add})

    def set_parent(
        self,
        child: str,
        parent: str | None,
        *,
        maintain_world: bool = True,
    ) -> None:
        self._mutate(
            "set_parent",
            {
                "child": child,
                "parent": parent,
                "maintain_world": maintain_world,
            },
        )

    def set_transform(
        self,
        name: str,
        translation: tuple[float, float, float] | list[float],
    ) -> None:
        self._mutate(
            "set_transform",
            {"name": name, "translation": list(translation)},
        )

    def create_ik(self, end_joint: str) -> dict[str, Any]:
        return dict(self._mutate("create_ik", {"end_joint": end_joint}))

    def mirror(self, axis: str) -> None:
        self._mutate("mirror", {"axis": axis})

    def delete(self, names: str | list[str]) -> None:
        values = [names] if isinstance(names, str) else names
        self._mutate("delete", {"names": values})


def _receive_exact(connection: socket.socket, size: int) -> bytes:
    chunks: list[bytes] = []
    remaining = size
    while remaining:
        chunk = connection.recv(remaining)
        if not chunk:
            raise ConnectionError("Live-control connection closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def connect(
    host: str,
    port: int,
    token: str,
    *,
    timeout: float = 10.0,
) -> LiveSession:
    """Create and connect a :class:`LiveSession` to the running GUI."""

    return LiveSession(host, port, token, timeout=timeout).connect()
