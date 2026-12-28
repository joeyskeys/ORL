"""Client for the opt-in live ORL viewer command bridge.

The live client is deliberately separate from :class:`Session`. ``Session``
owns a local headless document; ``LiveSession`` sends semantic commands to an
already-running ``orl_viewer`` process.
"""

from __future__ import annotations

import json
import socket
import struct
from collections.abc import Sequence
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
        # ``connect`` returns this LiveSession for fluent/context-manager
        # use. The framed transport itself is stored in ``_socket``.
        self.connect()
        connection = self._socket
        if connection is None:
            raise ConnectionError("Live-control socket is not connected")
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

    def get_scene_object(self, object: str | int) -> dict[str, Any]:
        return dict(self.command(
            "get_scene_object", {"object": object}
        ))

    def get_graph(self, stage: str = "") -> list[dict[str, Any]]:
        params = {"stage": stage} if stage else {}
        result = self.command("get_graph", params)
        return list(result.get("graphs", []))

    def get_graph_definitions(
        self,
        stage: str = "",
        *,
        include_hidden: bool = False,
    ) -> list[dict[str, Any]]:
        result = self.command(
            "get_graph_definitions",
            {"stage": stage, "include_hidden": include_hidden},
        )
        return list(result.get("definitions", []))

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

    def attach_controller(self, controller: str, target: str) -> dict[str, Any]:
        return dict(self._mutate(
            "attach_controller",
            {"controller": controller, "target": target},
        ))

    def detach_controller(self, controller: str) -> dict[str, Any]:
        return dict(self._mutate(
            "detach_controller", {"controller": controller}
        ))

    def rename(self, name: str, new_name: str) -> dict[str, Any]:
        return dict(self._mutate(
            "rename", {"name": name, "new_name": new_name}
        ))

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
        translation: Sequence[float] | None = None,
        *,
        matrix: Sequence[Sequence[float]] | Sequence[float] | None = None,
    ) -> None:
        if translation is not None and matrix is not None:
            raise ValueError(
                "set_transform accepts either translation or matrix, not both"
            )
        if matrix is not None:
            self._mutate(
                "set_transform",
                {"name": name, "matrix": matrix},
            )
            return
        if translation is None:
            raise ValueError(
                "set_transform requires translation or matrix"
            )
        self._mutate(
            "set_transform",
            {"name": name, "translation": list(translation)},
        )

    def set_scene_object_transform(
        self,
        object: str | int,
        *,
        matrix: Sequence[Sequence[float]] | Sequence[float],
        local: bool = False,
    ) -> dict[str, Any]:
        return dict(self._mutate(
            "set_scene_object_transform",
            {
                "object": object,
                "local_matrix" if local else "world_matrix": matrix,
            },
        ))

    def set_scene_object_solver_participates(
        self,
        object: str | int,
        participates: bool = True,
    ) -> dict[str, Any]:
        return dict(self._mutate(
            "set_scene_object_solver_participates",
            {"object": object, "participates": participates},
        ))

    def set_scene_object_parent(
        self,
        child: str | int,
        parent: str | int | None = None,
        *,
        parent_kind: str = "world",
        local_offset: Sequence[Sequence[float]] | Sequence[float] | None = None,
        maintain_world: bool = True,
        inherit_translation: bool = True,
        inherit_rotation: bool = True,
        inherit_scale: bool = True,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {
            "child": child,
            "parent_kind": parent_kind,
            "maintain_world": maintain_world,
            "inherit_translation": inherit_translation,
            "inherit_rotation": inherit_rotation,
            "inherit_scale": inherit_scale,
        }
        if parent is not None:
            params["parent"] = parent
        if local_offset is not None:
            params["local_offset"] = local_offset
        return dict(self._mutate("set_scene_object_parent", params))

    def clear_scene_object_parent(
        self, object: str | int, *, maintain_world: bool = True
    ) -> dict[str, Any]:
        return dict(self._mutate(
            "clear_scene_object_parent",
            {"object": object, "maintain_world": maintain_world},
        ))

    def create_ik(self, end_joint: str) -> dict[str, Any]:
        return dict(self._mutate("create_ik", {"end_joint": end_joint}))

    def mirror(self, axis: str) -> None:
        self._mutate("mirror", {"axis": axis})

    def delete(self, names: str | list[str]) -> None:
        values = [names] if isinstance(names, str) else names
        self._mutate("delete", {"names": values})

    def break_mesh_batch(self, mesh: str) -> None:
        self._mutate("break_mesh_batch", {"mesh": mesh})

    def allow_mesh_batch(self, mesh: str) -> None:
        self._mutate("allow_mesh_batch", {"mesh": mesh})

    def rebuild_mesh_batches(self) -> None:
        self._mutate("rebuild_mesh_batches")

    def reset_graph(self, stage: str, *, module_id: str | None = None) -> None:
        params: dict[str, Any] = {"stage": stage}
        if module_id is not None:
            params["module_id"] = module_id
        self._mutate("reset_graph", params)

    def set_graph_metadata(
        self,
        stage: str,
        *,
        module_id: str | None = None,
        language_version: str | None = None,
        logical_abi_version: str | None = None,
    ) -> None:
        params: dict[str, Any] = {"stage": stage}
        for key, value in (
            ("module_id", module_id),
            ("language_version", language_version),
            ("logical_abi_version", logical_abi_version),
        ):
            if value is not None:
                params[key] = value
        self._mutate("set_graph_metadata", params)

    def create_graph_node(
        self,
        stage: str,
        definition: str,
        *,
        name: str | None = None,
        parameters: dict[str, Any] | None = None,
        execution_order: int | None = None,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {
            "stage": stage,
            "definition": definition,
        }
        if name is not None:
            params["name"] = name
        if parameters is not None:
            params["parameters"] = parameters
        if execution_order is not None:
            params["execution_order"] = execution_order
        return dict(self._mutate("create_graph_node", params))

    def delete_graph_node(self, stage: str, node: str) -> None:
        self._mutate("delete_graph_node", {"stage": stage, "node": node})

    def create_graph_input(
        self, stage: str, spec: dict[str, Any]
    ) -> None:
        self._mutate(
            "create_graph_input", {"stage": stage, "spec": spec}
        )

    def create_graph_output(
        self, stage: str, spec: dict[str, Any]
    ) -> None:
        self._mutate(
            "create_graph_output", {"stage": stage, "spec": spec}
        )

    def create_graph_resource(
        self, stage: str, spec: dict[str, Any]
    ) -> None:
        self._mutate(
            "create_graph_resource", {"stage": stage, "spec": spec}
        )

    def delete_graph_input(self, stage: str, input_id: str) -> None:
        self._mutate(
            "delete_graph_input", {"stage": stage, "input": input_id}
        )

    def delete_graph_output(self, stage: str, output_id: str) -> None:
        self._mutate(
            "delete_graph_output", {"stage": stage, "output": output_id}
        )

    def delete_graph_resource(self, stage: str, resource_id: str) -> None:
        self._mutate(
            "delete_graph_resource",
            {"stage": stage, "resource": resource_id},
        )

    def connect_graph(
        self, stage: str, spec: dict[str, Any]
    ) -> None:
        self._mutate("connect_graph", {"stage": stage, "spec": spec})

    def disconnect_graph(self, stage: str, connection_index: int) -> None:
        self._mutate(
            "disconnect_graph",
            {"stage": stage, "connection_index": connection_index},
        )

    def set_graph_node_parameter(
        self,
        stage: str,
        node: str,
        parameter: str,
        value: Any,
    ) -> None:
        self._mutate(
            "set_graph_node_parameter",
            {
                "stage": stage,
                "node": node,
                "parameter": parameter,
                "value": value,
            },
        )

    def delete_graph_node_parameter(
        self, stage: str, node: str, parameter: str
    ) -> None:
        self._mutate(
            "delete_graph_node_parameter",
            {"stage": stage, "node": node, "parameter": parameter},
        )

    def set_graph_parameter_mapping(
        self, stage: str, node: str, spec: dict[str, Any]
    ) -> None:
        self._mutate(
            "set_graph_parameter_mapping",
            {"stage": stage, "node": node, "spec": spec},
        )

    def delete_graph_parameter_mapping(
        self, stage: str, node: str, parameter: str
    ) -> None:
        self._mutate(
            "delete_graph_parameter_mapping",
            {"stage": stage, "node": node, "parameter": parameter},
        )

    def clear_graph_parameter_mappings(
        self, stage: str, node: str
    ) -> None:
        self._mutate(
            "clear_graph_parameter_mappings",
            {"stage": stage, "node": node},
        )

    def map_graph_input(self, graph_input: str, scene_input: str) -> None:
        self._mutate(
            "map_graph_input",
            {"graph_input": graph_input, "scene_input": scene_input},
        )

    def map_graph_input_by_binding(
        self, graph_binding: str, scene_binding: str
    ) -> None:
        self._mutate(
            "map_graph_input_by_binding",
            {
                "graph_binding": graph_binding,
                "scene_binding": scene_binding,
            },
        )

    def unmap_graph_input(self, graph_input: str) -> None:
        self._mutate(
            "unmap_graph_input", {"graph_input": graph_input}
        )

    def clear_graph_input_mappings(self) -> None:
        self._mutate("clear_graph_input_mappings")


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
