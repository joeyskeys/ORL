# orlviewer headless Python bindings

Nanobind module that exposes renderer-independent authoring ops as a
scriptable `Session`. It does not create a viewer or native window. ORL/glm
core types stay internal; scripts pass Python `float` / `list` / `tuple`.

## Configure

```bash
cmake -S . -B build \
  -DORL_BUILD_VIEWER=OFF \
  -DORL_BUILD_RHI_ADAPTERS=OFF \
  -DORL_BUILD_HEADLESS=ON \
  -DORL_BUILD_PYTHON_BINDINGS=ON \
  -DPython_ROOT_DIR=/path/to/conda/envs/py311 \
  -DPython_EXECUTABLE=/path/to/conda/envs/py311/python \
  -DORL_NANOBIND_DIR=/path/to/nanobind \
  -DORL_PYTHON_DLL_DIRS=/path/to/runtime/libs
```

`ORL_NANOBIND_DIR` and `ORL_PYTHON_DLL_DIRS` are optional; the latter is
especially useful for Windows Debug builds.

Useful cache variables:

| Variable | Purpose |
|---|---|
| `ORL_BUILD_PYTHON_BINDINGS` | Enable the binding target |
| `Python_ROOT_DIR` / `ORL_PYTHON_ROOT` | Conda/env prefix |
| `ORL_NANOBIND_DIR` / `ORL_NANOBIND_ROOT` | nanobind cmake dir or source tree |
| `ORL_PYTHON_DLL_DIRS` | Extra Windows DLL dirs (semicolon-separated) |

For a Windows Debug build using vcpkg and conda, for example:

```powershell
-DORL_PYTHON_DLL_DIRS="E:/vcpkg/installed/x64-windows/debug/bin;E:/vcpkg/installed/x64-windows/bin;E:/conda/envs/py311;E:/conda/envs/py311/Library/bin"
```

The value is written beside the package as `_dll_dirs.txt`; importing
`orlviewer` registers those directories before loading the native extension.

## Build

```bash
cmake --build build --target _orlviewer --config Release
```

The package is written to `build/python/orlviewer/`.

## Use

```python
import sys
sys.path.insert(0, r"E:\repo\ORL\build\python")

import orlviewer

s = orlviewer.Session()
s.new_project()
s.create_joint("root", (0, 0, 0))
s.create_joint("mid", [0, 1, 0], parent="root")
s.create_joint(name="end", x=0, y=2, z=0, parent="mid")
s.create_locator(1.0, 0.0, 0.0)
s.select(["root", "mid"])
s.mirror("x")
s.create_ik("end")
print(s.list("joint"))
```
