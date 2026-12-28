# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Embed Warp kernels for the configured GPU architectures for the dual-arm runtime; no robot tensors are baked in."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import warp as wp

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kernels"))
from lm import create_lm_update_kernels, create_lm_warp_kernel


def register(_name, **options):
    return wp.kernel(module="unique", **options)


def main(output, architectures):
    wp.init()
    # Capacity, not a model-specific mapping. Smaller selections use zero-padded columns.
    joints, tools = 16, 2
    lm = create_lm_warp_kernel(joints, joints + 6 * tools, register)
    update, finish = create_lm_update_kernels(joints, tools, register)
    definitions = [f"constexpr int capacity = {joints}, max_tools = {tools};"]
    definitions += ["struct Image { const unsigned char* data; size_t size; const char* symbol; int shared; };",
                    "struct Kernels { Image lm, update, finish; };"]
    selectors = []
    for arch in sorted({int(value.split("-")[0]) for value in architectures}):
        images = []
        for name, kernel in (("lm", lm), ("update", update), ("finish", finish)):
            kernel.module.options.update(block_dim=32, enable_mathdx_solver=False, enable_mathdx_gemm=False)
            with TemporaryDirectory() as build:
                wp.compile_aot_module(kernel.module, arch=arch, module_dir=build, use_ptx=False, strip_hash=True)
                blob = next(Path(build).glob("*.cubin")).read_bytes()
                meta = json.loads(next(Path(build).glob("*.meta")).read_text())
            symbol = kernel.get_mangled_name() + "_cuda_kernel_forward"
            shared = int(meta.get(f"{symbol}_smem_bytes", 0))
            key = f"{name}_{arch}"
            definitions += [f"constexpr unsigned char {key}[] = {{" +
                            ",".join(map(str, blob)) + "};"]
            images.append(f'{{{key}, sizeof({key}), "{symbol}", {shared}}}')
        selectors.append(f"  if (arch == {arch}) return {{" + ", ".join(images) + "};")
    definitions += ["inline Kernels kernels(int arch) {", *selectors,
                    '  throw std::runtime_error("GPU architecture missing from differential IK build");', "}"]
    Path(output).write_text("\n".join(definitions))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
