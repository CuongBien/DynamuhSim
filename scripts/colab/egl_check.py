"""Colab (C3): MuJoCo must render through EGL on the NVIDIA GPU.

Prints the OpenGL vendor / renderer of the context MuJoCo uses and renders one VGA frame.
Exit 1 (loud) when the renderer is a software one (llvmpipe, softpipe, swrast) while a GPU
exists; without any NVIDIA GPU the OSMesa path is accepted with a warning (correct, slow).
"""

from __future__ import annotations

import os
import shutil
import sys

SOFTWARE = ("llvmpipe", "softpipe", "swrast", "software")


def main() -> int:
    import mujoco

    backend = os.environ.get("MUJOCO_GL", "")
    has_gpu = shutil.which("nvidia-smi") is not None
    ctx = mujoco.GLContext(640, 480)
    ctx.make_current()
    try:
        from OpenGL import GL

        vendor = GL.glGetString(GL.GL_VENDOR).decode()
        renderer = GL.glGetString(GL.GL_RENDERER).decode()
    finally:
        ctx.free()
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><geom size="1 1 .1" type="box"/></worldbody></mujoco>'
    )
    r = mujoco.Renderer(model, 480, 640)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    r.update_scene(data)
    image = r.render()
    print(f"MUJOCO_GL={backend} vendor={vendor!r} renderer={renderer!r} frame={image.shape}")
    software = any(s in renderer.lower() for s in SOFTWARE)
    if has_gpu and (software or backend != "egl"):
        print("FAIL: a GPU is present but MuJoCo renders in software / not through EGL "
              "(check MUJOCO_GL=egl and the NVIDIA EGL vendor file)", file=sys.stderr)
        return 1
    if not has_gpu:
        print(f"WARNING: no NVIDIA GPU: rendering on {renderer!r} (OSMesa/software is correct but slow)")
    else:
        print("OK: EGL on the GPU")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
