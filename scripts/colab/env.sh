# Source on Colab before any run: GPU EGL rendering, one BLAS thread per worker process.
unset PYTHONPATH DISPLAY WAYLAND_DISPLAY
export REPO=${REPO:-/content/DynamuhSim}
export VENV=${VENV:-/content/nav_venv}
export STORAGE=${STORAGE:-/content/drive/MyDrive/DynamuhSim}
export PYTHONPATH="$REPO/src:$REPO"
# MuJoCo renders the D435i RGB-D frames on the NVIDIA GPU through EGL (headless).
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=${MUJOCO_EGL_DEVICE_ID:-0}
if [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
# Parallelism comes from worker processes; nested BLAS threads would oversubscribe the vCPUs.
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export PY="$VENV/bin/python"
