# CAM service (vendor CAM): FreeCAD 1.0 headless + a small job server on its own Python.
# Separate from the converter image: FreeCAD brings its own OpenCascade, which clashes with CadQuery's.
# Pinned so every build gets the same base and FreeCAD: what 1.5-jammy pointed to on
# 2026-12-20 (micromamba 1.5.10, published 2024-09-23). Change these on purpose only.
FROM mambaorg/micromamba@sha256:210b5453f73baf5dce1f72ec269564c11fa6bcc60fa7f4cc8b883e7e3272c6e4
ENV QT_QPA_PLATFORM=offscreen PYTHONUNBUFFERED=1 PORT=8090
# FreeCAD 1.0.0, the exact conda-forge build (Python 3.13) cam_job.py was tested with, and its OpenCascade
RUN micromamba install -y -n base -c conda-forge "freecad=1.0.0=py313h003f7b8_4" "occt=7.8.1" && micromamba clean -a -y
WORKDIR /app
COPY --chown=$MAMBA_USER:$MAMBA_USER cam_job.py server.py ./
EXPOSE 8090
CMD ["/opt/conda/bin/python", "/app/server.py"]
