# Headless demo of direct_visual_lidar_calibration: refine the Livox example without a display or a GPU
# and compare the result with the calibration printed in docs/example.md.
# This is only a thin layer on the prebuilt image; nothing is compiled and no upstream file is changed.
# SuperGlue is not included and not needed: the demo starts from the automatic guess in docs/example.md.
#
# Build (from the root of the repository):  docker build -t dvlcal-demo docker/demo_headless
FROM koide3/direct_visual_lidar_calibration:humble

RUN apt-get update \
  && apt-get install -y --no-install-recommends xvfb libgl1-mesa-dri python3-numpy python3-opencv python3-scipy \
  && rm -rf /var/lib/apt/lists/* \
  && chmod a+rx /root \
  && useradd -m -u 1001 demo

COPY xvfb_entrypoint.sh run_demo.sh run_starts.sh evaluate.py /opt/demo/
RUN chmod -R a+rX /opt/demo && chmod a+x /opt/demo/*.sh

ENV LIBGL_ALWAYS_SOFTWARE=1 HOME=/home/demo
USER demo
WORKDIR /home/demo
ENTRYPOINT ["/opt/demo/xvfb_entrypoint.sh"]
CMD ["/opt/demo/run_demo.sh"]
