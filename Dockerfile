# AutoL2LCalib (ICRA 2021) - LiDAR-to-LiDAR extrinsic calibration with range-offset
# correction, MATLAB code run headless in GNU Octave 6.4 (Ubuntu 22.04). CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/junhaagu__autol2lcalib:demo .
#
# Data: the authors' datasets (767 MB, public, no login):
#   curl -L -o datasets.zip https://larr.snu.ac.kr/junha/submission2021/datasets.zip
#   unzip datasets.zip -d <data>        # gives <data>/config_1 ... <data>/four_lidars
#
# Run the demo (~25 min on 3 cores): calibrates config_1 with the three boards (chess, cut,
# long) and four_lidars pairs 0-1 and 1-2, checks board consistency and that the range-offset
# refinement lowers the point-to-plane RMS, prints [demo] RESULT: PASS|FAIL:
#   docker run --rm --cpus=3 --user $(id -u):$(id -g) --name osrr_autol2l \
#     -v <data>:/data:ro -v $PWD/out:/out osrr/junhaagu__autol2lcalib:demo
# All four_lidars pairs + loop closure (pair 3-0 crashes in upstream se3Log/logm, see CLAUDE.md):
#   docker run ... -e DEMO_SETS= -e "DEMO_PAIRS=01 12 23 30" ...
#
# One calibration only:
#   docker run --rm --cpus=3 --user $(id -u):$(id -g) -v <data>:/data:ro -v $PWD/out:/out \
#     osrr/junhaagu__autol2lcalib:demo /opt/docker/run_one.sh /data/config_1/ cut 1cams2lidars /out/config_1_cut
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      octave octave-image gnuplot-nox fonts-freefont-otf ghostscript python3 ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY MATLAB_VERSION /opt/AutoL2LCalib/MATLAB_VERSION
COPY docker /opt/docker
RUN chmod +x /opt/docker/*.sh
ENV OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=3 HOME=/tmp
WORKDIR /opt/AutoL2LCalib/MATLAB_VERSION
CMD ["/opt/docker/run_demo.sh"]
