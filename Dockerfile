# Robotics-Toolbox (star2dust) — POE -> D-H conversion of Wu, Crawford & Roberts,
# "An Analytic Approach to Converting POE Parameters Into D-H Parameters for
# Serial-Link Robots", IEEE RA-L 2017 — run headless in GNU Octave (no MATLAB).
#
# Build:   docker build --progress=plain -t osrr/star2dust__robotics-toolbox:demo .
# Run the demo (authors' example.m + PUMA560 / Stanford / UR5 / Modern-Robotics UR5 POE /
# random 7-DOF R+P chain: DH->POE->DH and POE->DH(std & modified), FK agreement on
# random joint configurations; also the repo's own rvcdlcs dh2poe/poe2dh wrappers):
#          docker run --rm --name osrr_poe2dh osrr/star2dust__robotics-toolbox:demo
#          -> ends with "[demo] RESULT: PASS" (exit 0) or "[demo] RESULT: FAIL" (exit 1)
# Options: -e NTRIALS=1000 (random joint configurations per robot), -e SEED=1, -e TOL=1e-9
# Interactive Octave with both toolboxes on the path:
#          docker run --rm -it osrr/star2dust__robotics-toolbox:demo octave-cli
#
# Upstream files are not modified. docker/octave/ holds small shims (vlog.m: the
# authors' vlog calls a non-existent SE3.hatvee) that are put first on the path only
# for the authors' (thirdparty/dh2poe) code.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends octave \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /rtb
COPY rvctools /rtb/rvctools
COPY rvcdlcs /rtb/rvcdlcs
COPY docker /rtb/docker
RUN chmod +x /rtb/docker/demo/run_demo.sh

ENV NTRIALS=1000 SEED=1 TOL=1e-9
CMD ["/rtb/docker/demo/run_demo.sh"]
