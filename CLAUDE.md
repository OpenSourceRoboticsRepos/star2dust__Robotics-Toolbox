# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

MATLAB-only repository (no build system). Two toolboxes side by side:

- `rvctools/release10.3.1/` — a vendored copy of Peter Corke's Robotics Toolbox 10.3.1 (`robot/`, `common/`, `simulink/`; entry `startup_rvc.m`).
- `rvcdlcs/` — "Robotics Toolbox Extension" by Chu Wu (star2dust): `src/` (entry `startup_rte.m`; `robotics/`, `planning/`, `common/`, `multiagent/`, `thirdparty/`) and `example/` scripts (mostly plotting/animation tutorials).

The RA-L 2017 paper (Wu, Crawford, Roberts, "An analytic approach to converting POE parameters into D-H parameters for serial-link robots") lives in two places:

- `rvcdlcs/src/thirdparty/dh2poe/` — the authors' original code and the paper PDF (`POE2DH.pdf`). Twists are `[w; v]`.
  - `POE2DH(POE)` (POE 6x(n+1): n joint twists in the base frame + `vlog` of the initial tool pose) returns the uniform D-H table, (n+2)x4 rows `[theta d alpha a]`: row 1 = base frame, rows 2..n+1 = links 1..n, row n+2 = `[theta2 d2 NaN NaN]` = tool `Rz(theta2)Tz(d2)`.
  - `POE2DH_Joint` (Lemmas 1/2: joint twist -> one D-H row), `POE2DH_Tool` (Lemma 3: residual pose -> 6 parameters, uses `ROTM2EUL` ZXZ).
  - `DH2POE(DH, Hbase, Htool, 'RRP..', 'std'|'mdf')`, `fkDH`, `fkPOE`, `DH`, `se3Exp`, `adM`; `example.m` = PUMA 560 round trip.
  - `vlog.m` calls `SE3.hatvee`, which does not exist in this repo (broken upstream; shimmed in `docker/octave/vlog.m`).
  - `lib/` holds copies of `POE2DH_Joint`, `POE2DH_Tool`, `ROTM2EUL` that `startup_rte` puts on the path.
- `rvcdlcs/src/robotics/dh2poe.m`, `poe2dh.m` — the repo's wrappers, twists `[v; w]`, D-H rows in rvctools order `[theta d a alpha]`, built on rvctools helpers (`trotz`, `transl`, `tr2rt`, `skew`, `vex`) and `stdDH`, `Adg`, `wedge`, `vee`. `poe2dh(xi, q_base)` is meant for mobile manipulators (`MobileRobot`, `MobilePlanarRevolute`): it **drops the base row** and returns `[dh, Htool, sigma]`. For a first twist along base z the dropped row is `Rz(pi)` (atan2(0,-0)), so the returned chain equals the original only after re-applying that base rotation.

## Run (MATLAB)

```matlab
addpath rvctools/release10.3.1; addpath rvcdlcs/src; startup_rvc; startup_rte
cd rvcdlcs/src/thirdparty/dh2poe; example
```

## Docker (GNU Octave, headless, CPU only)

`Dockerfile` (ubuntu:24.04 + Octave 8.4) copies `rvctools/`, `rvcdlcs/`, `docker/`.

```bash
docker build --progress=plain -t osrr/star2dust__robotics-toolbox:demo .
docker run --rm --name osrr_poe2dh osrr/star2dust__robotics-toolbox:demo      # -> [demo] RESULT: PASS
docker run --rm -e NTRIALS=5000 -e SEED=3 osrr/star2dust__robotics-toolbox:demo
```

- `docker/demo/run_demo.sh` runs two separate Octave processes (the two code bases define conflicting `skew`/`rotx`/... so they are never on the path together):
  - `wu_demo.m` (Part B, gates the result): authors' `example.m` (via `source`, not `cd`, so the shim `vlog` wins), then PUMA 560 (std, std with arbitrary base/tool, mdf), Stanford arm (RRPRRR), UR5 (std D-H), UR5 POE from Modern Robotics, 20 random 7-DOF RRPRRPR POE chains and a SCARA-like chain: POE -> uniform std D-H -> regrouped modified D-H (`std2mdf` in `common_fk.m`, eq. (4) of the paper); max position/rotation FK error over NTRIALS random q, threshold TOL (1e-9).
  - `repo_demo.m` (Part C): repo `dh2poe`/`poe2dh` with rvctools helpers. rvctools `SerialLink` cannot be built in Octave 8 (`class not found: dynamicprops`), so D-H FK is a product of `stdDH`.
- `docker/octave/vlog.m` — shim for the broken upstream `vlog`.
- Do not edit upstream files; put shims in `docker/`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/star2dust__robotics-toolbox:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/star2dust__robotics-toolbox:demo osrr/star2dust__robotics-toolbox:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
