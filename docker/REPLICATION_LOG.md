---
venue: RAL
year: 2017
repo: star2dust__Robotics-Toolbox
url: https://github.com/star2dust/Robotics-Toolbox
commit: 115c1a7
paper: An Analytic Approach to Converting POE Parameters Into D–H Parameters for Serial-Link Robots
languages: MATLAB
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/octave/vlog.m, docker/demo/run_demo.sh, docker/demo/wu_demo.m, docker/demo/repo_demo.m, docker/demo/common_fk.m
base_image: ubuntu:24.04 (+ apt octave 8.4.0)
gpu_required: "no"
data: synthetic (standard robot D-H/POE models + random chains, defined in the demo)
demo: GNU Octave runs the authors' example.m and converts POE models of PUMA 560 (std/mdf, arbitrary base/tool), Stanford arm, UR5 (D-H and Modern-Robotics POE), 20 random 7-DOF R/P chains and a SCARA-like chain into standard and modified D-H, checking FK agreement on 1000 random joint configurations; also tests the repo's rvcdlcs dh2poe/poe2dh wrappers
run_command: docker build --progress=plain -t osrr/star2dust__robotics-toolbox:demo . && docker run --rm --name osrr_poe2dh osrr/star2dust__robotics-toolbox:demo
result: success
result_detail: "POE->std/mdf D-H FK agreement on all 8 model sets (27 robots, 1000 random q each): max pos error 1.2e-14 m, max rot error 2.6e-15 rad; example.m PUMA matches (4e-16); PUMA/UR5 D-H parameters recovered; repo poe2dh wrapper only exact after re-adding the base row it drops (Rz(pi))"
fixes: upstream vlog.m calls non-existent SE3.hatvee -> shim docker/octave/vlog.m; example.m run with source() instead of cd (cwd would shadow the shim); rvctools SerialLink unusable in Octave 8 (dynamicprops) -> D-H FK via stdDH/fkDH products; rotation error via atan2 instead of acos (acos floor 1e-8)
image_size: 954 MB
build_minutes: 3
work_minutes: 40
date: "2026-12-06"
---

## Summary

The repository is a MATLAB toolbox collection: a vendored copy of Peter Corke's Robotics Toolbox 10.3.1 (`rvctools/`) plus Chu Wu's extension `rvcdlcs/`, which contains (a) the paper authors' original POE<->D-H code and the paper PDF in `rvcdlcs/src/thirdparty/dh2poe/`, and (b) wrappers `rvcdlcs/src/robotics/{dh2poe,poe2dh}.m`. The paper's analytic POE->D-H conversion was run headless in GNU Octave 8.4 in Docker. It converts every tested POE model (standard robots, arbitrary base/tool frames, random 7-DOF chains with prismatic joints, parallel-axis chain) into a uniform standard D-H model and its regrouped modified D-H form. Forward kinematics agree with the POE model to machine precision (<= 1.2e-14 m, 2.6e-15 rad) on 1000 random joint configurations per robot. The paper has no numerical tables. Its only worked example is the bundled `example.m` (PUMA 560 round trip at q = ones), and that example reproduces exactly.

## Repository

- `rvcdlcs/src/thirdparty/dh2poe/`: `POE2DH.m` (algorithm, eq. (33)), `POE2DH_Joint.m` (Lemmas 1/2), `POE2DH_Tool.m` (Lemma 3, ZXZ Euler via a MathWorks `ROTM2EUL` copy), `DH2POE.m`, `fkDH.m`, `fkPOE.m`, `example.m`, `POE2DH.pdf` (paper preprint). Twists are `[w; v]`.
- `rvcdlcs/src/robotics/dh2poe.m`, `poe2dh.m`: the repo's own `[v; w]` variant for mobile manipulators (uses rvctools helpers).
- The rest is RTB 10.3.1 and unrelated extension code (mobile robots, path planning, plotting).
- No upstream Dockerfile. Triage languages: MATLAB 606, C++ 8, Java 4 (the C++/Java come from the RTB vendored code).

## Steps

1. Read the README, LOG.md, the dh2poe folder and the bundled paper (`pdftotext POE2DH.pdf`). The paper has no example tables; it refers to the code's `example.m`. The modified D-H form is obtained by "regrouping the parameters according to (4)".
2. Dockerfile: `ubuntu:24.04` + `apt install --no-install-recommends octave` (Octave 8.4, which supports `zeros(...,'like',R)` used by `ROTM2EUL`). The repo dirs and `docker/` are copied to `/rtb`. The first build failed at `chmod +x docker/demo/run_demo.sh` because the build context was sent before the script was written. The rebuild worked (about 2 min for apt).
3. First run:
   - `error: 'SE3' undefined ... vlog at line 2`: the upstream `vlog.m` calls `SE3.hatvee`, which exists in neither RTB 10.3.1 nor rvcdlcs. I added a shim `docker/octave/vlog.m` (`logm` -> `[w; v]`) and put it first on the path. The demo also ran `example.m` after `cd` into its folder, and the cwd beats the path, so the broken upstream `vlog` was still used. Fixed by calling `source(.../example.m)` without `cd`.
   - `SerialLink construction failed: class not found: dynamicprops`: RTB 10.3.1's `SerialLink` classdef does not load in Octave 8. Part C falls back to products of the repo's `stdDH.m`, and Part B uses the authors' `fkDH`.
   - Rotation errors were about 5e-8 because of the acos precision floor. Switched to `atan2(|skew part|, (tr-1)/2)`, and the errors dropped to 1e-15.
   - Repo `poe2dh` FK disagreed with the original D-H by 1.8 m / pi rad. Diagnosis: `poe2dh` deletes the base row, assuming it is identity. For a first twist along base z, `POE2DH_Joint` returns theta = atan2(0, -0) = pi, so the dropped base is Rz(pi). With that row re-applied, the chain matches to 1e-15. This is a limitation of the wrapper, which is designed for mobile bases where the mount is supplied separately; it is not an error in the paper's algorithm. The joint-type flags returned by `poe2dh` were correct for PUMA, Stanford and UR5.
4. Final image rebuilt and run without mounts: exit 0, `[demo] RESULT: PASS`, about 20 s.

## Result

The excerpt below is from `run_final.log` (NTRIALS = 1000, SEED = 1, TOL = 1e-9). Errors are maxima over random q (revolute in [-pi, pi], prismatic in [-0.5, 0.5] m). "origDH" compares against the original D-H model the POE was built from (0 = not applicable, the model was given directly as POE).

```
[demo] example.m (q=ones): |fkDH_std - fkPOE| pos 3.98e-16 rot 1.55e-16 ; |fkDH_uni - fkPOE| pos 1.36e-16 rot 2.87e-16
[demo] PUMA560 std-DH (base/tool = I)     n=6 RRRRRR | POE vs stdDH: pos 6.23e-16 m rot 9.97e-16 rad | POE vs mdfDH: pos 6.72e-16 rot 9.72e-16 | POE vs original stdDH: pos 8.09e-16 rot 3.37e-16
==================== summary (max over random configurations) ====================
[demo] PUMA560 std-DH (base/tool = I)           stdDH pos 6.2e-16 rot 1.0e-15 | mdfDH pos 6.7e-16 rot 9.7e-16 | origDH pos 8.1e-16 rot 3.4e-16  OK
[demo] PUMA560 std-DH, arbitrary base/tool      stdDH pos 3.7e-15 rot 2.1e-15 | mdfDH pos 3.6e-15 rot 2.2e-15 | origDH pos 2.5e-15 rot 1.4e-15  OK
[demo] PUMA560 mdf-DH (example.m variant)       stdDH pos 6.0e-16 rot 1.3e-15 | mdfDH pos 6.3e-16 rot 1.3e-15 | origDH pos 7.8e-16 rot 3.4e-16  OK
[demo] Stanford arm std-DH (RRPRRR)             stdDH pos 6.9e-16 rot 1.1e-15 | mdfDH pos 6.7e-16 rot 1.2e-15 | origDH pos 6.0e-16 rot 3.5e-16  OK
[demo] UR5 std-DH                               stdDH pos 8.4e-16 rot 2.6e-15 | mdfDH pos 8.5e-16 rot 2.6e-15 | origDH pos 8.2e-16 rot 1.0e-15  OK
[demo] UR5 POE (Modern Robotics, space)         stdDH pos 1.5e-15 rot 1.4e-15 | mdfDH pos 1.5e-15 rot 1.4e-15 | origDH pos 0.0e+00 rot 0.0e+00  OK
[demo] random 7-DOF chains (worst of 20)        stdDH pos 1.2e-14 rot 2.5e-15 | mdfDH pos 1.2e-14 rot 2.6e-15 | origDH pos 0.0e+00 rot 0.0e+00  OK
[demo] SCARA-like (parallel axes, RRRPRR)       stdDH pos 1.3e-15 rot 8.9e-16 | mdfDH pos 1.3e-15 rot 9.7e-16 | origDH pos 0.0e+00 rot 0.0e+00  OK
[demo] Part B (paper algorithm, Wu's code): PASS (tol 1e-09)
[demo]   PUMA560: base row dropped by poe2dh = [theta d a alpha] = [3.14159            0            0            0]
[demo] repo PUMA560   SerialLink=0 | dh2poe POE vs DH: pos 1.5e-15 rot 1.3e-15 | poe2dh DH (as returned) vs DH: pos 1.8e+00 rot 3.1e+00 | Hb*poe2dh DH vs DH: pos 5.1e-16 rot 1.1e-15 | sigma(poe2dh)=[0  0  0  0  0  0] true=[0  0  0  0  0  0]
[demo]   Stanford: base row dropped by poe2dh = [theta d a alpha] = [3.14159            0            0            0]
[demo] repo Stanford  SerialLink=0 | dh2poe POE vs DH: pos 9.4e-16 rot 1.2e-15 | poe2dh DH (as returned) vs DH: pos 1.5e+00 rot 3.1e+00 | Hb*poe2dh DH vs DH: pos 5.9e-16 rot 1.0e-15 | sigma(poe2dh)=[0  0  1  0  0  0] true=[0  0  1  0  0  0]
[demo]   UR5: base row dropped by poe2dh = [theta d a alpha] = [3.14159            0            0            0]
[demo] repo UR5       SerialLink=0 | dh2poe POE vs DH: pos 1.8e-15 rot 2.1e-15 | poe2dh DH (as returned) vs DH: pos 1.9e+00 rot 3.1e+00 | Hb*poe2dh DH vs DH: pos 6.8e-16 rot 1.3e-15 | sigma(poe2dh)=[0  0  0  0  0  0] true=[0  0  0  0  0  0]
[demo] Part C (repo rvcdlcs dh2poe/poe2dh, rvctools helpers): PASS (dh2poe exact; poe2dh exact up to its dropped base row)
[demo] Part B (paper algorithm) status=1 ; Part C (repo wrappers) status=1
[demo] RESULT: PASS
```

Converted uniform D-H of the PUMA 560 (rows `[theta d alpha a]`, row 1 = base, row 8 = tool `[theta2 d2]`). This recovers Corke's parameters: a2 = 0.4318, d3 = 0.15005, a3 = 0.0203, d4 = 0.4318, with theta offsets of +-pi and alpha sign flips that are equivalent. The UR5 POE model from Modern Robotics converts to d1 = 0.089, a2 = 0.425, a3 = 0.392, d4 = 0.109, d5 = 0.095, which is the UR5 geometry.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/star2dust__Robotics-Toolbox.git
cd star2dust__Robotics-Toolbox
docker build --progress=plain -t osrr/star2dust__robotics-toolbox:demo .
docker run --rm --name osrr_poe2dh osrr/star2dust__robotics-toolbox:demo            # ends with [demo] RESULT: PASS
docker run --rm --name osrr_poe2dh -e NTRIALS=5000 -e SEED=7 osrr/star2dust__robotics-toolbox:demo
```

Logs: `/data/ecervera/replication_scratch/star2dust__Robotics-Toolbox/{build.log,build2.log,build3.log,run1.log,run_final.log}`.

## Limitations / notes

- Octave rather than MATLAB. The paper's code needed one shim (`vlog`). rvctools classdef robots (`SerialLink`, and hence `MobileRobot` and others) do not instantiate in Octave 8 (`dynamicprops`), so the repo's plotting tutorials (`mr_eg.m` and similar) were not run. D-H FK used the authors' `fkDH` and the repo's `stdDH`.
- The modified D-H output is produced by a small regrouping helper (`std2mdf` in `docker/demo/common_fk.m`, following eq. (4) of the paper). The authors' code outputs only the uniform standard form, although it accepts modified D-H input in `DH2POE`.
- `logm` prints "non-principal logarithm" warnings when an initial pose has a rotation of pi. These are harmless: FK still agrees to 1e-15.
- Repo wrapper `poe2dh.m` silently drops the base D-H row. For a standard arm whose first axis is base z, the dropped row is Rz(pi), so the returned chain is off by that base rotation. The demo reports this and verifies the chain with the row re-applied.
- The PASS verdict is gated on Part B (the paper's algorithm). Part C (repo wrappers) is informational and also passed with the base-row correction.
- CPU only, about 20 s run. No GPU needed.
