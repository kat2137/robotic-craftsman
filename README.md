# The Robotic Craftsman

<p>
<img src="assets/media/hania-turntable.gif" width="35%">
<img src="assets/media/retarget-replay.gif" width="63%">
</p>

A robotic arm and tendon-driven hand (Hania) built to reproduce hand-sewing on flimsy fabric. I filmed my own hand-sewing demonstrations, extracted 3D hand pose with WiLoR, retargeted it onto the robot in MuJoCo, staged the full needle cycle in simulation, and trained a residual PPO policy in MJX that pierces the fabric more reliably than replaying the reference alone. Arm, hand, electronics and code are my own design.

MA Fashion Futures, London College of Fashion (UAL). Project page: https://kat2137.github.io/dlugosz-site/

## Status
| Stage | State |
|---|---|
| Footage capture (own demonstrations) | Done: original tripod clips + refilmed one-hand sewing on the frame with a metre stick in shot for scale |
| Pose extraction (WiLoR) | Done |
| Retargeting → MuJoCo replay | Done: fingers, wrist and elbow, checked against footage |
| Needle cycle in sim | Done: pierce, release, thumb push, re-grip and pull, with a fabric/frame collision guard (`retargeting/needle_sim.py`) |
| Real arm | Rebuilt elbow/base, all three ST servos calibrated (wrist tilt recalibrated), pinch switch detects the needle, reference replays on hardware (`retargeting/replay.py`) |
| RL policy (MJX + PPO) | Done: 10M steps, `refs/hania_policy.pkl`, notebook `training/training_mjc.ipynb` |
| Policy on the real arm | Inference loop written and tested offline (`retargeting/inf_loop.py`); not filmed on hardware |

<p>
<img src="assets/media/footage-sheet.jpg" width="49%">
<img src="assets/media/sim-sheet.jpg" width="49%">
</p>
<sub>Left: own footage, one frame every 5 s. Right: the same clip retargeted in MuJoCo (before the needle cycle was added).</sub>

## Pipeline
footage → WiLoR (21 keypoints/frame + camera translation) → focal/scale correction → hand-size scaling → fingertip retargeting (scipy L-BFGS-B) + elbow/wrist from palm frame → needle cycle + collision guard → reference clip (`refs/clip05.npz`) → residual PPO policy in MJX → real arm

<p>
<img src="assets/media/hania-capture-still.jpg" height="180">
<img src="assets/media/p3-sim.jpg" height="180">
<img src="assets/media/hania-needle-grip.jpg" height="180">
</p>
<sub>Own footage → retargeted in MuJoCo → real hand holding a needle</sub>

- **Camera scale.** A metre stick in the frame is clicked every 10 mm (`cam/object_estimation.py` → `stick_points.npy`); a least-squares fit recovers the real focal length (`cam/distance–compute.py`), used to correct WiLoR's camera depth (`DepthScale` in `arm.py`).
- **Scaling.** Human-to-robot finger scale is measured once from the clip (`retargeting/wlr_hand_to_robot.py` → `main_motion/scale_retarget.json`).
- **Fingers.** Per frame, thumb, index and middle joint angles are optimised so the robot fingertips reach the scaled human fingertip targets, within joint limits.
- **Elbow.** Follows the wrist's travel from the corrected camera translation, smoothed (median + Savitzky–Golay) and solved with law-of-cosines IK.
- **Wrist roll/tilt.** Taken from the palm frame (index MCP, pinky MCP, middle MCP, wrist), not full position IK, which was unstable on noisy WiLoR wrist estimates. A fixed registration offset aligns the footage with the sim frame.
- **Grip detection.** Thumb–index tip distance in the footage flags frames where the needle is held.
- **Needle cycle.** `needle_sim.py` stages each stitch: the needle pierces, the grip opens, the thumb pushes the needle through (thumb PIP/MCP plus wrist tilt and forearm roll, since the 2-DOF thumb cannot reach on its own), then the fingers re-grip and pull it out. The arm holds still while the needle is released and pushed through.
- **Collision guard.** Before each frame is written, the elbow is raised until every finger joint stays within 4 mm of the fabric surface (allowing for fabric give) and the wrist and arm clear the frame. Joint anchors are used rather than body origins, which sit ~9 cm from the joints in the CAD export.
- **Kinematics.** Forward kinematics built from the CAD joint frames with Rodrigues' rotation formula (`main_motion/f_kinematics.py`); law-of-cosines IK for the serial arm (`main_motion/i_kinematics.py`). Based on Jazar, *Theory of Applied Robotics*.

<p>
<img src="assets/media/arm-wrist-cad.png" height="260">
<img src="assets/media/cad-joints.jpg" height="260">
</p>
<sub>Kinematic chain with link lengths and joint types · joint frames in CAD</sub>

## Training
`training/training_mjc.ipynb` builds an MJX environment (MuJoCo Playground style) on the robot's own model and trains it with Brax PPO on Kaggle GPUs.

- **Reference.** `refs/clip05.npz`: per-frame joint targets at 30 Hz, plus target needle depth, grip frames and the needle weld, written by `needle_sim.py`. Arm columns are smoothed with a per-joint step limit.
- **Action.** 7 residuals (elbow pitch, forearm roll, wrist tilt, index MCP, thumb PIP, thumb MCP, middle MCP) added to the next reference frame and clipped to actuator limits. The thumb residual is kept small (0.05 rad) because earlier runs learned to steer the needle by bending the thumb.
- **Observation (31).** Joint positions and velocities, last action, gap to the next reference frame, needle-tip depth, target depth and a pierce flag.
- **Reward.** Arm tracking (Gaussian), loose finger tracking, pierce depth (two Gaussians, 3 cm and 3 mm), pinch (only on grip frames), action-rate penalty, termination when arm error exceeds 0.8 rad.
- **Episodes.** 150 steps (5 s), each starting 30–90 frames before a pierce.
- **Network.** Policy 128×4, value 256×4, swish, discount 0.99, 10M steps.
- **Export.** `refs/hania_policy.pkl` holds the policy weights, observation normalisation, action scales, limits and reference, so the real arm runs it with NumPy only.

### Runs
| Run | Change | Pierce | Pinch | Tracking |
|---|---|---|---|---|
| A (5M) | First 27-input policy | 12.30 | 22.37 | 133.9 |
| B (20M) | Longer training | 10.19 | 2.55 | 74.3 |
| C (10M) | 31 inputs, middle finger, starts near pierces, 128×4 network, small thumb residual | 18.14 | 18.13 | 98.7 |

## Results
Final policy against replaying the reference without a policy, mean over 20 episodes:

| | Pierce | Pinch | Tracking |
|---|---|---|---|
| Reference replay | 13.85 | 25.2 | 99.55 |
| Policy | 20.01 | 25.2 | 89.5 |

The policy pierces 44% better than replay, with the same pinch, at a 10% tracking cost: it trades exact joint copying for getting the needle through the fabric.

<p>
<img src="assets/media/hania-on-base.jpg" height="260">
<img src="assets/media/arm-tip-grip.jpg" height="260">
</p>
<sub>Real arm · thumb–index pinch holding the needle, detected by the pinch switch</sub>

## Quickstart
Run from the repo root (scripts import `arm.py` from there). The input clip is set by `NPZ_PATH` in `arm.py`; `handsewing_01.npz` is a bundled sample.
```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m main_motion.mjc_demo              # model sanity check → out.mp4
python -m retargeting.wlr_hand_to_robot     # hand-size scales → main_motion/scale_retarget.json
python -m retargeting.needle_sim            # retarget + needle cycle + guard → refs/clip05.npz, needle_test2.mp4
```

Training needs JAX and MJX:
```bash
pip install jax mujoco-mjx mujoco_playground brax ml_collections matplotlib
jupyter notebook training/training_mjc.ipynb
```

On the real arm (Jetson, Linux):
```bash
python -m retargeting.replay                # replay refs/clip05.npz on the servos
python -m retargeting.inf_loop              # run refs/hania_policy.pkl on the servos
```
`inf_loop.py` reads the ST servo positions, uses the commanded finger angles, estimates needle depth from the arm's kinematics in MuJoCo, and sends the policy's targets at 30 Hz.

WiLoR is not bundled (MANO licence). To process new footage: install WiLoR, run `visualize_pose_videos.py --video <clip> --out_folder new_out`, then `glob_json.py` to build the `[frames, 21, 3]` keypoint array.

## Design choices
- **Fingertip targets over per-joint angle copying.** Copying human joint angles ignores the robot's different link lengths, so the pinch didn't close. Solving for fingertip positions preserves the pinch, which is what holds the needle.
- **Palm-frame wrist over full IK.** WiLoR's wrist position is estimated relative to the fingers and is noisy; full position IK jittered.
- **Five-finger hand, three-finger task.** Thumb and index hold the needle; the middle finger guides it and is the seventh action. Ring and small fingers follow the reference.
- **Residual policy over learning from scratch.** The policy corrects a retargeted reference rather than discovering the motion, so it trains on one demonstration clip.
- **Wrist joints in the thumb push.** The thumb alone could not reach the needle eye, so the push uses wrist tilt and forearm roll as well.
- **Pinch switch for needle detection.** A conductive-thread pad sits on the sensor side of each silicone fingertip cap, thumb and index pads facing each other, each wired to the Jetson. A held needle bridges the pads.
- **One tendon per finger, spring return.** Each finger is flexed by a single Dyneema tendon through printed guides; extension springs open it again, so each finger needs one actuator.

<p>
<img src="assets/media/pad-closeup.jpg" height="240">
<img src="assets/media/hand-springs-tendons.jpg" height="240">
<img src="assets/media/springs-return.jpg" height="240">
</p>
<sub>Conductive-thread pad in the silicone cap · tendons and springs · spring return and tendon guides</sub>

## What didn't work
- **Per-joint angle mapping:** see above and `notes.md`.
- **IR sensing (ITR-9606) through the silicone caps:** signal too weak through the silicone (`itr_test.py`); replaced by the pinch switch.
- **Arm base lying on its side, as in the CAD:** sagged under load. Standing it on its face was also dropped; the base was redesigned around the elbow belt drive.
- **Long belt path on the elbow:** the elbow moved less than commanded; a tensioning bearing was added.
- **Dyneema creep:** tendons stretched over time, requiring re-tensioning and recalibration (`finger_calib.json`).
- **Manus mocap glove:** tried, replaced by WiLoR on my own footage.
- **Large thumb residual:** the policy pushed the thumb inwards to steer the welded needle instead of moving the arm; fixed by shrinking the thumb action.
- **Longer training (Run B, 20M steps):** reward declined over training and pinch collapsed; the support reward term was barely learned in any run.

## Limitations
- The needle is welded to the thumb tip in sim, and its orientation is set once when it is placed; a real needle sits freely between the pads.
- On the real arm, needle depth is estimated from kinematics, not sensed, and finger positions are the commanded ones (PWM servos give no feedback).
- No domain randomisation, and no collision term in the reward; collisions are handled in the reference by the guard.
- Wrist tilt is clamped by the recalibrated servo range (about −23° to +70°); the reference asks for more in places, so the arm holds at the limit.
- The single elbow joint moves the hand on an arc, which limits how it can approach the fabric.
- The elbow is gravity-limited: lifting from far past vertical overloads the servo.
- Joint damping/stiffness in the MJCF are not fitted to hardware.
- The policy was not filmed running on the real arm.

## Hardware
- Jetson Orin Nano + Linux camera
- 3× ST3215 bus servos: wrist roll (ID 1), wrist tilt (ID 2), elbow (ID 3, 2:1 via HTD5M belt and 40T pulley, 8 mm shaft in bearings)
- PWM finger servos on a PCA9685 driver, one tendon each
- Silicone fingertip caps with conductive-thread pads
- 3D-printed arm, base and hand (STLs in `model/meshes/`)

<p>
<img src="assets/media/hania-cad-render.jpg" height="260">
<img src="assets/media/electronics.jpg" height="260">
<img src="assets/media/arm-tests.jpg" height="260">
</p>
<sub>CAD render · electronics in the forearm · printed finger parts</sub>

## Repo map
| Path | Contents |
|---|---|
| `arm.py` | Core classes: ST and PWM servos, calibration, hand pose, depth scaling, arm IK, MuJoCo wrapper, camera |
| `retargeting/` | Hand-size scaling, retargeting, needle cycle (`needle_sim.py`), real-arm replay (`replay.py`) and policy inference (`inf_loop.py`) |
| `training/` | MJX environment and PPO training notebook |
| `refs/` | Reference clips (`clip05.npz` is current) and the trained policy (`hania_policy.pkl`) |
| `main_motion/` | Forward/inverse kinematics, MuJoCo demo and joint map, grasp tests |
| `main_motion/MJC/` | MuJoCo Playground / Brax reference example |
| `main_motion/calib/` | Joint limits, angle mapping, position logging against video |
| `model/` | MuJoCo MJCF (`palm_with_frame.xml`) and STL meshes |
| `cam/` | CSI camera setup, checkerboard and metre-stick calibration, object/needle estimation |
| `scservo_sdk/` | Vendored Feetech SDK for the ST3215 servos |
| `visualize_pose*.py`, `glob_json.py`, `angle_computation.py` | WiLoR processing and angle extraction |
| `finger_calib.json` | Finger calibration from grasp tests |
| `notes.md` | Development log |
| `retired/` | Earlier scripts kept for reference |
