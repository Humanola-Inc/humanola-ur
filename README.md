# Humanola UR
Leader / follower teleoperation of Universal Robots arms through humanola, over RTDE ([ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/)). The leader arm is moved by hand and the follower arm mirrors its joints, e.g. the UR AI Trainer (UR3e leader, UR7e follower).

One leader and one follower for now, without a gripper.

## A. Setting Up The Robots
On the teach pendant of both arms:
1. Give it a static IP on the same network as this machine.
2. Stop any program that is driving the arm (e.g. the AI Trainer's own leader / follower program), only one controller can drive an arm at a time.
3. Switch to **Remote Control**, the control script can't be uploaded otherwise.
4. Power on and release the brakes.

Check both arms are reachable with `ping <ip>` before going further.

## B. Installing
With a `conda` flavour that can download from `conda-forge`:
```
conda create -y -n humanola -c conda-forge python=3.11
conda activate humanola
pip install numpy ur_rtde
pip install --extra-index-url https://releases.humanola.com/py/ humanola
```

## C. Configuring
Fill in your `API_KEY` and `ROBO_ID` in `src/leader.py` and `src/follower.py`.

## D. Running
Move the leader by hand close to the pose of the follower first: the follower moves straight to the joint angles of the leader, at up to `1 rad/s` per joint (`src/native/controller.py`). Keep the speed and safety limits on the pendant sane regardless.

```
conda activate humanola
cd src
python3 leader.py --host <leader ip>
```
and in a second terminal:
```
python3 follower.py --host <follower ip>
```

| | Argument | |
| --- | --- | --- |
| both | `--host <ip>` | ip of the arm |
| both | `--sim` | runs without the robot |
| leader | `--no-freedrive` | only reads the joints, for when the arm is put in freedrive some other way |

The leader is put in freedrive while `leader.py` runs. After a protective stop the follower stays put until `follower.py` is restarted.

## E. Running Without The Robots
```
python3 leader.py --sim
python3 follower.py --sim
```
The simulated leader publishes a slow wave for the follower to track.
