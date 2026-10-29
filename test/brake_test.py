#!/usr/bin/env python3
"""gazebo_parking_brake test against gzserver running test/test_world.sdf (with gazebo_ros's API plugin): the brake
holds a parked base under a sideways push that makes the unbraked twin creep, releases at the first drive command so
the base rolls freely again, holds again where the base came to rest, holds a teleported base where it landed and
starts afresh after a world reset. Prints PASS/FAIL per check and exits non-zero on a failure.
  python3 brake_test.py
"""
import math
import sys
import time

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import ApplyBodyWrench, DeleteModel, GetLinkState, GetWorldProperties, SetModelState
from geometry_msgs.msg import Point, Twist, Vector3, Wrench
from std_msgs.msg import Bool
from std_srvs.srv import Empty

PUSH_N = 20.0
state = {"held": None, "changes": []}


def on_state(msg):
    state["held"] = msg.data
    state["changes"].append(msg.data)


rospy.init_node("brake_test")
rospy.Subscriber("/braked/parking_brake/state", Bool, on_state, queue_size=10)
cmd = rospy.Publisher("/braked/cmd_vel", Twist, queue_size=1)
for name in ("apply_body_wrench", "get_link_state", "set_model_state"):
    rospy.wait_for_service("/gazebo/" + name, 60)
wrench = rospy.ServiceProxy("/gazebo/apply_body_wrench", ApplyBodyWrench)
link_state = rospy.ServiceProxy("/gazebo/get_link_state", GetLinkState)
set_model = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
reset_world = rospy.ServiceProxy("/gazebo/reset_world", Empty)
delete_model = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
world_properties = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)
failures = []


def check(name, ok, detail):
    print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}", flush=True)
    if not ok:
        failures.append(name)


def xy(model):
    p = link_state(f"{model}::chassis", "world").link_state.pose.position
    return p.x, p.y


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def push(model, seconds, fx=PUSH_N):
    wrench(f"{model}::chassis", "", Point(0, 0, 0), Wrench(force=Vector3(fx, 0, 0)), rospy.Time(0),
           rospy.Duration(seconds))


def wait_held(value, timeout):
    t0 = rospy.get_time()
    while state["held"] is not value and rospy.get_time() - t0 < timeout:
        rospy.sleep(0.05)
    return state["held"] is value


check("holds after start", wait_held(True, 10.0), f"state {state['held']} 10 s of sim time after start")
z = {m: link_state(f"{m}::chassis", "world").link_state.pose.position.z for m in ("braked", "locked")}
check("holds once settled", abs(z["braked"] - z["locked"]) < 0.001,
      f"held at z {z['braked']:.4f}, the unbraked twin rests at {z['locked']:.4f}")

# 1. a constant sideways push below the wheels' friction: the braked base stays, the locked twin shows the creep
start = {m: xy(m) for m in ("braked", "locked")}
push("braked", 20.0)
push("locked", 20.0)
rospy.sleep(20.5)
moved = {m: dist(start[m], xy(m)) for m in start}
check("held under a push", moved["braked"] < 0.001,
      f"braked base moved {moved['braked'] * 1000:.2f} mm in 20 s of {PUSH_N} N "
      f"(unbraked twin with locked wheels: {moved['locked'] * 1000:.2f} mm)")

# 2. a drive command releases the brake at once; with free wheels the same push rolls the base
cmd.publish(Twist(linear=Vector3(0.2, 0, 0)))
check("released by a command", wait_held(False, 1.0), f"state {state['held']} after one command of 0.2 m/s")
before = xy("braked")
t_end = rospy.get_time() + 2.0
push("braked", 2.0)
while rospy.get_time() < t_end:
    cmd.publish(Twist(linear=Vector3(0.2, 0, 0)))
    rospy.sleep(0.1)
rolled = dist(before, xy("braked"))
check("rolls freely while released", rolled > 0.05 and state["held"] is False,
      f"moved {rolled * 100:.1f} cm in 2 s of {PUSH_N} N with commands, state {state['held']}")

# 3. no more commands: once the base has rested brake_after_s it holds again, where it stands
cmd.publish(Twist())
check("holds again after rest", wait_held(True, 10.0), f"state {state['held']} within 10 s after the last command")
at_hold = xy("braked")
rospy.sleep(1.0)
check("holds where it stopped", dist(at_hold, xy("braked")) < 0.001,
      f"moved {dist(at_hold, xy('braked')) * 1000:.2f} mm in the 1 s after it engaged")
push("braked", 3.0)
rospy.sleep(3.5)
check("held again under a push", dist(at_hold, xy("braked")) < 0.001,
      f"moved {dist(at_hold, xy('braked')) * 1000:.2f} mm in 3 s of {PUSH_N} N")

# 4. a teleport while held: held where it landed, not pulled back
here = link_state("braked::chassis", "world").link_state.pose
target = (here.position.x, here.position.y + 0.5)
ms = ModelState(model_name="braked", reference_frame="world")
ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = target[0], target[1], here.position.z - 0.2
ms.pose.orientation = here.orientation
set_model(ms)
rospy.sleep(2.0)
check("teleport held where it landed", dist(target, xy("braked")) < 0.01 and state["held"] is True,
      f"{dist(target, xy('braked')) * 1000:.1f} mm from the teleport target 2 s later, state {state['held']}")

# 4b. twenty teleports in a row while held (gazebo_ros sets the pose from its own thread, during the steps)
errors = []
for i in range(20):
    here = link_state("braked::chassis", "world").link_state.pose
    target = (here.position.x + 0.3 * (1 if i % 2 else -1), here.position.y - 0.1)
    ms.pose.position.x, ms.pose.position.y, ms.pose.position.z = target[0], target[1], here.position.z - 0.2
    ms.pose.orientation = here.orientation
    set_model(ms)
    rospy.sleep(0.5)
    errors.append(dist(target, xy("braked")))
check("teleports land", max(errors) < 0.01 and state["held"] is True,
      f"worst of 20: {max(errors) * 1000:.1f} mm from the target, state {state['held']}")

# 5. a world reset releases the brake, puts the base back where it started and holds again after the wait; the
# unbraked twin, moved away too, shows how well gazebo_ros's reset puts back a model without the brake
twin = ModelState(model_name="locked", reference_frame="world")
twin.pose.position.x, twin.pose.position.y = start["locked"][0] + 1.5, start["locked"][1]
twin.pose.orientation.w = 1.0
set_model(twin)
rospy.sleep(1.0)
n = len(state["changes"])
reset_world()
t0 = time.monotonic()
while time.monotonic() - t0 < 30 and True not in state["changes"][n + 1:]:
    time.sleep(0.05)
check("reset releases and holds again", state["changes"][n:n + 2] == [False, True],
      f"state changes after the reset: {state['changes'][n:]}")
check("reset puts the base back", dist(start["braked"], xy("braked")) < 0.01,
      f"{dist(start['braked'], xy('braked')) * 1000:.1f} mm from where it started (unbraked twin moved 1.5 m away "
      f"before the reset: {dist(start['locked'], xy('locked')) * 1000:.1f} mm)")

# 6. the held model is deleted: gzserver lives on
wait_held(True, 10.0)
delete_model("braked")
time.sleep(2.0)
try:
    names = world_properties().model_names
    check("delete while held", "braked" not in names, f"gzserver answers, models {names}")
except rospy.ServiceException as e:
    check("delete while held", False, f"gzserver gone: {e}")

print("RESULT", "FAIL " + ", ".join(failures) if failures else "PASS", flush=True)
sys.exit(1 if failures else 0)
