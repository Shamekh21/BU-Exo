"""
BU-Exo - makes BU-Exo_Walk.ttt: a CoppeliaSim scene of the full-size machine that walks by itself.

Open the scene (double-click OPEN_WALK_SCENE.bat) and both legs walk at once,
with the measured step of OpenSim subject01 (the same table the real machine follows), left leg half a step behind.
No Start button, no Python, no web page: the walking is a small Lua script saved inside the scene.

This is a picture of the motion (kinematic): the joints are placed at the angles of the step.
For weight, gravity, motor torque and the sensor fault, use the control page (Digital twin > CoppeliaSim).

Run once, with CoppeliaSim open:   python make_walk_scene.py
"""
import json, math, os, sys, time
from coppelia_exo import HERE, GaitRef, connect, load_gait
import coppelia_machine as cm

SCENE = os.path.join(HERE, "BU-Exo_Walk.ttt")
PERIOD = 3.0        # seconds per step in the scene (the real walking step is 1.235 s; slower reads better on a screen)
N = 100             # points per step saved in the scene

LUA = r"""-- BU-Exo: walks the full-size machine with the measured step (OpenSim subject01). Made by make_walk_scene.py
if sim == nil then sim = require('sim') end
local H = {__H__}
local K = {__K__}
local T = __T__
local J, t0 = nil, nil
local function now()
  if sim.getSystemTime then return sim.getSystemTime() end
  return sim.getSystemTimeInMs(-1) / 1000
end
local function find()
  J = {}
  for _, h in ipairs(sim.getObjectsInTree(sim.handle_scene)) do
    local a = sim.getObjectAlias(h)
    if a == 'BUExo_hip_r' then J.rh = h elseif a == 'BUExo_knee_r' then J.rk = h
    elseif a == 'BUExo_hip_l' then J.lh = h elseif a == 'BUExo_knee_l' then J.lk = h end
  end
end
local function at(tab, u)
  local n = #tab; local x = (u % 1) * n; local i = math.floor(x); local f = x - i
  local a = tab[(i % n) + 1]; local b = tab[((i + 1) % n) + 1]
  return (a + (b - a) * f) * math.pi / 180
end
local function pose()
  if J == nil or J.rh == nil then find() end
  if J.rh == nil then return end
  if t0 == nil then t0 = now() end
  local t = now() - t0
  local soft = math.min(1, t / 2); soft = soft * soft * (3 - 2 * soft)
  local u = t / T
  sim.setJointPosition(J.rh, soft * at(H, u)); sim.setJointPosition(J.rk, soft * at(K, u))
  sim.setJointPosition(J.lh, soft * at(H, u + 0.5)); sim.setJointPosition(J.lk, soft * at(K, u + 0.5))
end
function sysCall_init() find() end
function sysCall_nonSimulation() pose() end
function sysCall_actuation() pose() end
function sysCall_sensing() pose() end
"""


def lua_list(a): return ",".join(f"{x:.2f}" for x in a)


def attach(sim, code, parent):
    """customization script on the stand; CoppeliaSim 4.8+ first, then the older API"""
    try:
        s = sim.createScript(sim.scripttype_customization, code, 0, "lua")
        sim.setObjectParent(s, parent, False); return "createScript"
    except Exception:
        pass
    s = sim.addScript(sim.scripttype_customization)
    sim.setScriptStringParam(s, sim.scriptstringparam_text, code)
    sim.associateScriptWithObject(s, parent); return "addScript"


def main():
    hip, knee, stride = load_gait(); R = GaitRef(hip, knee, stride, 6)
    H = [R._f(R.h, i / N) for i in range(N)]; K = [R._f(R.k, i / N) for i in range(N)]
    print("Connecting to CoppeliaSim (it must be open) ...", flush=True)
    client, sim = connect()
    sim.stopSimulation()
    while sim.getSimulationState() != sim.simulation_stopped: time.sleep(.05)
    P, J = cm.build(sim)
    for h in sim.getObjectsInTree(sim.handle_scene):                     # nothing falls: every shape is static, every joint follows the script
        a = sim.getObjectAlias(h)
        if not a.startswith("BUExo_"): continue
        try:
            if sim.getObjectType(h) == sim.object_shape_type: sim.setObjectInt32Param(h, sim.shapeintparam_static, 1)
        except Exception: pass
    for h in J.values():
        try: sim.setJointMode(h, sim.jointmode_kinematic, 0)
        except Exception:
            try: sim.setObjectInt32Param(h, sim.jointintparam_dynctrlmode, sim.jointdynctrl_free)
            except Exception: pass
    base = [h for h in sim.getObjectsInTree(sim.handle_scene) if sim.getObjectAlias(h) == "BUExo_stand"][0]
    code = LUA.replace("__H__", lua_list(H)).replace("__K__", lua_list(K)).replace("__T__", str(PERIOD))
    how = attach(sim, code, base)
    sim.saveScene(SCENE)
    print(f"Saved {SCENE} ({how}). The legs walk now; this is how the scene opens next time.", flush=True)
    # check that it really walks: read the right knee twice
    a = sim.getJointPosition(J["rk"]); time.sleep(1.0); b = sim.getJointPosition(J["rk"])
    print(f"right knee {math.degrees(a):.1f} deg -> {math.degrees(b):.1f} deg after 1 s: {'WALKING' if abs(a - b) > 1e-3 else 'NOT MOVING'}", flush=True)


if __name__ == "__main__":
    main()
