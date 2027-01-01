"""Write ``fpv31.xml``, the JSBSim model of the owner's FPV31 flying wing (D-031).

Run: ``pixi run python -m aircraft.fpv31.make_model``

Every number has its source beside it; ESTIMATE means that nobody measured or computed it.
The data and the motor model are copied from INAV-FIT, ``aircraft/fpv31/fpv31.py`` at 5d669b2
(D-006), which took them from the owner's FPV31 repository at 39984e2. The factors that file
has for X-Plane are left out.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from itertools import pairwise
from pathlib import Path

MODEL = Path(__file__).with_name("fpv31.xml")
Points = Sequence[tuple[float, float]]
RHO, G = 1.225, 9.81

# --- Size and weight: the AVL model (FPV31-toe0.avl) and INAV-FIT ---
AREA_M2, CHORD_M, SPAN_M = 0.236732, 0.303559, 0.784
CG_M = 0.187  # behind the nose
NEUTRAL_POINT_M = 0.2048  # AVL
MASS_KG = 0.749  # 564 g weighed without the battery; the battery is an ESTIMATE
IXX, IYY, IZZ = 0.0090, 0.0096, 0.0185  # kg m2, ESTIMATE of where the weight sits

# --- Stability, per radian, AVL at 4 deg of alpha ---
CL_ALPHA = 0.2024 / math.radians(4)
CM_ALPHA = -CL_ALPHA * (NEUTRAL_POINT_M - CG_M) / CHORD_M
CN_BETA = math.degrees(0.000217)
CL_BETA = math.degrees(-0.001798)  # roll from sideslip
CN_R, CL_P = -0.0152, -0.282

# --- Elevons, per radian, trailing edge up positive: nose up, and less lift ---
# From AVL's trimmed level flight at 719 g: alpha 4.2 deg and elevons 1.6 deg at 16 m/s,
# 2.7 and 1.0 deg at 20 m/s.
CM_ELEVATOR = 0.45
CL_ELEVATOR = -0.85
# From the feed-forward of the owner's tuned aircraft: 40 % roll gives 85 deg/s at 20 m/s.
CL_AILERON = -CL_P * math.radians(85) * SPAN_M / (2 * 20) / math.radians(0.4 * 15)
TRAVEL_DEG = 30.0  # of one elevon; roll and pitch have half of it each
SERVO_RAD_S = 20.0  # first-order lag, ESTIMATE

# --- ESTIMATE, all of these. AVL has them: FPV31/CAD/aero/avl/work/derivs.csv ---
CM_Q = -1.1
CY_BETA = -0.05
CL_R_PER_CL = 0.30  # roll from yaw rate grows with lift
CN_P_PER_CL = -0.10  # yaw from roll rate as well

# --- Drag: the owner's performance study with the square leading edge, as flown ---
LEVEL_CD: Points = ((10, 0.0767), (12, 0.0512), (14, 0.0417), (16, 0.0362), (20, 0.0309),
                    (25, 0.0287))  # fmt: skip
SQUARE_CD = (0.020, 0.030)  # offset, and per unit of lift coefficient
EXTRA_CD = 0.012  # makes the top speed the 26.8 m/s the owner measured by GPS
BREAK_CL = 0.60  # where the lift of the square section breaks
PLATE_FROM_DEG = 25.0  # a stalled flat plate from here on, ESTIMATE
PLATE_CD0 = 0.03  # ESTIMATE

# --- Motor: 2306 2450 kV on 3S with a 7x6 ---
MOTOR_KV, BATTERY_V = 2450.0, 11.1
PROP_D_M, PROP_PITCH_M = 7 * 0.0254, 6 * 0.0254
RESISTANCE_OHM, IDLE_A = 0.08, 1.0  # ESTIMATE
PROP_CT, PROP_CP = 0.10, 0.05  # ESTIMATE
ZERO_THRUST_J = 1.15 * PROP_PITCH_M / PROP_D_M  # ESTIMATE
PROP_M = 0.345
MOTOR_RAD_S = 15.0  # lag of the thrust, ESTIMATE

# --- Three small wheels, which the real aircraft does not have: it is thrown ---
GROUND_DROP_M = 0.125
WHEELS = {"NOSE": (0.040, 0.0), "LEFT": (0.230, -0.090), "RIGHT": (0.230, 0.090)}


def interpolate(points: Points, x: float) -> float:
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in pairwise(points):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return points[-1][1]


def level_cl(speed_ms: float) -> float:
    return MASS_KG * G / (0.5 * RHO * speed_ms**2 * AREA_M2)


def level_cd(speed_ms: float) -> float:
    cl = level_cl(speed_ms)
    return interpolate(LEVEL_CD, speed_ms) + SQUARE_CD[0] + SQUARE_CD[1] * cl + EXTRA_CD


def coefficients(alpha_deg: float) -> tuple[float, float, float]:
    """Lift, drag and pitching moment about the centre of gravity, elevons at neutral."""
    a = math.radians(abs(alpha_deg))
    cl = min(CL_ALPHA * a, BREAK_CL)
    drag = sorted((level_cl(v), level_cd(v)) for v, _ in LEVEL_CD)
    cd, cm = interpolate(drag, cl), CM_ALPHA * a
    break_deg = math.degrees(BREAK_CL / CL_ALPHA)
    share = min(max((abs(alpha_deg) - break_deg) / (PLATE_FROM_DEG - break_deg), 0.0), 1.0)
    if share:
        plate_cl, plate_cd = math.sin(2 * a), PLATE_CD0 + 2 * math.sin(a) ** 2
        normal = plate_cl * math.cos(a) + plate_cd * math.sin(a)
        centre = interpolate(((25.0, 0.40), (90.0, 0.50), (180.0, 0.75)), abs(alpha_deg))
        plate_cm = -normal * (centre - 0.25 + (NEUTRAL_POINT_M - CG_M) / CHORD_M)
        cm = CM_ALPHA * math.radians(min(abs(alpha_deg), break_deg))
        cl, cd, cm = (
            c + (p - c) * share for c, p in ((cl, plate_cl), (cd, plate_cd), (cm, plate_cm))
        )
    return (cl, cd, cm) if alpha_deg >= 0 else (-cl, cd, -cm)


def thrust_n(speed_ms: float, throttle: float) -> float:
    """At the speed of rotation where the motor's and the propeller's torque balance."""
    volts = BATTERY_V * throttle
    if volts <= IDLE_A * RESISTANCE_OHM:
        return 0.0
    torque_per_a = 60 / (2 * math.pi * MOTOR_KV)

    def shape(n: float) -> tuple[float, float]:
        j = min(speed_ms / (n * PROP_D_M) / ZERO_THRUST_J, 1.0)
        return PROP_CT * (1 - j), PROP_CP * (1 - 0.55 * j**2)  # ESTIMATE

    low, high = 1e-3, MOTOR_KV * volts / 60
    for _ in range(60):
        n = (low + high) / 2
        current = shape(n)[1] * RHO * n**2 * PROP_D_M**5 / (2 * math.pi) / torque_per_a + IDLE_A
        faster = (volts - current * RESISTANCE_OHM) * MOTOR_KV / 60 > n
        low, high = (n, high) if faster else (low, n)
    return shape(n)[0] * RHO * n**2 * PROP_D_M**4


def _curve(name: str, pick: Callable[[float], float]) -> str:
    alphas = [*range(-180, -30, 15), *range(-30, 31, 2), *range(45, 181, 15)]
    rows = "\n".join(f"      {math.radians(a):9.5f} {pick(a):9.5f}" for a in alphas)
    return f"""  <function name="aero/{name}">
   <table>
    <independentVar>aero/alpha-rad</independentVar>
    <tableData>
{rows}
    </tableData>
   </table>
  </function>"""


def _thrust_table() -> str:
    throttles = [k / 10 for k in range(11)]
    rows = [" " * 12 + " ".join(f"{t:8.2f}" for t in throttles)]
    for speed in range(0, 45, 5):
        values = " ".join(f"{thrust_n(speed, t) / 4.448222:8.4f}" for t in throttles)
        rows.append(f"    {speed / 0.3048:8.3f} {values}")
    return "\n".join(rows)


def _axis(axis: str, length: str, terms: Sequence[str]) -> str:
    size = "".join(
        f"<property>{p}</property>" for p in ("aero/qbar-psf", "metrics/Sw-sqft", length) if p
    )
    body = "\n".join(f"     {t}" for t in terms)
    if len(terms) > 1:
        body = f"    <sum>\n{body}\n    </sum>"
    return f"""  <axis name="{axis}">
   <function name="aero/total-{axis.lower()}">
    <product>{size}
{body}
    </product>
   </function>
  </axis>"""


def _term(value: float, *properties: str) -> str:
    names = "".join(f"<property>{p}</property>" for p in properties)
    return f"<product><value>{value:.5f}</value>{names}</product>"


def model_xml() -> str:
    roll_rate = ("velocities/p-aero-rad_sec", "aero/bi2vel")
    yaw_rate = ("velocities/r-aero-rad_sec", "aero/bi2vel")
    wheels = "\n".join(
        f"""  <contact type="BOGEY" name="{name}">
   <location unit="M"><x>{x}</x><y>{y}</y><z>{-GROUND_DROP_M}</z></location>
   <static_friction>0.8</static_friction><dynamic_friction>0.5</dynamic_friction>
   <rolling_friction>0.03</rolling_friction>
   <spring_coeff unit="N/M">500</spring_coeff><damping_coeff unit="N/M/SEC">5</damping_coeff>
   <max_steer unit="DEG">0</max_steer><brake_group>NONE</brake_group><retractable>0</retractable>
  </contact>"""
        for name, (x, y) in WHEELS.items()
    )
    elevons = "\n".join(
        f"""   <lag_filter name="fcs/elevon-{side}-rad">
    <input>fcs/elevon-{side}-target-rad</input><c1>{SERVO_RAD_S}</c1>
   </lag_filter>"""
        for side in ("left", "right")
    )
    targets = "\n".join(
        f"""   <pure_gain name="fcs/elevon-{side}-target-rad">
    <input>fcs/elevon-{side}-cmd</input><gain>{math.radians(TRAVEL_DEG):.6f}</gain>
   </pure_gain>"""
        for side in ("left", "right")
    )
    here = "<x>{x}</x><y>0</y><z>0</z>"
    cg = here.format(x=CG_M)
    axes = "\n".join([
        _axis("LIFT", "", [
            "<property>aero/cl-alpha</property>",
            _term(CL_ELEVATOR, "fcs/elevator-rad"),
        ]),
        _axis("DRAG", "", ["<property>aero/cd-alpha</property>"]),
        _axis("SIDE", "", [_term(CY_BETA, "aero/beta-rad")]),
        _axis("ROLL", "metrics/bw-ft", [
            _term(CL_BETA, "aero/beta-rad"),
            _term(CL_P, *roll_rate),
            _term(CL_R_PER_CL, "aero/cl-alpha", *yaw_rate),
            _term(CL_AILERON, "fcs/aileron-rad"),
        ]),
        _axis("PITCH", "metrics/cbarw-ft", [
            "<property>aero/cm-alpha</property>",
            _term(CM_Q, "velocities/q-aero-rad_sec", "aero/ci2vel"),
            _term(CM_ELEVATOR, "fcs/elevator-rad"),
        ]),
        _axis("YAW", "metrics/bw-ft", [
            _term(CN_BETA, "aero/beta-rad"),
            _term(CN_R, *yaw_rate),
            _term(CN_P_PER_CL, "aero/cl-alpha", *roll_rate),
        ]),
    ])  # fmt: skip
    curves = "\n".join(
        _curve(name, lambda a, k=k: coefficients(a)[k])  # type: ignore[misc]
        for k, name in enumerate(("cl-alpha", "cd-alpha", "cm-alpha"))
    )
    return f"""<?xml version="1.0"?>
<!-- Generated by make_model.py, where the sources are. Do not edit. -->
<fdm_config name="fpv31" version="2.0" release="BETA">
 <fileheader>
  <author>autopilot-fit</author><filecreationdate>2027-01-01</filecreationdate>
  <version>1</version><description>FPV31 flying wing, 749 g</description>
 </fileheader>
 <metrics>
  <wingarea unit="M2">{AREA_M2}</wingarea><wingspan unit="M">{SPAN_M}</wingspan>
  <chord unit="M">{CHORD_M}</chord>
  <location name="AERORP" unit="M">{cg}</location>
  <location name="EYEPOINT" unit="M">{cg}</location>
 </metrics>
 <mass_balance>
  <ixx unit="KG*M2">{IXX}</ixx><iyy unit="KG*M2">{IYY}</iyy><izz unit="KG*M2">{IZZ}</izz>
  <emptywt unit="KG">{MASS_KG}</emptywt>
  <location name="CG" unit="M">{cg}</location>
 </mass_balance>
 <ground_reactions>
{wheels}
 </ground_reactions>
 <external_reactions>
  <force name="motor" frame="BODY">
   <location unit="M">{here.format(x=PROP_M)}</location>
   <direction><x>1</x><y>0</y><z>0</z></direction>
  </force>
 </external_reactions>
 <flight_control name="elevons and motor">
  <property>fcs/elevon-left-cmd</property>
  <property>fcs/elevon-right-cmd</property>
  <property>fcs/motor-cmd</property>
  <channel name="elevons">
{targets}
{elevons}
   <fcs_function name="fcs/elevator-rad"><function><product><value>0.5</value>
    <sum><property>fcs/elevon-left-rad</property><property>fcs/elevon-right-rad</property></sum>
   </product></function></fcs_function>
   <fcs_function name="fcs/aileron-rad"><function><product><value>0.5</value>
    <difference>
     <property>fcs/elevon-right-rad</property><property>fcs/elevon-left-rad</property>
    </difference>
   </product></function></fcs_function>
  </channel>
  <channel name="motor">
   <fcs_function name="fcs/thrust-target-lbs"><function><table>
    <independentVar lookup="row">velocities/vtrue-fps</independentVar>
    <independentVar lookup="column">fcs/motor-cmd</independentVar>
    <tableData>
{_thrust_table()}
    </tableData>
   </table></function></fcs_function>
   <lag_filter name="fcs/thrust-lbs">
    <input>fcs/thrust-target-lbs</input><c1>{MOTOR_RAD_S}</c1>
    <output>external_reactions/motor/magnitude</output>
   </lag_filter>
  </channel>
 </flight_control>
 <aerodynamics>
{curves}
{axes}
 </aerodynamics>
</fdm_config>
"""


if __name__ == "__main__":
    MODEL.write_text(model_xml(), encoding="utf-8", newline="\n")
    print(f"wrote {MODEL}")
