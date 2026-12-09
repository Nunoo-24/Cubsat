"""C6 -> actual C4/C5 -> coupled plant, using the separate actual S2/S3 path.
Hypothetical inertias/gains/noise, ideal wheel encoders; no hardware evidence.
"""
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
import random
import sys

sys.path.insert(0, sys.argv[2])
from Simulator.native_application import NativeApplication, ApplicationReference, SampleStamp
from Simulator.native_bridge import NativeAttitude
from Simulator.dynamics.three_axis import (Parameters3D, ThreeWheelPlant, InitialState3D, AppliedTorques3D,
                                           inverse_rotate_vector, quaternion_from_euler)

LIB = str(Path(sys.argv[1]).resolve())
BASE = dict(runtime_directory=str(Path(sys.argv[3]).parent), axes=((1,0,0),(0,1,0),(0,0,1)),
            max_torque=(0.05,)*3, max_speed=(400,)*3, command_max_age_us=20000, feedback_max_age_us=20000,
            angle_gain=(1.5,)*3, rate_gain=(0.12,0.15,0.18), max_rate=(0.8,)*3, attitude_max_age_us=20000)
APP = dict(BASE, wheel_kp=(0.025,)*3, wheel_ki=(0.25,)*3, integral_limit=(0.2,)*3,
           max_step_us=20000, reference_timeout_us=100000)
FIELD = (25e-6,0,-40e-6)


def angle(a, b):
    return 2*math.acos(min(1,abs(sum(x*y for x,y in zip(a,b)))))


class Rig:
    def __init__(self):
        self.sensing = NativeAttitude(LIB, **BASE, max_dt_us=20000, magnetic_reference_world_T=FIELD)
        self.application = NativeApplication(LIB, **APP)
        self.plant = ThreeWheelPlant(Parameters3D.hypothetical_orthogonal(), InitialState3D(), run_id="C6")
        self.rng = random.Random(601)
        self.goal = ApplicationReference("standby",0,SampleStamp(0))
        self.sequence, self.last_select = 0, 0
        self.last, self.log, self.events = None, [], []

    def tick(self, action="none", *, renew=True, fault=0, no_imu=False, attitude_source=1, override=None):
        truth = self.plant.snapshot()
        now = truth.simulation_time_us
        gyro = tuple(w+b+self.rng.gauss(0,0.0003) for w,b in zip(truth.body_rate_rad_s,(0.001,-0.0015,0.0005)))
        accel = tuple(x+self.rng.gauss(0,0.01) for x in inverse_rotate_vector(truth.quaternion_wxyz,(0,0,9.80665)))
        mag = tuple(x+self.rng.gauss(0,0.1e-6) for x in inverse_rotate_vector(truth.quaternion_wxyz,FIELD))
        # C5 bridge operation=0 runs only the actual S2/S3 pipeline, not a
        # competing controller. No plant quaternion enters NativeApplication.
        estimate = self.sensing.step(now,10000,gyro_sensor_rad_s=gyro,specific_force_sensor_m_s2=accel,
                    magnetic_sensor_T=mag,relative_wheel_rad_s=truth.wheel_speed_relative_rad_s,
                    imu_timestamp_us=now,mag_timestamp_us=now,wheel_timestamp_us=now,
                    imu_status=0 if no_imu else 1,mag_status=0 if no_imu else 1)
        if action == "none" and renew and self.last and self.last.armed and now-self.last_select >= 50000:
            action = "select"
        reference = None
        if action == "select":
            reference = override or replace(self.goal,sequence=self.sequence,stamp=SampleStamp(now))
            self.sequence += 1
        out = self.application.step(now,10000,uptime_ms=now//1000,
                    attitude_stamp=SampleStamp(estimate.estimate_timestamp_us,source=attitude_source,validity=estimate.estimate_validity),
                    estimated_wxyz=estimate.estimated_wxyz,estimated_body_rate_rad_s=estimate.estimated_body_rate_rad_s,
                    wheel_stamp=SampleStamp(now),relative_wheel_rad_s=truth.wheel_speed_relative_rad_s,
                    fault_mask=fault,action=action,reference=reference)
        if action == "select" and out.reply == "accepted":
            self.last_select = now
        if action != "none" and (action != "select" or out.reply != "accepted" or override):
            self.events.append(dict(t_us=now,action=action,mode=out.mode,stop=out.stop,reply=out.reply,armed=out.armed))
        assert max(abs(u) for u in out.actuation.motor_torque_nm) <= 0.05
        if not out.armed:
            assert out.actuation.motor_torque_nm == (0,0,0) and out.mode == "standby"
        self.log.append(dict(t_us=now,mode=out.mode,armed=out.armed,stop=out.stop,
                             torque_x=out.actuation.motor_torque_nm[0],torque_y=out.actuation.motor_torque_nm[1],
                             torque_z=out.actuation.motor_torque_nm[2],limited=out.actuation.limited_mask,
                             estimator_validity=estimate.estimate_validity))
        net = tuple(u-1e-5*w for u,w in zip(out.actuation.motor_torque_nm,truth.wheel_speed_relative_rad_s))
        truth = self.plant.step(10000,AppliedTorques3D(net))
        assert truth.simulation_time_us == out.actuation.next_us
        assert max(abs(x) for x in truth.angular_momentum_world_kg_m2_rad_s) < 1e-9
        self.last = out
        return out

    def select(self, mode, **goals):
        self.goal = ApplicationReference(mode,0,SampleStamp(0),**goals)
        out = self.tick("select")
        assert out.reply == "accepted" and not out.armed and out.mode == "standby"
        out = self.tick("arm")
        assert out.reply == "accepted" and out.armed and out.mode == mode

    def close(self):
        self.application.close()
        self.sensing.close()


rig = Rig()
try:
    for _ in range(300):
        assert not rig.tick().armed
    rig.select("wheel_speed",wheel_rad_s=(10,-8,6))
    for _ in range(200):
        assert rig.tick().armed
    wheel_error = max(abs(a-b) for a,b in zip(rig.plant.snapshot().wheel_speed_relative_rad_s,(10,-8,6)))
    assert wheel_error < 0.01, wheel_error
    rig.select("body_rate",body_rate_rad_s=(0,0,0))
    for _ in range(300):
        assert rig.tick().armed
    body_rate = math.hypot(*rig.plant.snapshot().body_rate_rad_s)
    assert body_rate < 0.01, body_rate
    target = quaternion_from_euler(0,0,math.pi/4)
    rig.select("attitude",body_to_world=target)
    for _ in range(500):
        assert rig.tick().armed
    attitude_error = angle(target,rig.plant.snapshot().quaternion_wxyz)*180/math.pi
    assert attitude_error < 1, attitude_error
    # Invalid target cannot change mode or reset the accepted lease.
    now = rig.plant.snapshot().simulation_time_us
    bad = ApplicationReference("wheel_speed",rig.sequence,SampleStamp(now),wheel_rad_s=(401,0,0))
    out = rig.tick("select",override=bad)
    assert out.reply == "invalid_reference" and out.armed and out.mode == "attitude"
    out = rig.tick(fault=1)
    assert out.stop == "driver_fault" and out.fault_latched and not out.armed
    assert rig.tick().fault_latched
    assert rig.tick("arm").reply == "fault_latched"
    assert not rig.tick("clear_fault").fault_latched
    assert not rig.tick().armed
    rig.select("attitude",body_to_world=target)
    out = rig.tick(attitude_source=2)
    assert out.stop == "attitude_feedback" and out.fault_latched
    rig.tick("clear_fault")
    rig.select("attitude",body_to_world=target)
    for _ in range(4):
        out = rig.tick(no_imu=True)
    assert out.stop == "attitude_feedback" and out.fault_latched
    rig.tick("clear_fault")
    rig.select("attitude",body_to_world=target)
    for _ in range(12):
        out = rig.tick(renew=False)
    assert out.stop == "reference_expired" and out.fault_latched
    modes = sorted(set(row["mode"] for row in rig.log))
    assert modes == ["attitude","body_rate","standby","wheel_speed"]
    result = dict(evidence="compiled C6/C4/C5 and S2/S3 with hypothetical coupled plant, noisy sensors and ideal encoders",
                  modes=modes,wheel_max_error_rad_s=wheel_error,body_rate_norm_rad_s=body_rate,
                  final_attitude_error_deg=attitude_error,control_opportunities=len(rig.log),
                  limited_opportunities=sum(bool(row["limited"]) for row in rig.log),events=rig.events)
    output = Path(sys.argv[4])
    output.write_text(json.dumps(result,indent=2),encoding="utf-8")
    with output.with_suffix(".csv").open("w",newline="",encoding="utf-8") as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rig.log[0]))
        writer.writeheader();writer.writerows(rig.log)
    print(json.dumps(result))
finally:
    rig.close()

# Instance/time/reset checks use explicitly declared canonical fixtures.
with NativeApplication(LIB,**APP) as a, NativeApplication(LIB,**APP) as b:
    def step(core,now,action="none",ref=None,epoch=0):
        return core.step(now,10000,uptime_ms=9,attitude_stamp=SampleStamp(now,epoch),estimated_wxyz=(1,0,0,0),
                         estimated_body_rate_rad_s=(0,0,0),wheel_stamp=SampleStamp(now,epoch),relative_wheel_rad_s=(0,0,0),
                         action=action,reference=ref)
    ref = ApplicationReference("wheel_speed",0,SampleStamp(0),wheel_rad_s=(0.1,0,0))
    assert step(a,0,"select",ref).reply == "accepted"
    assert not step(b,0).armed
    assert step(a,10000,"arm").armed
    assert not step(b,10000).armed
    assert step(a,20001).stop == "timing"
    assert step(a,20000,"clear_fault").fault_latched
    a.reset(1)
    assert not step(a,0,epoch=1).fault_latched
    assert step(a,10000,"select",ref,1).reply == "invalid_reference" # old epoch cannot arm
    newer = replace(ref,stamp=SampleStamp(20000,1))
    assert step(a,20000,"select",newer,1).reply == "accepted"
    assert step(a,30000,"arm",epoch=1).armed
