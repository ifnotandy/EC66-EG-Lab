"""ORA passive observation only. No implicit device access on import or construction."""
import math
from pathlib import Path
import numpy as np
from ora.cell.adapter import ArmReading
from ora.cell.config import check_against
from ora.cell.errors import CellError

SERIALS = {"cam_high":"036522071980","cam_wrist":"046122250226"}
BUS = {"arm":"tcp://192.168.1.200:8055"}

def refuse(*args, **kwargs):
    raise CellError("EC66 observation only. No motion, reset, calibration or emergency-stop capability.")

class PassiveBus:
    # A CAN receiver count cannot prove exclusive access to a TCP controller.
    receivers = traffic = interface = staticmethod(refuse)

class Cameras:
    reset = staticmethod(refuse)
    def __init__(self, replay):
        self.replay = replay
    def connected(self):
        if self.replay:
            return set()
        from ora.cell.cameras.realsense import REALSENSE
        return REALSENSE.connected()
    def busy(self, serials):
        if self.replay:
            return {s:"archive only" for s in serials}
        from ora.cell.cameras.realsense import REALSENSE
        return REALSENSE.busy(serials)
    def open(self, role, serial, mount):
        if self.replay:
            raise CellError("No depth in archived RGB. Use adapter.frame() instead.")
        if SERIALS.get(role)!=serial or EC66.camera_mounts.get(role)!=mount:
            raise CellError("Camera role or serial mismatch")
        from .live import Camera
        return Camera(serial, mount)

def reading(q, raw, limits, fault=0):
    q=np.asarray(q,dtype=float)
    if q.shape!=(6,) or not np.isfinite(q).all() or not math.isfinite(raw):
        raise CellError("Invalid joint or gripper feedback")
    opening=None
    status={}
    if limits:
        try:
            low,high=map(float,limits["arm"])
        except (KeyError,TypeError,ValueError) as e:
            raise CellError("Expected arm: [closed, open]") from e
        if not (math.isfinite(low) and math.isfinite(high) and low<high):
            raise CellError("Invalid gripper limits")
        if low<=raw<=high:
            opening=(raw-low)/(high-low)
        else:
            status["eg"]="outside calibrated limits"
    return {"arm":ArmReading(q=q,gripper_raw=float(raw),gripper_opening=opening,
            faults={"eg":str(fault)} if fault else {},status=status)}

class Reader:
    def __init__(self, adapter, limits):
        self.adapter,self.limits,self.closed=adapter,limits,False
    def read(self):
        if self.closed:
            raise CellError("Closed reader")
        if self.adapter.replay:
            f=self.adapter.frame(images=False)
            return reading(f["q_rad"],f["position"],self.limits)
        from .live import sample
        q,eg=sample()
        return reading(q,eg["position"],self.limits,eg["fault"])
    def close(self):
        self.closed=True

class EC66:
    environment="ec66"
    model="elite_ec66_eg"
    arms=("arm",)
    buses=BUS
    camera_mounts={"cam_high":"fixed_world","cam_wrist":"end_effector"}
    wrist_cameras={"cam_wrist":"arm"}
    joint_names=tuple("joint%d"%i for i in range(1,7))
    control_hz=100.
    tracking_stop_rad=finger_open_m=0.0  # unavailable, never motion settings
    foreign_controller_markers=("teleop_vr.py","deploy_policy_control.py","teleop_eg_left_j4.py")
    reach_seed_offset=np.zeros(6)
    reach_offset_limit_rad=np.zeros(6)
    wrist_image_occluded=()
    bus=PassiveBus()
    take_over=disable_all=calibrate_grippers=kinematics=calibration_offsets=staticmethod(refuse)

    def __init__(self, config, replay):
        self.config,self.replay=config,replay
        self.camera_driver=Cameras(replay)
        self.episode,self.index=60,122
        if (config.model!=self.model or config.environment!=self.environment or
            config.buses!=BUS or config.serials!=SERIALS or check_against(config,self) or
            not config.operator_present_required or replay!=(config.sim_state is not None) or
            config.cell_id!=("andy-ec66-replay" if replay else "andy-ec66-readonly")):
            raise CellError("Wrong station, mode, camera mapping or safety configuration")

    def open_reader(self,gripper_limits):
        return Reader(self,gripper_limits)

    def facts(self):
        return [("Station","EC66 + EG"),("Source","HDF5" if self.replay else "passive live"),
                ("Motion","Unavailable. No automatic reset, no software emergency stop.")]

    def seek(self,episode,index):
        if not self.replay or any(type(x)!=int or x<0 for x in (episode,index)):
            raise CellError("Invalid replay selection")
        self.episode,self.index=episode,index

    def frame(self, images=True):
        if not self.replay:
            raise CellError("Use live reader, force() and camera_driver separately")
        import h5py,json
        path=Path(self.config.sim_state)/(str(self.episode)+".hdf5")
        i=self.index
        if not path.is_file():
            raise CellError("Missing episode")
        with h5py.File(path,"r") as f:
            meta=json.loads(f.attrs["metadata_json"])
            if (meta["cameras"]!=SERIALS or not meta["joint_unit"].startswith("rad")
                or meta["timestamp_unit"]!="Unix ns" or i>=len(f["elite_arm/timestamp"])):
                raise CellError("Wrong recording, units or frame index")
            t=int(f["elite_arm/timestamp"][i])
            age=lambda k:(t-int(f[k][i]))/1e6
            data=dict(episode=self.episode,index=i,unix_ns=t,q_rad=f["elite_arm/joint"][i],
                eef_m_xyzw=f["elite_arm/eef"][i],position=int(f["gripper/position"][i]),
                gripper_age_ms=age("gripper/timestamp"),force=dict(values=f["force_torque/compensated"][i].tolist(),
                age_ms=age("force_torque/packet_timestamp"),units=meta["wrench_unit"],source="archive_compensated"),
                camera_age_ms={k:age(k+"/timestamp") for k in SERIALS})
            if images:
                data["rgb"]={k:f[k+"/color"][i] for k in SERIALS}
            return data

    def force(self):
        if self.replay:
            return self.frame(False)["force"]
        from .live import force
        return force()

def make_adapter(config):
    return EC66(config,replay=False)
