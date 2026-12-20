"""Offline checks only. No hardware or network calls."""
import os, json, hashlib
os.environ["OPENBLAS_NUM_THREADS"]="1"
from pathlib import Path
from zwt_ec66 import elite, gripper, ft, kin, hdf_recorder
import numpy as np
base=Path(__file__).resolve().parent
for row in (base/"SHA256SUMS").read_text().splitlines():
    digest,name=row.split("  ")
    if hashlib.sha256((base/name).read_bytes()).hexdigest()!=digest: raise ValueError(name)
sample=json.loads((base.parent/"EC66-EG/snapshot.json").read_text(encoding="utf-8-sig"))
state=gripper.parse_state(bytes.fromhex(sample["gripper"]["raw_hex"]))
if state["position"]!=sample["position"]:raise ValueError("position")
model=kin.Kin(use_pinocchio=False)
q=np.radians(sample["joints"])
T=model.fk_flange_T(q)
if not np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3)):raise ValueError("rotation")
print("Source checksums and EG packet OK. Offline FK mm:",T[:3,3]*1000)
print("Controller mm:",sample["flange_pose"][:3])
print("Offset before joint convention correction (mm):",np.linalg.norm(T[:3,3]*1000-sample["flange_pose"][:3]))
