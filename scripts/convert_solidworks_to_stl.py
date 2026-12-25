#!/usr/bin/env python3
"""
Convert SolidWorks STEP/STP CAD parts from solidworks_cad/step/ into aligned,
meter-scale ROS 2 binary STL meshes in src/robotfoot_description/meshes/.

Requirements:
  sudo apt install -y gmsh python3-numpy

Usage:
  python3 scripts/convert_solidworks_to_stl.py
"""

import math
import os
import struct
import subprocess
import tempfile
from pathlib import Path

import numpy as np


REPO_ROOT = Path(__file__).resolve().parent.parent
STEP_DIR = REPO_ROOT / 'solidworks_cad' / 'step'
OUT_DIR = REPO_ROOT / 'src' / 'robotfoot_description' / 'meshes'


def step_to_raw_stl(step_path: Path, stl_path: Path, clmax: float = 12.0, clmin: float = 1.5):
    cmd = [
        'gmsh', '-2', str(step_path),
        '-o', str(stl_path),
        '-format', 'stl', '-bin',
        '-clmax', str(clmax),
        '-clmin', str(clmin),
        '-v', '0',
    ]
    subprocess.run(cmd, check=True)


def load_stl(path: Path) -> np.ndarray:
    with open(path, 'rb') as f:
        f.read(80)
        n = struct.unpack('<I', f.read(4))[0]
        dt = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
        return np.frombuffer(f.read(n * 50), dtype=dt)['v'].astype(np.float64).copy()


def save_stl(tris_m: np.ndarray, out_name: str):
    v0, v1, v2 = tris_m[:, 0], tris_m[:, 1], tris_m[:, 2]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    norms[norms < 1e-12] = 1.0
    normals = normals / norms

    dt = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    arr = np.zeros(len(tris_m), dtype=dt)
    arr['normal'] = normals.astype(np.float32)
    arr['v'] = tris_m.astype(np.float32)

    out_path = OUT_DIR / out_name
    with open(out_path, 'wb') as f:
        f.write(f'RobotFoot SolidWorks CAD: {out_name}'.encode('ascii')[:80].ljust(80, b' '))
        f.write(struct.pack('<I', len(tris_m)))
        f.write(arr.tobytes())
    print(f'[OK] Wrote {out_path.relative_to(REPO_ROOT)} ({len(tris_m)} triangles)')


def rot_x(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def sw_to_ros(tris_mm: np.ndarray) -> np.ndarray:
    """Right-handed SolidWorks (X=left, Y=up, Z=front) -> ROS REP-103 (X=front, Y=left, Z=up) in meters."""
    out = np.empty_like(tris_mm)
    out[..., 0] = tris_mm[..., 2] * 0.001
    out[..., 1] = tris_mm[..., 0] * 0.001
    out[..., 2] = tris_mm[..., 1] * 0.001
    return out


def xform(tris: np.ndarray, R=None, t=(0.0, 0.0, 0.0)) -> np.ndarray:
    pts = tris.reshape(-1, 3)
    if R is not None:
        pts = pts @ R.T
    pts = pts + np.array(t, dtype=np.float64)
    return pts.reshape(tris.shape)


def center_xy_zmin(tris: np.ndarray) -> np.ndarray:
    pts = tris.reshape(-1, 3)
    cx = 0.5 * (pts[:, 0].min() + pts[:, 0].max())
    cy = 0.5 * (pts[:, 1].min() + pts[:, 1].max())
    return xform(tris, t=(-cx, -cy, -pts[:, 2].min()))


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    mesh_settings = {
        'servo.stp': (22.0, 4.0),
        'Chest_Middle.STEP': (18.0, 3.0),
        'Chest_Upper.STEP': (18.0, 3.0),
    }

    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        raw = {}
        for step_file in sorted(list(STEP_DIR.glob('*.STEP')) + list(STEP_DIR.glob('*.stp'))):
            clmax, clmin = mesh_settings.get(step_file.name, (12.0, 1.5))
            stl_file = tmp_dir / f'{step_file.stem}.stl'
            print(f'Meshing {step_file.name} -> {stl_file.name}...')
            step_to_raw_stl(step_file, stl_file, clmax=clmax, clmin=clmin)
            raw[step_file.stem] = load_stl(stl_file)

        # 1. Reusable centered HerculeX servo (meters)
        servo_m = raw['servo'] * 0.001
        s_pts = servo_m.reshape(-1, 3)
        servo_c = xform(servo_m, t=-0.5 * (s_pts.min(axis=0) + s_pts.max(axis=0)))
        save_stl(servo_c, 'servo.stl')

        # 2. Combined sheet-metal chest shell (Chest_Lower + Chest_Middle + Chest_Upper)
        cm = xform(center_xy_zmin(sw_to_ros(raw['Chest_Middle'])), t=(0.0, 0.0, 0.036))
        cu = xform(center_xy_zmin(xform(sw_to_ros(raw['Chest_Upper']), R=rot_z(90))), t=(0.0, 0.0, 0.076))
        cl = xform(center_xy_zmin(xform(sw_to_ros(raw['Chest_Lower']), R=rot_z(90))), t=(0.0, 0.0, 0.006))
        save_stl(np.concatenate([cm, cu, cl], axis=0), 'chest_shell.stl')

        # 3. Head brackets
        save_stl(center_xy_zmin(sw_to_ros(raw['Head_Neck'])), 'head_neck.stl')
        save_stl(center_xy_zmin(sw_to_ros(raw['head_upper'])), 'head_upper.stl')

        # 4. Hip roll U-bracket (Leg_Hanche, hanging downward from Z=0, pivot at Z=-0.029)
        hanche = xform(center_xy_zmin(sw_to_ros(raw['Leg_Hanche'])), R=rot_x(180))
        save_stl(hanche, 'hip_hanche.stl')

        # 5. Femur U-bracket (Leg_Femur, hip pitch pivot at Z=0, base at Z=-0.0445)
        femur = xform(center_xy_zmin(xform(sw_to_ros(raw['Leg_Femur']), R=rot_z(90))), t=(0.0, 0.0, -0.0445))
        save_stl(femur, 'femur.stl')

        # 6. Tibia shin (Leg_Tibia, knee pivot at Z=0, ankle pivot at Z=-0.093)
        tibia = sw_to_ros(raw['Leg_Tibia'])
        t_pts = tibia.reshape(-1, 3)
        cy_t = 0.5 * (t_pts[:, 1].min() + t_pts[:, 1].max())
        tibia = xform(tibia, t=(0.0, -cy_t, 0.0))
        tibia = xform(tibia, R=rot_z(180), t=(+0.0175, 0.0, -0.0215))
        save_stl(tibia, 'shin.stl')

        # 7. Left & Right Feet (Leg_Foot U-bracket + sole plate, ankle pivot at Z=0, sole at Z=-0.0306)
        foot_brk = xform(center_xy_zmin(sw_to_ros(raw['Leg_Foot'])), t=(0.0, 0.0, -0.029))
        lf_plate = xform(center_xy_zmin(sw_to_ros(raw['Leg_LeftFoot'])), t=(+0.010, +0.010, -0.0306))
        rf_plate = xform(center_xy_zmin(sw_to_ros(raw['Leg_RightFoot'])), t=(+0.010, -0.010, -0.0306))
        save_stl(np.concatenate([foot_brk, lf_plate], axis=0), 'left_foot.stl')
        save_stl(np.concatenate([foot_brk, rf_plate], axis=0), 'right_foot.stl')

    print('All SolidWorks STL meshes regenerated successfully!')


if __name__ == '__main__':
    main()
