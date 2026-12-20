"""Bounded-memory HDF5 recording; no hardware commands from this module."""
from __future__ import annotations
import json
import os
from pathlib import Path
import queue
import re
import threading
import time
import uuid
import numpy as np
from .kin import Kin
from .record_controls import Controls


def R_to_quat_xyzw(R) -> np.ndarray:
    R = np.asarray(R, float)
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s]
    q = np.asarray(q, float)
    return q / np.linalg.norm(q)


def pose_xyz_quat(kin, q_deg, offsets, tool):
    T = kin.fk_flange_T(np.deg2rad(np.asarray(q_deg)[:6] - offsets))
    R = T[:3, :3]
    return np.r_[T[:3, 3] + R @ tool, R_to_quat_xyzw(R)]


class RGBDCameras:
    """Background RGB/Z16 capture; snapshot never waits for USB."""
    def __init__(self, serials, depth=True):
        self.serials = serials
        self.depth = {name: depth if isinstance(depth, bool) else depth[name] for name in serials}
        self.pipes, self.threads, self.latest, self.errors = {}, [], {}, []
        self.lock = threading.Lock()
        self.halt = threading.Event()

    def start(self):
        import pyrealsense2 as rs
        try:
            self.depth_scales = {}
            for name, sn in self.serials.items():
                p, c = rs.pipeline(), rs.config()
                c.enable_device(sn)
                c.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
                if self.depth[name]: c.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
                profile = p.start(c); self.pipes[name] = p
                if self.depth[name]:
                    self.depth_scales[name] = profile.get_device().first_depth_sensor().get_depth_scale()
                t = threading.Thread(target=self._capture, args=(name, p), daemon=True)
                self.threads.append(t); t.start()
            deadline = time.monotonic() + 10
            while True:
                with self.lock:
                    if self.errors: raise RuntimeError(self.errors[0])
                    if len(self.latest) == len(self.serials): break
                if time.monotonic() >= deadline: raise TimeoutError('Camera startup timeout')
                time.sleep(0.02)
            return self
        except BaseException:
            self.stop(); raise

    def _capture(self, name, pipe):
        try:
            while not self.halt.is_set():
                frames = pipe.wait_for_frames(timeout_ms=1000)
                color = frames.get_color_frame()
                depth = frames.get_depth_frame() if self.depth[name] else None
                if not color or (self.depth[name] and not depth): continue
                image = {'color': np.asanyarray(color.get_data()).copy()}
                if self.depth[name]: image['depth'] = np.asanyarray(depth.get_data()).copy()
                with self.lock: self.latest[name] = (image, time.time_ns(), time.monotonic())
        except Exception as e:
            if not self.halt.is_set():
                with self.lock: self.errors.append(repr(e))

    def snapshot(self):
        with self.lock:
            if self.errors: raise RuntimeError(self.errors[0])
            out = {}
            for name, (image, stamp, received) in self.latest.items():
                if time.monotonic() - received > 0.3: raise RuntimeError(f'{name}: camera stale')
                out[name] = dict(image, timestamp=np.int64(stamp))
            return out

    def preview_frame(self, name):
        with self.lock:
            frame = self.latest.get(name)
            if frame is None or time.monotonic() - frame[2] > 0.3:
                return None
            return frame[1], frame[0]['color']

    def stop(self):
        self.halt.set()
        for p in self.pipes.values():
            try: p.stop()
            except Exception: pass
        for t in self.threads: t.join(2)
        self.pipes.clear()


class Recorder(threading.Thread):
    def __init__(self, directory, *, offsets_deg, tool_xyz_m, cameras=None,
                 ft=None, grav=None, sample_hz=30, max_episode_s=600,
                 state_source='fb', metadata=None, gripper_worker=None):
        super().__init__(daemon=True, name='hdf-sampler')
        if not np.isfinite(sample_hz) or sample_hz <= 0: raise ValueError('sample_hz must be positive')
        self.directory = Path(directory); self.directory.mkdir(parents=True, exist_ok=True)
        self.offsets, self.tool = np.array(offsets_deg), np.array(tool_xyz_m)
        self.cameras, self.ft, self.grav = cameras, ft, grav
        self.gripper_worker = gripper_worker
        self.period, self.max_episode_s = 1 / sample_hz, max_episode_s
        self.state_source = state_source
        self.metadata = dict(metadata or {}, sample_hz=sample_hz, state_source=state_source,
            eef_source='URDF FK of feedback joints + tool translation',
            action_source='URDF FK of latest buffered command + tool translation',
            joint_unit='rad (controller convention)', command_joint_unit='deg (controller convention)',
            pose_unit='m,unit quaternion', schema_version=2,
            pose_columns=['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'],
            action_columns=['x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'] +
                (['gripper_command_opening'] if gripper_worker is not None else []), wrench_unit='N,N*m', timestamp_unit='Unix ns',
            compensated_definition='raw - fitted gravity wrench; upstream bias removal retained',
            cameras=getattr(cameras, 'serials', {}), depth_scale_m=getattr(cameras, 'depth_scales', {}))
        self.commands = queue.Queue(); self.latest = None
        self.file = None; self.active = False; self.disabled = False; self.closed = False
        self.errors = []; self.saved = []; self.discarded = 0; self.frames = 0
        self.writer = None
        self.next_index = self._index()
        self.kin = Kin(use_pinocchio=False)

    def _index(self):
        numbers = (int(match[1]) for entry in self.directory.iterdir()
                   if (match := re.fullmatch(r'([0-9]+)\.hdf5', entry.name)))
        return max(numbers, default=-1) + 1

    def put(self, loop_t, q_fb, q_mon, q_cmd, engaged, sample, ft_w, ft_gd):
        if self.errors: raise RuntimeError(f'HDF5 recording failed: {self.errors[-1]}')
        self.latest = (time.time_ns(), time.monotonic(), q_fb, q_mon, q_cmd, ft_w,
                       getattr(self.ft, 'read_timestamp_ns', None))

    def command(self, cmd, reason=None): self.commands.put((cmd, reason))
    def recording(self): return self.active

    def _start_episode(self):
        if self.disabled or self.active:
            return
        # The queue retains immutable camera frame references, not copies.
        self.rows = queue.Queue(maxsize=16)
        self.writer_stop = threading.Event()
        self.discard_pending = False
        self.finish_reason = None
        self.sampling_error = None
        self.missed_ticks = self.no_new_snapshot = self.queue_drops = 0
        self.tmp = self.directory / f'.{uuid.uuid4().hex}.partial.hdf5'
        self.last_stamp = None
        self.previous_quaternions = {}
        self.frames = 0
        self.writer = threading.Thread(target=self._write_episode, daemon=True, name='hdf-writer')
        self.writer.start()
        self.started = self.next_tick = time.monotonic()
        self.active = True
        print('HDF5 开录', flush=True)

    def _write_episode(self):
        try:
            import h5py
            with h5py.File(self.tmp, 'x') as file:
                self.file = file
                file.attrs['metadata_json'] = json.dumps(self.metadata, ensure_ascii=False, default=str)
                while not self.writer_stop.is_set() or not self.rows.empty():
                    try:
                        row = self.rows.get(timeout=0.02)
                    except queue.Empty:
                        continue
                    if not self.discard_pending and self.sampling_error is None:
                        self._append(row)
                file.attrs['finish_reason'] = self.finish_reason or 'save'
                file.attrs['frames'] = self.frames
                file.attrs['missed_ticks'] = self.missed_ticks
                file.attrs['no_new_snapshot'] = self.no_new_snapshot
                file.attrs['queue_drops'] = self.queue_drops
                if self.sampling_error is not None:
                    file.attrs['recording_error'] = self.sampling_error
        except Exception as error:
            self.errors.append(repr(error))
        finally:
            self.file = None

    def _finish(self, discard=False, reason=None):
        if self.writer is None:
            return
        self.active = False
        self.finish_reason = reason
        self.discard_pending = discard
        self.writer_stop.set()
        self.writer.join(55)
        if self.writer.is_alive():
            raise TimeoutError('HDF5 writer did not finish')
        self.writer = None
        if self.errors:
            raise RuntimeError(self.errors[-1])
        if discard or not self.frames:
            self.tmp.unlink()
            self.discarded += int(discard)
            return
        while True:
            final = self.directory / f'{self._index()}.hdf5'
            try:
                os.link(self.tmp, final)
                break
            except FileExistsError:
                continue
        self.tmp.unlink()
        self.saved.append(str(final))
        self.next_index = self._index()
        print(f'HDF5 已保存 {final}，{self.frames} 帧；错过节拍 {self.missed_ticks}，'
              f'无新快照 {self.no_new_snapshot}，队列丢帧 {self.queue_drops}', flush=True)

    def _append(self, row):
        for name, fields in row.items():
            g = self.file.require_group(name)
            for key, val in fields.items():
                a = np.asarray(val)
                if key not in g:
                    g.create_dataset(key, shape=(0,) + a.shape, maxshape=(None,) + a.shape,
                        chunks=(1,) + a.shape, dtype=a.dtype,
                        compression='gzip', compression_opts=4, shuffle=True)
                d = g[key]; d.resize(self.frames + 1, axis=0); d[self.frames] = a
        self.frames += 1

    def _tick(self):
        snap = self.latest
        if snap is None or snap[0] == self.last_stamp:
            self.no_new_snapshot += 1
            return
        stamp, received, q_fb, q_mon, q_cmd, raw, packet_stamp = snap
        if time.monotonic() - received > 0.3: raise RuntimeError('Control snapshot stale')
        q = q_mon if self.state_source == 'sim' else q_fb
        if q is None: raise RuntimeError('No actual arm feedback for recording')
        q = np.asarray(q)[:6]; q_cmd = np.asarray(q_cmd)[:6]
        row = {'elite_arm': dict(joint=np.deg2rad(q),
            eef=pose_xyz_quat(self.kin, q, self.offsets, self.tool),
            action=pose_xyz_quat(self.kin, q_cmd, self.offsets, self.tool),
            command_joint=np.r_[q_cmd, 0., 0.], timestamp=np.int64(stamp))}
        for field in ('eef', 'action'):
            quat = row['elite_arm'][field][3:7]
            previous = self.previous_quaternions.get(field)
            if previous is not None and np.dot(previous, quat) < 0:
                quat *= -1
        if self.cameras: row.update(self.cameras.snapshot())
        if self.ft is not None:
            if raw is None or packet_stamp is None: raise RuntimeError('No force packet')
            raw = np.asarray(raw).copy()
            comp = raw.copy() if self.grav is None else raw - self.grav.wrench(q - self.offsets)
            row['force_torque'] = dict(raw=raw, compensated=comp,
                packet_timestamp=np.int64(packet_stamp), timestamp=np.int64(stamp))
        if self.gripper_worker is not None:
            state = self.gripper_worker.position_snapshot
            if state is None or time.perf_counter() - state[2] > 1.0:
                raise RuntimeError('Gripper feedback unavailable/stale')
            position, feedback_ns, _ = state
            command = self.gripper_worker.last_sent
            # Until a command is sent, use the observed opening as the hold action.
            opening = (position if command is None else command) / 1000.0
            row['elite_arm']['action'] = np.r_[row['elite_arm']['action'], opening]
            row['gripper'] = dict(position=np.int32(position), opening=np.float64(position/1000.),
                                  timestamp=np.int64(feedback_ns))
        hook = getattr(self, 'extend_row', None)
        if hook is not None: hook(row)
        self.last_stamp = stamp
        try:
            self.rows.put_nowait(row)
        except queue.Full:
            self.queue_drops += 1
            return
        for field in ('eef', 'action'):
            self.previous_quaternions[field] = row['elite_arm'][field][3:7].copy()

    def run(self):
        try:
            while True:
                if self.errors:
                    raise RuntimeError(self.errors[-1])
                timeout = 0.02
                if self.active:
                    deadline = min(self.next_tick, self.started + self.max_episode_s)
                    timeout = min(timeout, max(0.0, deadline - time.monotonic()))
                try: cmd, reason = self.commands.get(timeout=timeout)
                except queue.Empty: cmd, reason = None, None
                if cmd == 'close':
                    self._finish(reason=reason); break
                if cmd == 'toggle': cmd = 'save' if self.active else 'start'
                if cmd == 'start': self._start_episode()
                elif cmd in ('save', 'discard', 'stop'):
                    self._finish(discard=cmd == 'discard', reason=reason)
                    if cmd == 'stop': self.disabled = True
                now = time.monotonic()
                if self.active and now - self.started >= self.max_episode_s:
                    self._finish(reason='max_episode_s')
                elif self.active and now >= self.next_tick:
                    skipped = int((now - self.next_tick) / self.period)
                    self.missed_ticks += skipped
                    self.next_tick += (skipped + 1) * self.period
                    self._tick()
        except BaseException as e:
            self.active = False
            self.sampling_error = repr(e)
            if not self.errors:
                self.errors.append(self.sampling_error)
            if self.writer is not None:
                self.writer_stop.set()
                self.writer.join(2)
            print(f'HDF5 录制失败，保留 partial 文件：{e!r}', flush=True)

    def close(self, reason=None):
        if self.closed:
            if self.errors: raise RuntimeError(self.errors[-1])
            return
        self.command('close', reason)
        if self.ident is not None: self.join(60)
        if self.is_alive(): raise TimeoutError('HDF5 writer did not stop')
        self.closed = True
        if self.errors: raise RuntimeError(self.errors[-1])

    def stats(self): return dict(saved=self.saved, discarded=self.discarded, errors=self.errors)
