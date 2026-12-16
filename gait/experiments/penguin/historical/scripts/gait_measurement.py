"""Measure physical footfalls without changing the simulation's integration."""
import math
from unittest.mock import patch
import mujoco
import numpy as np


def stats(values):
    values = np.asarray(values)
    if not values.size:
        return None
    return {key: float(fn(values)) for key, fn in
            (("mean", np.mean), ("sd", np.std), ("min", np.min), ("max", np.max))}


def close_contact_gaps(contact, maximum_samples=6):
    """Merge contact losses <=30 ms at 200 Hz to reject sole contact chatter."""
    result = contact.copy()
    i = 0
    while i < len(result):
        if result[i]:
            i += 1
            continue
        end = i
        while end < len(result) and not result[end]:
            end += 1
        if i > 0 and end < len(result) and end - i <= maximum_samples:
            result[i:end] = True
        i = end
    return result


class GaitRecorder:
    """Observe mj_step results, restoring the original function on exit.

    Single-threaded diagnostic use only. Body/geom transforms and contacts refer
    to the start of the just-integrated MuJoCo step, hence time minus timestep.
    """
    def __init__(self, sim):
        self.sim = sim
        model = sim.model
        self.feet = [model.geom(side + "_foot_collision").id
                     for side in ("left", "right")]
        self.floor = model.geom("floor").id
        self.vertices = []
        for geom in self.feet:
            mesh = int(model.geom_dataid[geom])
            start = int(model.mesh_vertadr[mesh])
            count = int(model.mesh_vertnum[mesh])
            self.vertices.append(model.mesh_vert[start:start + count].copy())
        self.centers = [vertices.mean(axis=0) for vertices in self.vertices]
        self.rows = []

    def __enter__(self):
        self._original_step = mujoco.mj_step
        self._patch = patch.object(mujoco, "mj_step", self._record_step)
        self._patch.start()
        return self

    def __exit__(self, *args):
        self._patch.stop()

    def _record_step(self, model, data, *args, **kwargs):
        self._original_step(model, data, *args, **kwargs)
        if model is not self.sim.model or data is not self.sim.data:
            return
        loads = np.zeros(2)
        force = np.zeros(6)
        for index, contact in enumerate(data.contact):
            pair = {int(contact.geom1), int(contact.geom2)}
            for side, foot in enumerate(self.feet):
                if pair == {self.floor, foot}:
                    mujoco.mj_contactForce(model, data, index, force)
                    loads[side] += max(float(force[0]), 0.)
        rotation = data.xmat[self.sim.trunk_id].reshape(3, 3)
        forward = rotation[:2, 0].copy()
        forward /= np.linalg.norm(forward)
        centers = np.array([
            data.geom_xpos[geom] + data.geom_xmat[geom].reshape(3, 3) @ center
            for geom, center in zip(self.feet, self.centers)])
        clearance = np.array([
            (vertices @ data.geom_xmat[geom].reshape(3, 3)[2, :]
             + data.geom_xpos[geom, 2]).min()
            for geom, vertices in zip(self.feet, self.vertices)])
        self.rows.append(np.r_[
            data.time - model.opt.timestep, loads,
            data.xpos[self.sim.trunk_id], forward, centers.flatten(), clearance,
            math.atan2(rotation[2, 1], rotation[2, 2]), rotation[2, 2]])

    def summarize(self, exclude_s=4.):
        recording = np.asarray(self.rows)
        if len(recording) < 2:
            raise ValueError("At least two recorded physics steps are required.")
        relative_time = recording[:, 0] - recording[0, 0]
        moved = np.linalg.norm(recording[:, 3:5] - recording[0, 3:5], axis=1) > .02
        indices = np.flatnonzero(moved)
        data = recording[relative_time >= exclude_s]
        if len(data) < 2:
            raise ValueError("Recording must exceed the excluded warmup.")
        time = data[:, 0]
        forward = data[:, 6:8]
        centers = data[:, 8:14].reshape(-1, 2, 3)
        contact = data[:, 1:3] > .05
        max_gap = round(.03 / self.sim.model.opt.timestep)
        for side in range(2):
            contact[:, side] = close_contact_gaps(contact[:, side], max_gap)
        events = sorted(
            (int(index), side) for side in range(2)
            for index in np.flatnonzero(contact[1:, side] & ~contact[:-1, side]) + 1)
        if len(events) < 3:
            raise ValueError("Too few physical footfalls for gait measurement.")
        lengths, intervals = [], []
        for (previous, side), (current, next_side) in zip(events, events[1:]):
            if side == next_side:
                continue
            direction = forward[previous] + forward[current]
            direction /= np.linalg.norm(direction)
            lengths.append(float((centers[current, next_side, :2]
                                  - centers[previous, side, :2]) @ direction))
            intervals.append(time[current] - time[previous])
        speed = np.einsum("ij,ij->", np.diff(data[:, 3:5], axis=0),
                          (forward[1:] + forward[:-1]) / 2) / (time[-1] - time[0])
        return {
            "warmup_excluded_s": exclude_s,
            "touchdowns": len(events),
            "step_length_cm": stats(np.asarray(lengths) * 100),
            "cadence_steps_s": float((len(events) - 1) /
                                    (time[events[-1][0]] - time[events[0][0]])),
            "step_interval_s": stats(intervals),
            "alternating_fraction": float(np.mean(np.diff([s for _, s in events]) != 0)),
            "forward_speed_m_s": float(speed),
            "roll_deg": stats(np.rad2deg(data[:, 16])),
            "minimum_uprightness": float(data[:, 17].min()),
            "maximum_sole_clearance_cm_left_right": (data[:, 14:16].max(axis=0) * 100).tolist(),
            "flight_fraction": float(np.mean(~contact.any(axis=1))),
            "double_support_fraction": float(np.mean(contact.all(axis=1))),
            "startup_reaches_2cm_s": float(relative_time[indices[0]]) if len(indices) else None,
        }
