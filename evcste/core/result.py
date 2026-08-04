import logging

import numpy as np

from evcste import EvcsteException
from evcste.core.trajectory import PosePath3D

logger = logging.getLogger(__name__)

class ResultException(EvcsteException):
    pass

class Result(object):
    def __init__(self):
        self.info = {}
        self.stats = {}
        self.np_arrays = {}
        self.trajectories = {}

    def pretty_str(self, title=True, stats=True, info=False) -> str:
        p_str = ""
        if title and "title" in self.info:
            p_str += f"{self.info['title']}\n\n"
        if stats:
            for name, val in sorted(self.stats.items()):
                p_str += f"{name:>10}\t{val:.6f}\n"
        if info:
            for name, val in sorted(self.info.items()):
                p_str += f"{name:>10}\t{val}\n"
        return p_str

    def add_np_array(self, name: str, array: np.ndarray) -> None:
        self.np_arrays[name] = array

    def add_info(self, info_dict: dict) -> None:
        self.info.update(info_dict)

    def add_stats(self, stats_dict: dict) -> None:
        self.stats.update(stats_dict)

    def add_trajectory(self, name: str, traj: PosePath3D) -> None:
        self.trajectories[name] = traj
