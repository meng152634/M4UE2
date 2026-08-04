import argparse
import logging
from pathlib import Path

import numpy as np

from evcste.core.metrics import PoseRelation, Unit
from evcste.core.result import Result
from evcste.core.trajectory import PosePath3D, PoseTrajectory3D

logger = logging.getLogger(__name__)

SEP = "-" * 80  # separator line

def load_trajectories(args: argparse.Namespace) -> tuple[PosePath3D, PosePath3D, str, str]:
    from evcste.tools import file_interface

    traj_ref: PosePath3D | PoseTrajectory3D
    traj_est: PosePath3D | PoseTrajectory3D

    if args.subcommand == "tum":
        traj_ref = file_interface.read_tum_trajectory_file(args.ref_file)
        traj_est = file_interface.read_tum_trajectory_file(args.est_file)
        ref_name, est_name = args.ref_file, args.est_file
    else:
        raise KeyError(f"unknown sub-command: {args.subcommand}")

    return traj_ref, traj_est, ref_name, est_name

def get_pose_relation(args: argparse.Namespace) -> PoseRelation:
    if args.pose_relation == "full":
        pose_relation = PoseRelation.full_transformation
    elif args.pose_relation == "rot_part":
        pose_relation = PoseRelation.rotation_part
    elif args.pose_relation == "trans_part":
        pose_relation = PoseRelation.translation_part
    elif args.pose_relation == "angle_deg":
        pose_relation = PoseRelation.rotation_angle_deg
    elif args.pose_relation == "angle_rad":
        pose_relation = PoseRelation.rotation_angle_rad
    elif args.pose_relation == "point_distance":
        pose_relation = PoseRelation.point_distance
    elif args.pose_relation == "point_distance_error_ratio":
        pose_relation = PoseRelation.point_distance_error_ratio
    return pose_relation

def get_delta_unit(args: argparse.Namespace) -> Unit:
    delta_unit = Unit.none
    if args.delta_unit == "f":
        delta_unit = Unit.frames
    elif args.delta_unit == "d":
        delta_unit = Unit.degrees
    elif args.delta_unit == "r":
        delta_unit = Unit.radians
    elif args.delta_unit == "m":
        delta_unit = Unit.meters
    return delta_unit

def downsample_or_filter(args: argparse.Namespace, traj_ref: PosePath3D, traj_est: PosePath3D) -> None:
    if not (args.downsample or args.motion_filter):
        return

def plot_result(
    args: argparse.Namespace,
    result: Result,
    traj_ref: PosePath3D,
    traj_est: PosePath3D,
    traj_ref_full: PosePath3D | None = None,
) -> None:
    """

    :param args:
    :param result:
    :param traj_ref:
    :param traj_est:
    :param traj_ref_full:
    :return:
    """
    from evcste.tools import plot

    import matplotlib.pyplot as plt
    import numpy as np

    logger.debug(SEP)
    logger.debug("Plotting results...")
    plot_mode = plot.PlotMode(args.plot_mode)

    # Plot the raw metric values
    fig1 = plt.figure(figsize=(10, 10))
    if (args.plot_x_dimension == "distances" and "distances_from_start" in result.np_arrays):
        x_array = result.np_arrays["distances_from_start"]
        x_label = "$d$ (m)"
    elif (args.plot_x_dimension == "seconds" and "seconds_from_start" in result.np_arrays):
        x_array = result.np_arrays["seconds_from_start"]
        x_label = "$t$ (s)"
    else:
        x_array = None
        x_label = "index"
