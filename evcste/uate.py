import logging
import argparse
from asyncio import LimitOverrunError

import numpy as np
from Cryptodome.Hash.MD4 import digest_size

import evcste.common_uate_urpe as common
from evcste.core import metrics, sync
from evcste.core.result import Result
from evcste.core.trajectory import PosePath3D, PoseTrajectory3D, Plane
from evcste.tools import log

from evcste.core import lie_algebra

logger = logging.getLogger(__name__)

SEP = "-" * 80


from matplotlib.axes import Axes
from mpl_toolkits.mplot3d import Axes3D
def set_aspect_equal(ax: Axes) -> None:
    """
    kudos to https://stackoverflow.com/a/35126679
    :param ax: matplotlib 3D axes object
    """
    if not isinstance(ax, Axes3D):
        ax.set_aspect("equal")
        return

    xlim = ax.get_xlim3d()
    ylim = ax.get_ylim3d()
    zlim = ax.get_zlim3d()

    from numpy import mean

    xmean = mean(xlim)
    ymean = mean(ylim)
    zmean = mean(zlim)

    plot_radius = max(
        [
            abs(lim - mean_)
            for lims, mean_ in ((xlim, xmean), (ylim, ymean), (zlim, zmean))
            for lim in lims
        ]
    )

    ax.set_xlim3d([xmean - plot_radius, xmean + plot_radius])
    ax.set_ylim3d([ymean - plot_radius, ymean + plot_radius])
    ax.set_zlim3d([zmean - plot_radius, zmean + plot_radius])

import itertools
import seaborn as sns
from typing import Callable, Tuple
def get_color_generator(num_trajectories: int) -> Callable[[], Tuple]:
    cmap_colors = None
    color_palette = itertools.cycle(sns.color_palette())

    def get_color():
        if cmap_colors is None:
            return next(color_palette)
        return tuple(next(cmap_colors))

    return get_color


def project_to_spd(Sigma, eps=1e-10):
    """
    Project matrix to SPD cone
    :param Sigma: covariance matrix
    :param eps:
    :return:
    """
    eigvals, eigvecs = np.linalg.eigh(Sigma)

    eigvals = np.maximum(eigvals, eps)

    return eigvecs @ np.diag(eigvals) @ eigvecs.T

def u_ape(
        traj_ref: PoseTrajectory3D,
        traj_est: PosePath3D,
        pose_relation: metrics.PoseRelation,
        align: bool = False,
        correct_scale: bool = False,
        n_to_align: int = -1,
        align_origin: bool = False,
        ref_name: str = "reference",
        est_name: str = "estimate",
        change_unit: metrics.Unit | None = None,
        project_to_plane: Plane | None = None,
) -> Result:
    """
    基于误差方差分离，计算不确定度感知的ATE
    :return:
    """
    if align and align_origin:
        raise ValueError("align and align_origin cannot be used simultaneously")

    # Align the trajectories
    only_scale = correct_scale and not align
    alignment_transformation = None
    if align or correct_scale:
        logger.debug(SEP)
        alignment_transformation = lie_algebra.sim3(
            *traj_est.align(traj_ref, correct_scale, only_scale, n=n_to_align)
        )
    if align_origin:
        logger.debug(SEP)
        alignment_transformation = traj_est.align_origin(traj_ref)

    # Projection is done after potential 3D alignment & transformation steps.
    if project_to_plane:
        logger.debug(SEP)
        logger.debug(
            "Projecting trajectories to %s plane.", project_to_plane.value
        )
        traj_ref.project(project_to_plane)
        traj_est.project(project_to_plane)

    # Calculate deviation between traj_ref and traj_est
    logger.debug(SEP)
    data = (traj_ref, traj_est)
    evcs_ape_metric = metrics.EVCS_APE(pose_relation)
    evcs_ape_metric.process_data(data)

    if change_unit:
        evcs_ape_metric.change_unit(change_unit)

    title = str(evcs_ape_metric)
    if align and not correct_scale:
        title += "\n(with SE(3) Umeyama alignment)"
    elif align and correct_scale:
        title += "\n(with Sim(3) Umeyama alignment)"

    if project_to_plane:
        title += f"\n(projected to {project_to_plane.value} plane)"

    evcs_ape_result = evcs_ape_metric.get_result(ref_name, est_name)
    evcs_ape_result.info["title"] = title

    logger.debug(SEP)
    logger.info(evcs_ape_result.pretty_str())  # 打印各种指标

    # evcs_ape_result.add_trajectory(ref_name, traj_ref)
    # evcs_ape_result.add_trajectory(est_name, traj_est)
    # if isinstance(traj_est, PoseTrajectory3D):
    #     seconds_from_start = np.array(
    #         [t - traj_est.timestamps[0] for t in traj_est.timestamps]
    #     )
    #     evcs_ape_result.add_np_array("seconds_from_start", seconds_from_start)
    #     evcs_ape_result.add_np_array("timestamps", traj_est.timestamps)
    #     evcs_ape_result.add_np_array("distances_from_start", traj_ref.distances)
    #     evcs_ape_result.add_np_array("distances", traj_est.distances)
    #
    # if alignment_transformation is not None:
    #     evcs_ape_result.add_np_array("alignment_transformation_sim3", alignment_transformation)
    #
    return evcs_ape_result


    """ 可视化对齐后的轨迹 """
    # import matplotlib.pyplot as plt
    #
    # fig_xyz, axarr_xyz = plt.subplots(3, sharex="col", figsize=tuple([10, 10]))
    # fig_rpy, axarr_rpy = plt.subplots(3, sharex="col", figsize=tuple([10, 10]))
    # fig_traj = plt.figure(figsize=tuple([10, 10]))
    # fig_speed = None
    #
    # ax = fig_traj.add_subplot(111)
    # xlabel = f"$x$ (m)"
    # ylabel = f"$y$ (m)"
    # ax.set_xlabel(xlabel)
    # ax.set_ylabel(ylabel)
    #
    # x_idx = 0
    # y_idx = 1
    # z_idx = None
    #
    # # 画轨迹
    # x = traj_ref.positions_xyz[:, x_idx]
    # y = traj_ref.positions_xyz[:, y_idx]
    # ax.plot(x, y, "-", color="black", label="GT", alpha=0.75)
    # set_aspect_equal(ax)
    # ax.legend(frameon=True)
    #
    # get_color = get_color_generator(1)
    #
    # color = get_color()
    #
    # short_traj_name = "Faster-LIO"
    # x = traj_est.positions_xyz[:, x_idx]
    # y = traj_est.positions_xyz[:, y_idx]
    # ax.plot(x, y, "-", color=color, label=short_traj_name, alpha=0.75)
    # set_aspect_equal(ax)
    # ax.legend(frameon=True)
    #
    #
    #
    # plt.show()
    """ 可视化 """



    """ 测试过程 """
    opr_metric = metrics.ObservationPoseResidual(pose_relation)
    residual = opr_metric.process_data(data)

    # 计算定位方法的协方差 \Sigma_{slam}
    covs_ref = getattr(traj_ref, "covariances", None)
    if covs_ref is not None:
        N = len(residual)
        Sd = np.zeros((3, 3))
        Sgt = np.zeros((3, 3))
        for d, Sigma_gt in zip(residual, covs_ref):
            Sd += np.outer(d, d)  # d * d.T
            Sgt += Sigma_gt

        Sd /= N
        Sgt /= N

        Sigma_slam = Sd - Sgt

        # 特征值修正，保证正定性
        Sigma_slam = project_to_spd(Sigma_slam)

        # 计算 U-ATE
        uate_value = np.sqrt(np.trace(Sigma_slam))

        print(f"U-ATE (RMSE): {uate_value}")



def run(args: argparse.Namespace) -> None:
    # 配置日志相关参数
    log.configure_logging(args.verbose, False, args.debug, local_logfile=None)

    if args.debug:
        from pprint import pformat

        parser_str = pformat({arg: getattr(args, arg) for arg in vars(args)})
        logger.debug(f"main_parser config:\n{parser_str}")
    logger.debug(SEP)

    traj_ref, traj_est, ref_name, est_name = common.load_trajectories(args)
    pose_relation = common.get_pose_relation(args)
    change_unit = metrics.Unit(args.change_unit) if args.change_unit else None
    plane = Plane(args.project_to_plane) if args.project_to_plane else None

    traj_ref_full = None

    # Downsample or filtering has to be done before synchronization.
    # Otherwise filtering might mess up the sync.
    common.downsample_or_filter(args, traj_ref, traj_est)

    if isinstance(traj_ref, PoseTrajectory3D) and isinstance(traj_est, PoseTrajectory3D):
        logger.debug(SEP)

        logger.debug("Synchronizing trajectories...")
        traj_ref, traj_est = sync.associate_trajectories(
            traj_ref,
            traj_est,
            args.t_max_diff,
            args.t_offset,
            first_name=ref_name,
            snd_name=est_name
        )

    result = u_ape(
        traj_ref=traj_ref,
        traj_est=traj_est,
        pose_relation=pose_relation,
        align=args.align,
        correct_scale=args.correct_scale,
        n_to_align=args.n_to_align,
        align_origin=args.align_origin,
        ref_name=ref_name,
        est_name=est_name,
        change_unit=change_unit,
        project_to_plane=plane
    )

    # if args.plot:
    #     common.plot_result(
    #         args,
    #         result=result,
    #         traj_ref=traj_ref,
    #         traj_est=result.trajectories[est_name],  # 对齐后的估计轨迹
    #         traj_ref_full=traj_ref_full,
    #     )
