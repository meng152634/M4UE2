import logging
import argparse

import evcste.common_uate_urpe as common
from evcste.core import metrics, sync
from evcste.core.result import Result
from evcste.core.trajectory import PosePath3D, PoseTrajectory3D, Plane
from evcste.tools import log

from evcste.core import lie_algebra

logger = logging.getLogger(__name__)

SEP = "-" * 80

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
    delta_unit = common.get_delta_unit(args)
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
            snd_name=est_name,
        )

    result = u_rpe(
        traj_ref=traj_ref,
        traj_est=traj_est,
        pose_relation=pose_relation,
        delta=args.delta,
        delta_unit=delta_unit,
        rel_delta_tol=args.delta_tol,
        all_pairs=args.all_pairs,
        pairs_from_reference=args.pairs_from_reference,
        align=args.align,
        correct_scale=args.correct_scale,
        n_to_align=args.n_to_align,
        align_origin=args.align_origin,
        ref_name=ref_name,
        est_name=est_name,
        change_unit=change_unit,
        project_to_plane=plane
    )

def u_rpe(
        traj_ref: PosePath3D,
        traj_est: PosePath3D,
        pose_relation: metrics.PoseRelation,
        delta: float,
        delta_unit: metrics.Unit,
        rel_delta_tol: float = 0.1,
        all_pairs: bool = False,
        pairs_from_reference: bool = False,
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
    基于误差方差分离，计算不确定度感知的RPE
    :return:
    """
    if align and align_origin:
        raise ValueError("align and align_origin cannot be used simultaneously")

    # Align the trajectories.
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

    # Calculate Uncertainty-aware RPE based on Error Variance Component Separation
    logger.debug(SEP)
    data = (traj_ref, traj_est)
    evcs_rpe_metric = metrics.EVCS_RPE(
        pose_relation,
        delta,
        delta_unit,
        rel_delta_tol,
        all_pairs,
        pairs_from_reference
    )
    evcs_rpe_metric.process_data(data)

    if change_unit:
        evcs_rpe_metric.change_unit(change_unit)

    title = str(evcs_rpe_metric)
    if align and not correct_scale:
        title += "\n(with SE(3) Umeyama alignment)"
    elif align and correct_scale:
        title += "\n(with Sim(3) Umeyama alignment)"

    if project_to_plane:
        title += f"\n(projected to {project_to_plane.value} plane)"

    evcs_rpe_result = evcs_rpe_metric.get_result(ref_name, est_name)
    evcs_rpe_result.info["title"] = title

    logger.debug(SEP)
    logger.info(evcs_rpe_result.pretty_str())

    return evcs_rpe_result

