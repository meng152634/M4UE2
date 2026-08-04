import abc
import itertools
import logging
import math
import sys
import typing
from enum import Enum, unique

import numpy as np

from evcste import EvcsteException
from evcste.core import filters
from evcste.core import trajectory
from evcste.core.result import Result
from evcste.core import lie_algebra as lie
from evcste.core.units import Unit, ANGLE_UNITS, LENGTH_UNITS, METER_SCALE_FACTORS

if sys.version_info[0] >= 3 and sys.version_info[1] >= 4:
    ABC = abc.ABC
else:
    ABC = abc.ABCMeta("ABC", (), {})

logger = logging.getLogger(__name__)

PathPair = tuple[trajectory.PosePath3D, trajectory.PosePath3D]


class MetricsException(EvcsteException):
    pass

@unique
class StatisticsType(Enum):
    rmse = "rmse"
    mean = "mean"
    median = "median"
    std = "std"
    min = "min"
    max = "max"
    sse = "sse"

@unique
class PoseRelation(Enum):
    full_transformation = "full transformation"
    translation_part = "translation part"
    rotation_part = "rotation part"
    rotation_angle_rad = "rotation angle in radians"
    rotation_angle_deg = "rotation angle in degrees"
    point_distance = "point distance"
    point_distance_error_ratio = "point distance error ratio"


class Metric(ABC):
    @abc.abstractmethod
    def process_data(self, data):
        return

    @abc.abstractmethod
    def get_statistic(self, statistics_type):
        return

    @abc.abstractmethod
    def get_all_statistics(self):
        return

    @abc.abstractmethod
    def get_result(self):
        return

class PE(Metric):
    """
    Abstract base class of Pose Error metrics.
    """
    def __init__(self):
        self.unit: Unit = Unit.none
        # 对应标准ATE中的残差的二范数，实际上是 sqrt(trace(\Sigma_{slam,i})) = sqrt(trace(d_{i} d_{i}^{T} - \Sigma_{gt,i}))
        # self.Sigma_est_norm: np.ndarray = np.array([])

    def __str__(self) -> str:
        return "PE metric base class"

    @abc.abstractmethod
    def process_data(self, data):
        return

    def change_unit(self, new_unit: Unit) -> None:
        if self.unit is new_unit:
            return

        if self.unit in (Unit.none, Unit.frames, Unit.percent, Unit.seconds):
            raise MetricsException(f"{self.unit} does not support conversions")

        bad_combinations = list(itertools.product(ANGLE_UNITS, LENGTH_UNITS))
        if any(
            combi in bad_combinations
            for combi in itertools.permutations((self.unit, new_unit))
        ):
            raise MetricsException(f"cannot convert {self.unit} to {new_unit}")

        if len(self.Sigma_est_norm) == 0:
            raise MetricsException(
                "Estimated covariance 2-norm array is empty - "
                "please process data before changing the unit"
            )

        if self.unit in LENGTH_UNITS and new_unit in LENGTH_UNITS:
            # Convert first to meters, then to the final length unit.
            self.error *= (
                METER_SCALE_FACTORS[self.unit] / METER_SCALE_FACTORS[new_unit]
            )
        elif self.unit is Unit.radians and new_unit is Unit.degrees:
            self.error = np.rad2deg(self.error)
        elif self.unit is Unit.degrees and new_unit is Unit.radians:
            self.error = np.deg2rad(self.error)
        else:
            raise MetricsException(
                f"unknown unit combination {(self.unit, new_unit)}"
            )
        self.unit = new_unit

    def get_all_statistics(self) -> dict[str, float]:
        """
        :return: a dictionary {StatisticsType.value : float}
        """
        statistics = {}
        for s in StatisticsType:
            try:
                statistics[s.value] = self.get_statistic(s)
            except MetricsException as e:
                if "unsupported statistics_type" not in str(e):
                    raise
        return statistics

    # def get_result(self, ref_name: str = "reference", est_name: str = "estimate") -> Result:
    #     """
    #     将统计量结果添充到 Result 对象
    #     :param ref_name: optional, label of the reference data
    #     :param est_name: optional, label of the estimated data
    #     :return:
    #     """
    #     result = Result()
    #     metric_name = self.__class__.__name__  # 返回类名，如 EVCS_APE
    #     result.add_info(
    #         {
    #             "title": str(self),
    #             "ref_name": ref_name,
    #             "est_name": est_name,
    #             "label": f"{metric_name} ({self.unit.value})",
    #         }
    #     )
    #     result.add_stats(self.get_all_statistics())
    #     if hasattr(self, "Sigma_est_norm"):
    #         result.add_np_array("Sigma_est_norm_array", self.Sigma_est_norm)
    #
    #     return result

class EVCS_APE(PE):
    """
    EVCS-APE: Error Variance Component Separation based absolute pose error, U-ATE
    metric for investigating the global consistency of a SLAM trajectory
    """
    def __init__(self, pose_relation: PoseRelation = PoseRelation.translation_part):
        super().__init__()
        self.pose_relation = pose_relation
        self.residual: list[np.ndarray] = []
        self.Sigma_est: list[np.ndarray] = []
        # self.Sigma_est_norm: np.ndarray = np.array([])
        # self.Sd: list[np.ndarray] = []
        if pose_relation in (
            PoseRelation.translation_part,
            PoseRelation.point_distance,
        ):
            self.unit = Unit.meters
        elif pose_relation == PoseRelation.rotation_angle_deg:
            self.unit = Unit.degrees
        elif pose_relation == PoseRelation.rotation_angle_rad:
            self.unit = Unit.radians
        else:
            self.unit = Unit.none  # dimension-less

    def __str__(self) -> str:
        title = "EVCS-APE w.r.t. "
        title += (
            str(self.pose_relation.value) + " " + ("(" + self.unit.value + ")" if self.unit else "")
        )
        return title

    @staticmethod
    def evcs_ape_base(x_t: np.ndarray, x_t_star: np.ndarray) -> np.ndarray:
        """
        Computes the absolute error pose for a single SE(3) pose pair
        following the notation of the Kümmerle paper.
        :param x_t: estimated absolute pose at t
        :param x_t_star: reference absolute pose at t
        .:return: the delta pose
        """
        return lie.relative_se3(x_t, x_t_star)

    def process_data(self, data: PathPair) -> None:
        """
        Calculates the EVCS-APE on a batch of SE(3) poses from trajectories.
        :param data: tuple(traj_ref, traj_est) with:
        traj_ref: reference evo.trajectory.PosePath or derived
        traj_est: estimated evo.trajectory.PosePath or derived
        :return:
        """
        if len(data) != 2:
            raise MetricsException("please provide data tuple as: (traj_ref, traj_est)")

        traj_ref, traj_est = data
        if traj_ref.num_poses != traj_est.num_poses:
            raise MetricsException("trajectories must have same number of poses")

        """ 计算估计的位姿与位姿真值之间的残差 """
        if self.pose_relation in (PoseRelation.translation_part,
                                  PoseRelation.point_distance):
            # Translation part of APE is equivalent to distance between poses,
            # we don't require full SE(3) matrices for faster computation.
            self.residual = traj_est.positions_xyz - traj_ref.positions_xyz
        else:
            self.residual = [
                self.evcs_ape_base(x_t, x_t_star) for x_t, x_t_star in zip(traj_est.poses_se3, traj_ref.poses_se3)
            ]
        logger.debug(f"Compared {len(self.residual)} absolute pose pairs.")
        logger.debug(f"Calculating EVCS-APE for {self.pose_relation.value} pose relation...")

        """ 计算方差分离后，SLAM方法的协方差 """
        Sigma_gt = getattr(traj_ref, "covariances", None)
        if self.pose_relation in (PoseRelation.translation_part, PoseRelation.point_distance):
            # residual is an array of position vectors only in this case
            self.Sigma_est = [np.outer(d_i, d_i) - Sigma_gt_i for d_i, Sigma_gt_i in zip(self.residual, Sigma_gt)]
        elif self.pose_relation == PoseRelation.rotation_part:
            pass
        elif self.pose_relation == PoseRelation.full_transformation:
            pass
        elif self.pose_relation == PoseRelation.rotation_angle_rad:
            pass
        elif self.pose_relation == PoseRelation.rotation_angle_deg:
            pass
        else:
            raise MetricsException("unsupported pose_relation")

        """ 计算每个轨迹点的协方差迹的二次根，相当于标准ATE中的二范数 """
        # if self.pose_relation in (PoseRelation.translation_part, PoseRelation.point_distance):
        #     self.Sigma_est_norm = np.array([np.sqrt(np.trace(Sigma_est_i)) for Sigma_est_i in self.Sigma_est])
        # elif self.pose_relation == PoseRelation.rotation_part:
        #     self.residual_norm = np.array(
        #         [
        #             np.linalg.norm(lie.so3_from_se3(E_i) - np.eye(3))
        #             for E_i in self.residual
        #         ]
        #     )
        # else:
        #     raise MetricsException("unsupported pose_relation")

    def get_statistic(self, statistics_type: StatisticsType) -> float:
        """
        计算评价指标对应的各种统计量
        :param statistics_type:
        :return:
        """
        if statistics_type == StatisticsType.rmse:
            Sigma_est = np.mean(self.Sigma_est, axis=0)
            Sigma_est = project_to_spd(Sigma_est)
            return np.sqrt(np.trace(Sigma_est))
            # squared_errors = np.power(self.Sigma_est_norm, 2)
            # return math.sqrt(np.mean(squared_errors))
        # elif statistics_type == StatisticsType.sse:
        #     squared_errors = np.power(self.Sigma_est_norm, 2)
        #     return np.sum(squared_errors)
        # elif statistics_type == StatisticsType.mean:
        #     return float(np.mean(self.Sigma_est_norm))
        # elif statistics_type == StatisticsType.median:
        #     return np.median(self.Sigma_est_norm)
        # elif statistics_type == StatisticsType.max:
        #     return np.max(self.Sigma_est_norm)
        # elif statistics_type == StatisticsType.min:
        #     return np.min(self.Sigma_est_norm)
        # elif statistics_type == StatisticsType.std:
        #     return float(np.std(self.Sigma_est_norm))
        else:
            raise MetricsException("unsupported statistics_type")

    def get_result(self, ref_name: str = "reference", est_name: str = "estimate") -> Result:
        """
        将统计量结果添充到 Result 对象
        :param ref_name: optional, label of the reference data
        :param est_name: optional, label of the estimated data
        :return:
        """
        result = Result()
        metric_name = self.__class__.__name__  # 返回类名，如 EVCS_APE
        result.add_info(
            {
                "title": str(self),
                "ref_name": ref_name,
                "est_name": est_name,
                "label": f"{metric_name} ({self.unit.value})",
            }
        )
        result.add_stats(self.get_all_statistics())
        if hasattr(self, "Sigma_est"):
            result.add_np_array("Sigma_est_array", self.Sigma_est)

        return result


class EVCS_RPE(PE):
    """
    EVCS-RPE: Error Variance Component Separation based relative pose error, U-RPE
    metric for investigating of the odometry drift
    """
    def __init__(
            self,
            pose_relation: PoseRelation = PoseRelation.translation_part,
            delta: float = 1.0,
            delta_unit: Unit = Unit.frames,
            rel_delta_tol: float = 0.1,
            all_pairs: bool = False,
            pairs_from_reference: bool = False,
    ):
        super().__init__()
        if delta < 0:
            raise MetricsException("delta must be a positive number")
        if (
            delta_unit == Unit.frames
            and not isinstance(delta, int)
            and not delta.is_integer()
        ):
            raise MetricsException(f"delta must be integer for delta unit {delta_unit}")

        self.delta = int(delta) if delta_unit == Unit.frames else delta
        self.delta_unit = delta_unit
        self.rel_delta_tol = rel_delta_tol
        self.pose_relation = pose_relation
        self.all_pairs = all_pairs
        self.pairs_from_reference = pairs_from_reference

        self.E: list[np.ndarray] = []  # \Delta T_{gt,i}^{-1} \Delta T_{est,i}
        self.relative_residual: list[np.ndarray] = []
        self.Sigma_gt: list[np.ndarray] = []
        self.Sigma_est: list[np.ndarray] = []
        self.delta_ids: list[int] = []
        if pose_relation in (
            PoseRelation.translation_part,
            PoseRelation.point_distance,
        ):
            self.unit = Unit.meters
        elif pose_relation == PoseRelation.point_distance_error_ratio:
            self.unit = Unit.percent
        elif pose_relation == PoseRelation.rotation_angle_deg:
            self.unit = Unit.degrees
        elif pose_relation == PoseRelation.rotation_angle_rad:
            self.unit = Unit.radians
        else:
            # dimension-less
            self.unit = Unit.none

    def __str__(self) -> str:
        title = (
            f"EVCS-RPE w.r.t. {self.pose_relation.value} ({self.unit.value})"
            f"\nfor delta = {self.delta} ({self.delta_unit.value})"
        )
        if self.all_pairs:
            title += " using all pairs"
        else:
            title += " using consecutive pairs"
        return title

    @staticmethod
    def evcs_rpe_base(
            Q_i: np.ndarray,
            Q_i_delta: np.ndarray,
            P_i: np.ndarray,
            P_i_delta: np.ndarray,
    ) -> np.ndarray:
        """
        Computes the relative SE(3) error pose for a single pose pair
        following the notation of the TUM RGB-D paper.
        :param Q_i: reference SE(3) pose at i
        :param Q_i_delta: reference SE(3) pose at i+delta
        :param P_i: estimated SE(3) pose at i
        :param P_i_delta: estimated SE(3) pose at i+delta
        :return: the RPE matrix E_i in SE(3)
        """
        Q_rel = lie.relative_se3(Q_i, Q_i_delta)
        P_rel = lie.relative_se3(P_i, P_i_delta)
        E_i = lie.relative_se3(Q_rel, P_rel)
        return E_i

    def process_data(self, data: PathPair) -> None:
        """
        Calculates the EVCS-RPE on a batch of SE(3) poses from trajectories.
        :param data: tuple (traj_ref, traj_est) with:
        traj_ref: reference evo.trajectory.PosePath or derived
        traj_est: estimated evo.trajectory.PosePath or derived
        """
        if len(data) != 2:
            raise MetricsException(
                "please provide data tuple as: (traj_ref, traj_est)"
            )
        traj_ref, traj_est = data
        if traj_ref.num_poses != traj_est.num_poses:
            raise MetricsException(
                "trajectories must have same number of poses"
            )

        id_pairs = id_pairs_from_delta(
            (
                traj_ref.poses_se3 if self.pairs_from_reference else traj_est.poses_se3
            ),
            self.delta,
            self.delta_unit,
            self.rel_delta_tol,
            all_pairs=self.all_pairs
        )

        # Store flat id list e.g. for plotting.
        self.delta_ids = [j for i, j in id_pairs]

        if self.pose_relation in (
            PoseRelation.point_distance,
            PoseRelation.point_distance_error_ratio
        ):
            # Only compares the magnitude of the point distance instead of
            # doing the full vector comparison of 'translation_part'.
            # Can be directly calculated on positions instead of full poses.
            ref_distances = np.array(
                [
                    np.linalg.norm(traj_ref.positions_xyz[i] - traj_ref.positions_xyz[i]) for i, j in id_pairs
                ]
            )
            est_distances = np.array(
                [
                    np.linalg.norm(traj_est.positions_xyz[i] - traj_est.positions_xyz[i]) for i, j in id_pairs
                ]
            )
            Sigma_gt = [
                traj_ref.covariances[i] + traj_ref.covariances[j] for i, j in id_pairs
            ]

            self.E = self.relative_residual = ref_distances - est_distances
            self.Sigma_est = [np.outer(r_i, r_i) - Sigma_gt_i for r_i, Sigma_gt_i in zip(self.relative_residual, Sigma_gt)]
            if self.pose_relation == PoseRelation.point_distance_error_ratio:
                pass
        else:
            # All other pose relations require the full pose error.
            self.E = [
                self.evcs_rpe_base(
                    traj_ref.poses_se3[i],
                    traj_ref.poses_se3[j],
                    traj_est.poses_se3[i],
                    traj_est.poses_se3[j],
                )
                for i, j in id_pairs
            ]
            # Sigma_gt = []
            for i, j in id_pairs:
                R_i = lie.so3_from_se3(traj_ref.poses_se3[i])
                self.Sigma_gt.append(
                    R_i.transpose() @ (traj_ref.covariances[i] + traj_ref.covariances[j]) @ R_i
                )

        logger.debug(
            f"Compared {len(self.E)} relative pose pairs, "
            f"delta = {self.delta} ({self.delta_unit.value}) with "
            f"{'all pairs.' if self.all_pairs else 'consecutive pairs.'}"
        )

        logger.debug(
            f"Calculating EVCS-RPE for {self.pose_relation.value} pose relation..."
        )

        if self.pose_relation in (
            PoseRelation.point_distance,
            PoseRelation.point_distance_error_ratio
        ):
            # Already computed, see above.
            pass
        elif self.pose_relation == PoseRelation.translation_part:
            self.relative_residual = [
                E_i[:3, 3] for E_i in self.E
            ]
            self.Sigma_est = [
                np.outer(r_i, r_i) - Sigma_gt_i for r_i, Sigma_gt_i in zip(self.relative_residual, self.Sigma_gt)
            ]
        elif self.pose_relation == PoseRelation.rotation_part:
            # ideal: rot(E_i) = 3x3 identity
            pass
        elif self.pose_relation == PoseRelation.full_transformation:
            # ideal: E_i = 4x4 identity
            pass
        elif self.pose_relation == PoseRelation.rotation_angle_rad:
            pass
        elif self.pose_relation == PoseRelation.rotation_angle_deg:
            pass
        else:
            raise MetricsException(
                "unsupported pose_relation: ", self.pose_relation
            )

    def get_statistic(self, statistics_type):
        """
        计算评价指标对应的各种统计量
        :param statistics_type:
        :return:
        """
        if statistics_type == StatisticsType.rmse:
            Sigma_est = np.mean(self.Sigma_est, axis=0)
            Sigma_est = project_to_spd(Sigma_est)
            return np.sqrt(np.trace(Sigma_est))
        else:
            raise MetricsException("unsupported statistics_type")

    def get_result(self, ref_name: str = "reference", est_name: str = "estimate") -> Result:
        """
        将统计量结果添充到 Result 对象
        :param ref_name: optional, label of the reference data
        :param est_name: optional, label of the estimated data
        :return:
        """
        result = Result()
        metric_name = self.__class__.__name__  # 返回类名，如 EVCS_RPE
        result.add_info(
            {
                "title": str(self),
                "ref_name": ref_name,
                "est_name": est_name,
                "label": f"{metric_name} ({self.unit.value})",
            }
        )
        result.add_stats(self.get_all_statistics())
        if hasattr(self, "Sigma_est"):
            result.add_np_array("Sigma_est_array", self.Sigma_est)

        return result









class ObservationPoseResidual:
    """
    计算观测残差，平移部分： d_{i} = P_{slam,i} - P_{gt,i}
    """
    def __init__(self, pose_relation: PoseRelation = PoseRelation.translation_part):
        self.pose_relation = pose_relation
        self.residual: list[np.ndarray] = []

        if pose_relation in (PoseRelation.translation_part, PoseRelation.point_distance):
            self.unit = Unit.meters
        elif pose_relation == PoseRelation.rotation_angle_deg:
            self.unit = Unit.degrees
        elif pose_relation == PoseRelation.rotation_angle_rad:
            self.unit = Unit.radians
        else:
            self.unit = Unit.none

    @staticmethod
    def ape_base(x_t: np.ndarray, x_t_star: np.ndarray) -> np.ndarray:
        """
        Computes the absolute error pose for a single SE(3) pose pair
        following the notation of the Kümmerle paper.
        :param x_t: estimated absolute pose at t
        :param x_t_star: reference absolute pose at t
        .:return: the delta pose
        """
        return lie.relative_se3(x_t, x_t_star)

    def process_data(self, data: PathPair):
        if len(data) != 2:
            raise MetricsException("please provide data tuple as: (traj_ref, traj_est)")

        traj_ref, traj_est = data
        if traj_ref.num_poses != traj_est.num_poses:
            raise MetricsException("trajectories must have same number of poses")

        if self.pose_relation in (PoseRelation.translation_part,
                                  PoseRelation.point_distance):
            self.residual = traj_est.positions_xyz - traj_ref.positions_xyz
        else:
            self.residual = [self.ape_base(x_t, x_t_star)
                             for x_t, x_t_star in zip(traj_est.poses_se3, traj_ref.poses_se3)]

        return self.residual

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

def id_pairs_from_delta(
        poses: typing.Sequence[np.ndarray],
        delta: float,
        delta_unit: Unit,
        rel_tol: float = 0.1,
        all_pairs: bool = False,
) -> filters.IdPairs:
    """
    high-level function - get index tuples of pairs with distance==delta from a pose list
    :param poses: list of SE(3) poses
    :param delta: the interval step for indices
    :param delta_unit: unit of delta (metrics.Unit enum member)
    :param rel_tol: relative tolerance to accept or reject deltas
    :param all_pairs: use all pairs instead of consecutive pairs
    :return: list of index tuples (pairs)
    """
    if delta_unit == Unit.frames:
        id_pairs = filters.filter_pairs_by_index(poses, int(delta), all_pairs)
    elif delta_unit == Unit.meters:
        id_pairs = filters.filter_pairs_by_path(
            poses, delta, delta * rel_tol, all_pairs
        )
    elif delta_unit in {Unit.degrees, Unit.radians}:
        use_degrees = delta_unit == Unit.degrees
        id_pairs = filters.filter_pairs_by_angle(
            poses, delta, delta * rel_tol, use_degrees, all_pairs
        )
    else:
        raise filters.FilterException(f"unsupported delta unit: {delta_unit}")

    if len(id_pairs) == 0:
        raise filters.FilterException(
            f"delta = {delta} ({delta_unit.value}) produced an empty index list - try lower values "
            f"or a less strict tolerance"
        )

    logger.debug(
        f"Found {len(id_pairs)} pairs with delta {delta} ({delta_unit.value}) "
        f"among {len(poses)} poses "
        + ("using consecutive pairs." if not all_pairs else "using all pairs.")
    )

    return id_pairs
