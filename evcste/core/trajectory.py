import logging
import typing
import numpy as np
from enum import Enum, unique



from evcste import EvcsteException
import evcste.core.transformations as tr
import evcste.core.geometry
from evcste.core import lie_algebra as lie

logger = logging.getLogger(__name__)


class TrajectoryException(EvcsteException):
    pass

@unique
class Plane(Enum):
    """
        Planes embedded in R3, e.g. for projection purposes.
        """

    XY = "xy"
    XZ = "xz"
    YZ = "yz"

class PosePath3D(object):
    """
    just a path, no temporal information
    also: base class for real trajectory
    """

    def __init__(self,
                 positions_xyz: np.ndarray | None = None,
                 orientations_quat_wxyz: np.ndarray | None = None,
                 poses_se3: typing.Sequence[np.ndarray] | None = None,
                 meta: dict | None = None):
        """
        :param positions_xyz: nx3 list of x,y,z positions
        :param orientations_quat_wxyz: nx4 list of quaternions (w,x,y,z format)
        :param poses_se3: list of SE(3) poses
        :param meta: optional metadata
        """
        if (
            positions_xyz is None or orientations_quat_wxyz is None
        ) and poses_se3 is None:
            raise TrajectoryException(
                "must provide at least positions_xyz "
                "& orientations_quat_wxyz or poses_se3"
            )
        if positions_xyz is not None:
            self._positions_xyz = np.array(positions_xyz)
        if orientations_quat_wxyz is not None:
            self._orientations_quat_wxyz = np.array(orientations_quat_wxyz)
        if poses_se3 is not None:
            self._poses_se3 = poses_se3
        if self.num_poses == 0:
            raise TrajectoryException("pose data is empty")
        self.meta = {} if meta is None else meta
        self._projected = False

        self.covariances: list[np.ndarray] | None = None

    def __str__(self) -> str:
        return f"{self.num_poses} poses, {self.path_len}"

    @property
    def positions_xyz(self) -> np.ndarray:
        if not hasattr(self, "_positions_xyz"):
            assert hasattr(self, "_poses_se3")
            self._positions_xyz = np.array([p[:3, 3] for p in self._poses_se3])
        return self._positions_xyz

    @property
    def distances(self) -> np.ndarray:
        return evcste.core.geometry.accumulated_distances(self.positions_xyz)

    @property
    def orientations_quat_wxyz(self) -> np.ndarray:
        if not hasattr(self, "_orientations_quat_wxyz"):
            assert hasattr(self, "_poses_se3")
            self._orientations_quat_wxyz = np.array(
                [tr.quaternion_from_matrix(p) for p in self._poses_se3]
            )
        return self._orientations_quat_wxyz

    @property
    def poses_se3(self) -> typing.Sequence[np.ndarray]:
        if not hasattr(self, "_poses_se3"):
            assert hasattr(self, "_positions_xyz")
            assert hasattr(self, "_orientations_quat_wxyz")
            self._poses_se3 = xyz_quat_wxyz_to_se3_poses(
                self.positions_xyz, self.orientations_quat_wxyz
            )
        return self._poses_se3

    @property
    def num_poses(self) -> int:
        if hasattr(self, "_poses_se3"):
            return len(self._poses_se3)
        else:
            return self.positions_xyz.shape[0]

    @property
    def path_length(self) -> float:
        """
        calculates the path length (arc-length：弧长)
        :return: path length in meters
        """
        return float(evcste.core.geometry.arc_len(self.positions_xyz))

    def transform(
        self, t: np.ndarray, right_mul: bool = False, propagate: bool = False
    ) -> None:
        """
        apply a left or right multiplicative transformation to the whole path
        :param t: a 4x4 transformation matrix (e.g. SE(3) or Sim(3))
        :param right_mul: whether to apply it right-multiplicative or not
        :param propagate: whether to propagate drift with RHS transformations
        """
        if right_mul and not propagate:
            # Transform each pose individually.
            self._poses_se3 = [np.dot(p, t) for p in self.poses_se3]
        elif right_mul and propagate:
            # Transform each pose and propagate resulting drift to the next.
            ids = np.arange(0, self.num_poses, 1, dtype=int)
            rel_poses = [
                lie.relative_se3(
                    self.poses_se3[int(i)], self.poses_se3[int(j)]
                ).dot(t)
                for i, j in zip(ids, ids[1:])
            ]
            self._poses_se3 = [self.poses_se3[0]]
            for i, j in zip(ids[:-1], ids):
                self._poses_se3.append(self._poses_se3[j].dot(rel_poses[i]))
        else:
            self._poses_se3 = [np.dot(t, p) for p in self.poses_se3]
        self._positions_xyz, self._orientations_quat_wxyz = (
            se3_poses_to_xyz_quat_wxyz(self.poses_se3)
        )

    def scale(self, s: float) -> None:
        """
        apply a scaling to the whole path
        :param s: scale factor
        :return:
        """
        if hasattr(self, "_poses_se3"):
            self._poses_se3 = [
                lie.se3(p[:3, :3], s * p[:3, 3]) for p in self._poses_se3
            ]
        if hasattr(self, "_positions_xyz"):
            self._positions_xyz = s * self._positions_xyz

    def project(self, plane: Plane) -> None:
        """
        Projects the positions and orientations of the path into a plane.
        :param plane: desired plane into which the poses will be projected
        """
        if self._projected:
            raise TrajectoryException("path was already projected once")
        if plane == Plane.XY:
            null_dim = 2  # Z
        elif plane == Plane.XZ:
            null_dim = 1  # Y
        elif plane == Plane.YZ:
            null_dim = 0  # X
        else:
            raise TrajectoryException(f"unknown projection plane {plane}")

        # Project poses and rotations (forcing to angle around normal).
        rotation_axis = np.zeros(3)
        rotation_axis[null_dim] = 1
        for pose in self.poses_se3:
            pose[null_dim, 3] = 0
            angle_axis = (
                rotation_axis
                * tr.euler_from_matrix(pose[:3, :3], "sxyz")[null_dim]
            )
            pose[:3, :3] = lie.so3_exp(angle_axis)

        # Flush cached data that will be regenerated on demand via @property.
        if hasattr(self, "_positions_xyz"):
            del self._positions_xyz
        if hasattr(self, "_orientations_quat_wxyz"):
            del self._orientations_quat_wxyz
        self._projected = True

    def align(self,
              traj_ref: "PosePath3D",
              correct_scale: bool = False,
              correct_only_scale: bool = False,
              n: int = -1) -> evcste.core.geometry.UmeyamaResult:
        """
        align to reference trajectory using Umeyama alignment
        :param traj_ref: reference trajectory
        :param correct_scale: set to True to adjust also the scale
        :param correct_only_scale: set to True to correct the scale, but not the pose
        :param n: the number of poses to use, counted from the start (default: all)
        :return: the result parameters of the Umeyama algorithm
        """
        with_scale = correct_scale or correct_only_scale
        if correct_only_scale:
            logger.debug("Correcting scale...")
        else:
            logger.debug("Aligning using Umeyama's method..." + (" (with scale correction)" if with_scale else ""))

        if n == -1:
            r_a, t_a, s = evcste.core.geometry.umeyama_alignment(
                self.positions_xyz.T, traj_ref.positions_xyz.T, with_scale
            )
        else:
            r_a, t_a, s = evcste.core.geometry.umeyama_alignment(
                self.positions_xyz[:n, :].T,
                traj_ref.positions_xyz[:n, :].T,
                with_scale
            )

        if not correct_only_scale:
            logger.debug(f"Rotation of alignment:\n{r_a}\nTranslation of alignment:\n{t_a}")
        logger.debug(f"Scale correction: {s}")

        if correct_only_scale:
            self.scale(s)
        elif correct_scale:
            self.scale(s)
            self.transform(lie.se3(r_a, t_a))
        else:
            self.transform(lie.se3(r_a, t_a))

        return r_a, t_a, s

    def align_origin(self, traj_ref: "PosePath3D") -> np.ndarray:
        """
        align the origin to the origin of a reference trajectory
        :param traj_ref: reference trajectory
        :return: the used transformation
        """
        if self.num_poses == 0 or traj_ref.num_poses == 0:
            raise TrajectoryException("can't align an empty trajectory...")
        traj_origin = self.poses_se3[0]
        traj_ref_origin = traj_ref.poses_se3[0]
        to_ref_origin = np.dot(traj_ref_origin, lie.se3_inverse(traj_origin))
        logger.debug(f"Origin alignment transformation:\n{to_ref_origin}")
        self.transform(to_ref_origin)
        return to_ref_origin

    def reduce_to_ids(self, ids: typing.Sequence[int] | np.ndarray) -> None:
        """
        reduce the elements to the ones specified in ids
        :param ids: list of integer indices
        :return:
        """
        if hasattr(self, "_positions_xyz"):
            self._positions_xyz = self._positions_xyz[ids]
        if hasattr(self, "_orientations_quat_wxyz"):
            self._orientations_quat_wxyz = self._orientations_quat_wxyz[ids]
        if hasattr(self, "_poses_se3"):
            self._poses_se3 = [self._poses_se3[idx] for idx in ids]

class PoseTrajectory3D(PosePath3D, object):
    """
    a PosePath with temporal information
    """

    def __init__(self,
                 positions_xyz: np.ndarray | None = None,
                 orientations_quat_wxyz: np.ndarray | None = None,
                 timestamps: np.ndarray | None = None,
                 poses_se3: typing.Sequence[np.ndarray] | None = None,
                 covariance: typing.Sequence[np.ndarray] | None = None,
                 meta: dict | None = None):
        """
        :param positions_xyz:
        :param orientations_quat_wxyz:
        :param timestamps: optional n x 1 list of timestamps
        :param poses_se3:
        :param covariance: optional nx12 list of pose uncertainty
        :param meta:
        """
        super(PoseTrajectory3D, self).__init__(positions_xyz, orientations_quat_wxyz, poses_se3, meta)

        if timestamps is None:
            raise TrajectoryException("no timestamps provided")
        self.timestamps = np.array(timestamps)
        # self.covariances: list[np.ndarray] | None = None
        if covariance is not None:
            cov_list = [np.array(c) for c in covariance]
            if len(cov_list) != self.num_poses:
                raise TrajectoryException(
                    "covariances must have same length as poses "
                    f"({len(cov_list)} != {self.num_poses})"
                )
            for c in cov_list:
                if c.shape != (3, 3):
                    raise TrajectoryException("covariance matrices must be 3x3 (translation part)")
            self.covariances = cov_list

    def __str__(self) -> str:
        s = super(PoseTrajectory3D, self).__str__()
        return (s + f", {self.timestamps[-1] - self.timestamps[0]:.3f}s duration")

    def reduce_to_ids(self, ids: typing.Sequence[int] | np.ndarray) -> None:
        super(PoseTrajectory3D, self).reduce_to_ids(ids)
        self.timestamps = self.timestamps[ids]
        if self.covariances is not None:
            self.covariances = [self.covariances[idx] for idx in ids]

def xyz_quat_wxyz_to_se3_poses(
    xyz: np.ndarray, quat: np.ndarray
) -> typing.Sequence[np.ndarray]:
    poses = [
        lie.se3(lie.so3_from_se3(tr.quaternion_matrix(quat)), xyz)
        for quat, xyz in zip(quat, xyz)
    ]
    return poses

def se3_poses_to_xyz_quat_wxyz(
    poses: typing.Sequence[np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    xyz = np.array([pose[:3, 3] for pose in poses])
    quat_wxyz = np.array([tr.quaternion_from_matrix(pose) for pose in poses])
    return xyz, quat_wxyz
