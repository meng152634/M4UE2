import binascii
import csv
import io
import logging
import os
from pathlib import Path

import numpy as np

from evcste import EvcsteException
from evcste.core.trajectory import PosePath3D, PoseTrajectory3D
from evcste.tools._typing import PathStr, PathStrHandle

logger = logging.getLogger(__name__)
# logger.setLevel("DEBUG")

class FileInterfaceException(EvcsteException):
    pass

def has_utf8_bom(file_path: PathStr) -> bool:
    """
    Checks if the given file starts with a UTF8 BOM
    wikipedia.org/wiki/Byte_order_mark
    :param file_path:
    :return:
    """
    size_bytes = os.path.getsize(file_path)
    if size_bytes < 3:
        return False
    with open(file_path, "rb") as f:
        return not int(binascii.hexlify(f.read(3)), 16) ^ 0xEFBBBF

def csv_read_matrix(file_path: PathStrHandle, delim=",", comment_str="#"):
    """
    directly parse a csv-like file into a matrix
    :param file_path: path of csv file (or file handle)
    :param delim: delimiter character
    :param comment_str: string indicating a comment line to ignore
    :return: 2D list with raw data (string)
    """
    if isinstance(file_path, io.IOBase):
        generator = (line for line in file_path if not line.startswith(comment_str))
        reader = csv.reader(generator, delimiter=delim)
        mat = [row for row in reader]
    elif isinstance(file_path, (str, Path)):
        if not os.path.isfile(file_path):
            raise FileInterfaceException("csv file " + str(file_path) + " does not exist")
        skip_3_types = has_utf8_bom(file_path)
        with open(file_path) as f:
            if skip_3_types:
                f.seek(3)
            generator = (line for line in f if not line.startswith(comment_str))
            reader = csv.reader(generator, delimiter=delim)
            mat = [row for row in reader]
    return mat

def read_tum_trajectory_file(file_path: PathStrHandle) -> PoseTrajectory3D:
    """
    parses trajectory file in TUM format:
    - standard: timestamp tx ty tz qx qy qz qw
    - extended with translation covariance (lower triangular, 3x3):
      timestamp tx ty tz qx qy qz qw cxx cyx cyy czx czy czz
    :param file_path: the trajectory file path (or file handle)
    :return: trajectory.PoseTrajectory3D object
    """
    raw_mat = csv_read_matrix(file_path, delim=" ", comment_str="#")
    error_msg = ("TUM trajectory files must have 8 or 14 entries per row "
                 "and no trailing delimiter at the end of the rows (space)")
    if not raw_mat or (len(raw_mat) > 0 and len(raw_mat[0]) not in (8, 14)):
        raise FileInterfaceException(error_msg)
    try:
        mat = np.array(raw_mat).astype(float)
    except ValueError:
        raise FileInterfaceException(error_msg)
    stamps = mat[:, 0]  # n x 1
    xyz = mat[:, 1:4]   # n x 3
    quat = mat[:, 4:8]  # n x 4
    covariances = None
    if mat.shape[1] == 14:
        # Lower triangular entries of the 3x3 translation covariance.
        # (Input columns follow the naming from the file format definition.)
        cxx, cyx, cyy, czx, czy, czz = (
            mat[:, 8],
            mat[:, 9],
            mat[:, 10],
            mat[:, 11],
            mat[:, 12],
            mat[:, 13]
        )
        covariances = [np.array(
            [
                [cxx_i, cyx_i, czx_i],
                [cyx_i, cyy_i, czy_i],
                [czx_i, czy_i, czz_i],
            ]
        ) for cxx_i, cyx_i, cyy_i, czx_i, czy_i, czz_i in zip(cxx, cyx, cyy, czx, czy, czz)]
    quat = np.roll(quat, 1, axis=1)  # shift 1 column -> w in front column
    if not hasattr(file_path, "read"):  # if not file handle
        logger.debug(f"Loaded {len(stamps)} stamps and poses from: {file_path}")
    return PoseTrajectory3D(xyz, quat, stamps, covariance=covariances)
