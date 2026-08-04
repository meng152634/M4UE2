import argparse
import argcomplete

from importlib import import_module

import sys

sys.path.append("/home/dell/Projects/PycharmProjects/evcste")
from evcste.core import units

from evcste import urpe


def parser() -> argparse.ArgumentParser:
    basic_desc = "Error Variance Component Separation based Trajector Evaluation (EVCSTE) - U-RPE"

    shared_parser = argparse.ArgumentParser(add_help=False)
    algo_opts = shared_parser.add_argument_group("Algorithm options", "set parameters used for algorithm")
    output_opts = shared_parser.add_argument_group("Output options", "set parameters used for plot and save")
    usability_opts = shared_parser.add_argument_group("Usability options", "set parameters used for usability")

    algo_opts.add_argument("-r", "--pose_relation", default="trans_part",
                           help="pose relation on which the APE is based",
                           choices=[
                               "full",
                               "trans_part",
                               "rot_part",
                               "angle_deg",
                               "angle_rad",
                               "point_distance",
                               "point_distance_error_ratio"],)
    algo_opts.add_argument("-s", "--correct_scale", action="store_true",
                           help="correct scale with Umeyama's method")
    algo_opts.add_argument(
        "--n_to_align",
        help="the number of poses to use for Umeyama alignment, "
             "counted from the start (default: all)",
        default=-1,
        type=int,
    )
    algo_opts.add_argument(
        "-d", "--delta", type=float, default=1, help="delta between relative poses")
    algo_opts.add_argument(
        "-t",
        "--delta_tol",
        type=float,
        default=0.1,
        help="relative delta tolerance for all_pairs mode",
    )
    algo_opts.add_argument(
        "-u",
        "--delta_unit",
        default="f",
        help="unit of delta - `f` (frames), `d` (deg), `r` (rad), `m`(meters)",
        choices=["f", "d", "r", "m"],
    )
    algo_opts.add_argument(
        "--all_pairs",
        action="store_true",
        help="use all pairs instead of consecutive pairs",
    )
    algo_opts.add_argument(
        "--pairs_from_reference",
        action="store_true",
        help="determine the pose pairs from the reference trajectory",
    )
    algo_opts.add_argument(
        "--change_unit",
        default=None,
        choices=[u.value for u in (units.ANGLE_UNITS + units.LENGTH_UNITS)],
        help="Changes the output unit of the metric, if possible.",
    )
    algo_opts.add_argument(
        "--project_to_plane",
        type=str,
        choices=["xy", "xz", "yz"],
        help="Projects the trajectories to 2D in the desired plane. "
             "This is done after potential 3D alignment & transformation steps.",
    )
    algo_opts.add_argument(
        "--downsample",
        type=int,
        help="Downsample trajectories to max N poses.",
    )
    algo_opts.add_argument(
        "--motion_filter",
        type=float,
        nargs=2,
        metavar=("DISTANCE", "ANGLE_DEGREES"),
        help="Filters out poses if the distance or angle to the previous one "
             " is below the threshold distance or angle. "
             "Angle is expected in degrees.",
    )
    algo_opts.add_argument(
        "--use_covariance", action="store_true",
        help="Use reference translation covariances if available; otherwise fall back to standard ATE")

    align_opts = algo_opts.add_mutually_exclusive_group()
    align_opts.add_argument("-a", "--align",
                            help="alignment with Umeyama's method (no scale)", action="store_true")
    align_opts.add_argument("--align_origin",
                            help="align the trajectory origin to the origin of the reference trajectory",
                            action="store_true")

    output_opts.add_argument("-p", "--plot", action="store_true", help="show plot window")
    output_opts.add_argument("--plot_mode", default="xyz", help="the axes for plot projection",
                             choices=["xy", "xz", "yx", "yz", "zx", "zy", "xyz"])
    output_opts.add_argument("--plot_x_dimension", choices=["index", "seconds", "distances"],
                             default="seconds",
                             help="dimension that is used on the x-axis of the raw value plot, (default: seconds, or index if no timestamps are present)")
    output_opts.add_argument(
        "--plot_colormap_max",
        type=float,
        help="the upper bound used for the color map plot "
             "(default: maximum error value)",
    )
    output_opts.add_argument(
        "--plot_colormap_min",
        type=float,
        help="the lower bound used for the color map plot "
             "(default: minimum error value)",
    )
    output_opts.add_argument(
        "--plot_colormap_max_percentile",
        type=float,
        help="percentile of the error distribution to be used "
             "as the upper bound of the color map plot "
             "(in %%, overrides --plot_colormap_max)",
    )

    usability_opts.add_argument("-v", "--verbose", action="store_true", help="verbose output")
    usability_opts.add_argument(
        "--debug",
        action="store_true",
        help="verbose output with additional debug info",
    )

    main_parser = argparse.ArgumentParser(description=f"{basic_desc}")
    sub_parsers = main_parser.add_subparsers(dest="subcommand")
    sub_parsers.required = True

    tum_parser = sub_parsers.add_parser("tum", parents=[shared_parser], description=f"{basic_desc} about EVCS-ATE")
    tum_parser.add_argument("ref_file", help="reference trajectory file ")
    tum_parser.add_argument("est_file", help="estimated trajectory file")  # uate_parser

    # Add time-sync options to parser of trajectory formats.
    for trajectory_parser in {tum_parser}:
        trajectory_parser.add_argument(
            "--t_max_diff", type=float, default=0.01,
            help="maximum timestamp difference in time between trajectory points for data association")
        trajectory_parser.add_argument(
            "--t_offset", type=float, default=0.0,
            help="constant timestamp offset between trajectory points for data association")

    return main_parser

if __name__ == '__main__':
    parser = parser()
    argcomplete.autocomplete(parser)

    args = parser.parse_args()

    urpe.run(args)
