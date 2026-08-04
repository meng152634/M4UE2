import logging
import sys

import colorama
from colorama import Fore

from evcste.tools._typing import PathStr

colorama.init()

CONSOLE_ERROR_FMT = (
    f"{Fore.LIGHTRED_EX}[%(levelname)s]{Fore.RESET} %(message)s"
)
CONSOLE_WARN_FMT = (
    f"{Fore.LIGHTYELLOW_EX}[%(levelname)s]{Fore.RESET} %(message)s"
)
DEFAULT_LONG_FMT = (
    "[%(levelname)s][%(asctime)s]"
    "[%(module)s.%(funcName)s():%(lineno)s]\n%(message)s"
)

class ConsoleFormatter(logging.Formatter):
    def __init__(self, fmt="%(msg)s"):
        super(ConsoleFormatter, self).__init__(fmt)
        self.critical_fmt = CONSOLE_ERROR_FMT
        self.error_fmt = CONSOLE_ERROR_FMT
        self.warning_fmt = CONSOLE_WARN_FMT
        self.info_fmt = fmt
        self.debug_fmt = fmt

    def format(self, record):
        if record.levelno == logging.CRITICAL:
            self._fmt = self.error_fmt
        elif record.levelno == logging.ERROR:
            self._fmt = self.error_fmt
        elif record.levelno == logging.WARNING:
            self._fmt = self.warning_fmt
        elif record.levelno == logging.INFO:
            self._fmt = self.info_fmt
        elif record.levelno == logging.DEBUG:
            self._fmt = self.debug_fmt
        self._style._fmt = self._fmt
        result = logging.Formatter.format(self, record)
        return result

def configure_logging(
        verbose: bool = False,
        silent: bool = False,
        debug: bool = False,
        console_fmt: str | None = None,
        file_fmt: str = DEFAULT_LONG_FMT,
        local_logfile: PathStr | None = None,
) -> None:
    logger = logging.getLogger("evcste")
    logger.setLevel(logging.DEBUG)
    logger.propagate = False

    if len(logger.handlers) > 0:
        logger.removeHandler(logger.handlers[0])

    logfiles: list[PathStr] = []
    # if SETTINGS.global_logfile_enabled:
    #     logfiles.append(GLOBAL_LOGFILE_PATH)
    if local_logfile is not None:
        logfiles.append(local_logfile)

    for logfile in logfiles:
        file_handler = logging.FileHandler(logfile)
        file_handler.setLevel(logging.DEBUG)
        file_handler.setFormatter(logging.Formatter(file_fmt))
        logger.addHandler(file_handler)

    if debug or verbose:
        console_level = logging.DEBUG
    elif silent:
        console_level = logging.WARNING
    else:
        console_level = logging.INFO

    if debug:
        console_fmt = DEFAULT_LONG_FMT
    elif console_fmt is None:
        console_fmt = "%(message)s"  # SETTINGS.console_logging_format

    console_handler = logging.StreamHandler(stream=sys.stdout)
    console_handler.setLevel(console_level)
    console_handler.setFormatter(ConsoleFormatter(console_fmt))
    # console_handler.setFormatter(logging.Formatter(console_fmt))
    logger.addHandler(console_handler)

    # log header for debug mode
    if debug:
        import getpass as gp
        import platform as pf

        logger.debug(
            f"System info:\nPython {pf.python_version()}\n{pf.platform()}"
            f"\n{gp.getuser()}@{pf.node()}\n"
        )
