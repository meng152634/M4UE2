import logging
import sys
from pathlib import Path


class EvcsteException(Exception):
    def __init__(self, *args, **kwargs):
        self.message = args[0] if len(args) >= 1 else ""
        super(EvcsteException, self).__init__(*args, **kwargs)
