import typing
from pathlib import Path

PathStr = Path | str
PathStrHandle = PathStr | typing.IO[typing.AnyStr]