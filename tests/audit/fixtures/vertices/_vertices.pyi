from typing import Annotated, overload

import numpy
from numpy.typing import NDArray

@overload
def scaleVertices(vertices: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order="C")]: ...
@overload
def scaleVertices(vertices: Annotated[NDArray[numpy.float64], dict(shape=(None, 3), writable=False)], center: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)], scale: Annotated[NDArray[numpy.float64], dict(shape=(3), writable=False)]) -> Annotated[NDArray[numpy.float64], dict(shape=(None, 3), order="C")]: ...
