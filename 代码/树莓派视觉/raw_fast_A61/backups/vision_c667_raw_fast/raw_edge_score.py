"""Optional native acceleration of unchanged 72-direction edge statistics."""
import ctypes
from pathlib import Path
import numpy as np


def _load():
    path=Path(__file__).with_name('_raw_edge_score'+('.dll' if __import__('os').name=='nt' else '.so'))
    try:
        library=ctypes.CDLL(str(path))
        if library.raw_edge_score_abi()!=2:
            return None
        function=library.raw_edge_score
        function.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.c_size_t,ctypes.c_int,
                           ctypes.POINTER(ctypes.c_double)]
        function.restype=None
        full=library.raw_edge_score_full
        full.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.c_int,ctypes.c_int,
                       ctypes.POINTER(ctypes.c_ubyte),ctypes.POINTER(ctypes.c_float),
                       ctypes.c_size_t,ctypes.POINTER(ctypes.c_float),ctypes.c_int,
                       ctypes.POINTER(ctypes.c_double)]
        full.restype=None
        stats=library.raw_color_stats
        stats.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.c_size_t,ctypes.c_int,
                        ctypes.POINTER(ctypes.c_float),ctypes.POINTER(ctypes.c_double)]
        stats.restype=ctypes.c_int
        mask=library.raw_lab_mask
        mask.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.c_size_t,ctypes.c_int,ctypes.c_int,
                       ctypes.POINTER(ctypes.c_float),ctypes.c_double,ctypes.c_double,
                       ctypes.POINTER(ctypes.c_ubyte)]
        mask.restype=None
        return function,full,stats,mask
    except (OSError,AttributeError):
        return None


_functions=_load()
_native=_functions[0] if _functions else None
_quantile_float32=np.quantile(np.array([0,1],dtype=np.float32),.9).dtype==np.float32


def score_rims(contrast,base=False):
    if _native is None:
        return None
    array=np.ascontiguousarray(contrast,dtype=np.float32)
    if array.ndim!=3 or array.shape[1:]!=(72,3) or not np.isfinite(array).all():
        return None
    output=np.empty(len(array),dtype=np.float64)
    _native(array.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),len(array),int(base),
            output.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
    return output


def score_image_rims(image,visible,candidates,directions,base=False):
    if _functions is None:
        return None
    pixels=np.ascontiguousarray(image,dtype=np.float32)
    mask=np.ascontiguousarray(visible,dtype=np.uint8)
    circles=np.ascontiguousarray(candidates,dtype=np.float32)
    rays=np.ascontiguousarray(directions,dtype=np.float32)
    if (pixels.ndim!=3 or pixels.shape[2]!=3 or mask.shape!=pixels.shape[:2]
            or circles.ndim!=2 or circles.shape[1]!=3 or rays.shape!=(72,2)
            or not np.isfinite(circles).all() or np.any(np.abs(circles)>100000)):
        return None
    output=np.empty(len(circles),dtype=np.float64)
    float_pointer=lambda a:a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
    _functions[1](float_pointer(pixels),pixels.shape[1],pixels.shape[0],
                  mask.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)),float_pointer(circles),len(circles),
                  float_pointer(rays),int(base),output.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
    return output


def color_stats(values):
    if _functions is None:
        return None
    array=np.ascontiguousarray(values,dtype=np.float32)
    if array.ndim!=2 or array.shape[1]!=3 or not len(array):
        return None
    median=np.empty(3,dtype=np.float32);spread=np.empty(3,dtype=np.float64)
    if not _functions[2](array.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),len(array),int(_quantile_float32),
                          median.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                          spread.ctypes.data_as(ctypes.POINTER(ctypes.c_double))):
        return None
    return median,spread


def lab_mask(patch,median,tolerance_l,tolerance_c):
    if _functions is None:
        return None
    pixels=np.asarray(patch,dtype=np.float32)
    reference=np.ascontiguousarray(median,dtype=np.float32)
    if pixels.ndim!=3 or pixels.shape[2]!=3 or reference.shape!=(3,):
        return None
    if pixels.strides[0]<=0 or pixels.strides[0]%4 or pixels.strides[1:]!=(12,4):
        pixels=np.ascontiguousarray(pixels)
    height,width=pixels.shape[:2]
    if not height or not width:
        return np.empty((height,width),np.uint8)
    output=np.empty((height,width),np.uint8)
    _functions[3](pixels.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),pixels.strides[0]//4,width,height,
                  reference.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),float(tolerance_l),float(tolerance_c),
                  output.ctypes.data_as(ctypes.POINTER(ctypes.c_ubyte)))
    return output
