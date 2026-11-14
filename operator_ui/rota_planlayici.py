"""Python compatibility layer for the Rust operator UI route planner.

The route graph, nearest-node lookup, A* search, great-circle distance, and
route densification are implemented in ``rust/crates/ogaca_ui_core``. This
module preserves the names used by the existing Tkinter interface.
"""

import ctypes
import subprocess
from pathlib import Path


_PROJECT_ROOT = Path(__file__).resolve().parents[1]
_RUST_ROOT = _PROJECT_ROOT / "rust"
_LIBRARY_PATH = _RUST_ROOT / "target" / "release" / "libogaca_ui_core.so"
_DOUBLE_POINTER = ctypes.POINTER(ctypes.c_double)
_SIZE_POINTER = ctypes.POINTER(ctypes.c_size_t)


def _load_native_library():
    if not _LIBRARY_PATH.is_file():
        try:
            subprocess.run(
                [
                    "cargo",
                    "build",
                    "--release",
                    "--manifest-path",
                    str(_RUST_ROOT / "Cargo.toml"),
                    "-p",
                    "ogaca_ui_core",
                ],
                cwd=_RUST_ROOT,
                check=True,
            )
        except (OSError, subprocess.CalledProcessError) as error:
            raise RuntimeError(
                "Rust rota planlayıcısı derlenemedi; Rust/Cargo 1.75+ kurulu "
                "olmalı ve proje kaynakları erişilebilir olmalı."
            ) from error

    library = ctypes.CDLL(str(_LIBRARY_PATH))
    library.ogaca_route_graph_create.argtypes = [
        _DOUBLE_POINTER,
        ctypes.c_size_t,
        _SIZE_POINTER,
        ctypes.c_size_t,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_int),
    ]
    library.ogaca_route_graph_create.restype = ctypes.c_void_p
    library.ogaca_route_graph_free.argtypes = [ctypes.c_void_p]
    library.ogaca_route_graph_free.restype = None
    library.ogaca_route_graph_nearest.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    library.ogaca_route_graph_nearest.restype = ctypes.c_int
    library.ogaca_route_graph_shortest_path.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        _DOUBLE_POINTER,
        ctypes.c_size_t,
        _SIZE_POINTER,
    ]
    library.ogaca_route_graph_shortest_path.restype = ctypes.c_int
    library.ogaca_densify_route.argtypes = [
        _DOUBLE_POINTER,
        ctypes.c_size_t,
        ctypes.c_double,
        _DOUBLE_POINTER,
        ctypes.c_size_t,
        _SIZE_POINTER,
    ]
    library.ogaca_densify_route.restype = ctypes.c_int
    library.ogaca_distance_m.argtypes = [
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
    ]
    library.ogaca_distance_m.restype = ctypes.c_double
    return library


_RUST = _load_native_library()


def metre(a, b):
    """İki GPS koordinatı arasındaki büyük daire mesafesini metre döndürür."""
    return _RUST.ogaca_distance_m(
        float(a[0]), float(a[1]), float(b[0]), float(b[1])
    )


def _flatten_route(route):
    values = []
    for point in route:
        values.extend((float(point[0]), float(point[1])))
    if not values:
        return None
    return (ctypes.c_double * len(values))(*values)


def siklastir_rota(rota, aralik_m=0.5):
    """Rust çekirdeğiyle rotayı istenen en büyük aralığa göre sıklaştırır."""
    input_coordinates = _flatten_route(rota)
    input_count = len(rota)
    required_count = ctypes.c_size_t()
    status = _RUST.ogaca_densify_route(
        input_coordinates,
        input_count,
        float(aralik_m),
        None,
        0,
        ctypes.byref(required_count),
    )
    if status == 0:
        return []
    if status != 2:
        raise ValueError(f"Rust rota sıklaştırma hatası ({status})")

    output = (ctypes.c_double * (required_count.value * 2))()
    status = _RUST.ogaca_densify_route(
        input_coordinates,
        input_count,
        float(aralik_m),
        output,
        required_count.value,
        ctypes.byref(required_count),
    )
    if status != 0:
        raise RuntimeError(f"Rust rota sıklaştırma başarısız ({status})")
    return [
        (output[index * 2], output[index * 2 + 1])
        for index in range(required_count.value)
    ]


class YolAgi:
    """Existing UI API backed by the native Rust route graph."""

    def __init__(self, yollar, yakin_baglanti_m=4.0):
        coordinates = []
        offsets = [0]
        for road in yollar:
            for latitude, longitude in road:
                coordinates.extend((float(latitude), float(longitude)))
            offsets.append(offsets[-1] + len(road))

        coordinate_array = (
            (ctypes.c_double * len(coordinates))(*coordinates)
            if coordinates
            else None
        )
        offset_array = (ctypes.c_size_t * len(offsets))(*offsets)
        error_code = ctypes.c_int()
        self._handle = _RUST.ogaca_route_graph_create(
            coordinate_array,
            offsets[-1],
            offset_array,
            len(yollar),
            float(yakin_baglanti_m),
            ctypes.byref(error_code),
        )
        if not self._handle:
            raise ValueError(f"Rust yol ağı oluşturulamadı ({error_code.value})")

    def close(self):
        if self._handle:
            _RUST.ogaca_route_graph_free(self._handle)
            self._handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def en_yakin(self, nokta, en_fazla_m=100.0):
        latitude = ctypes.c_double()
        longitude = ctypes.c_double()
        status = _RUST.ogaca_route_graph_nearest(
            self._handle,
            float(nokta[0]),
            float(nokta[1]),
            float(en_fazla_m),
            ctypes.byref(latitude),
            ctypes.byref(longitude),
        )
        if status == 1:
            return None
        if status != 0:
            raise ValueError(f"Rust en yakın nokta araması başarısız ({status})")
        return latitude.value, longitude.value

    def astar(self, baslangic, bitis):
        start = (float(baslangic[0]), float(baslangic[1]))
        goal = (float(bitis[0]), float(bitis[1]))
        required_count = ctypes.c_size_t()
        status = _RUST.ogaca_route_graph_shortest_path(
            self._handle,
            start[0],
            start[1],
            goal[0],
            goal[1],
            None,
            0,
            ctypes.byref(required_count),
        )
        if status == 1:
            return None
        if status != 2:
            raise ValueError(f"Rust A* rota araması başarısız ({status})")

        output = (ctypes.c_double * (required_count.value * 2))()
        status = _RUST.ogaca_route_graph_shortest_path(
            self._handle,
            start[0],
            start[1],
            goal[0],
            goal[1],
            output,
            required_count.value,
            ctypes.byref(required_count),
        )
        if status != 0:
            raise RuntimeError(f"Rust A* rota çıktısı alınamadı ({status})")
        return [
            (output[index * 2], output[index * 2 + 1])
            for index in range(required_count.value)
        ]

    def sirali_rota(self, noktalar):
        """Verilen sıradaki kontrol noktalarını A* rotalarıyla birleştirir."""
        combined = []
        for start, goal in zip(noktalar, noktalar[1:]):
            segment = self.astar(start, goal)
            if not segment:
                return None
            combined.extend(segment if not combined else segment[1:])
        return combined
