

import numpy as np
import scipy.ndimage as ndimage
import logging
from typing import Optional
from dataclasses import dataclass
from pathlib import Path

logger = logging.getLogger(__name__)


@dataclass
class SurfaceInfo:
    """Thông tin bề mặt tại một điểm (x, y)."""
    x: float
    y: float
    z_surface: float        # Chiều cao bề mặt tại (x,y)
    normal: np.ndarray      # Unit normal vector [nx, ny, nz]
    tilt_angle: float       # Góc nghiêng so với vertical (degrees)
    is_top_surface: bool    # True nếu cần áp dụng non-planar


class SurfaceAnalyzer:
    """
    Phân tích bề mặt STL mesh để tạo height map và surface normals.
    Đã tích hợp Gaussian Smoothing để làm mượt quỹ đạo robot.
    """

    def __init__(self, max_tilt_angle: float = 45.0):
        self.max_tilt_angle = max_tilt_angle
        self.mesh       = None   
        self.height_map = None   
        self.normal_map = None   
        self.x_coords   = None   
        self.y_coords   = None   
        self.grid_resolution = 0.5

    def load_mesh(self, stl_path: str) -> None:
        import trimesh

        stl_path = Path(stl_path).resolve()
        if not stl_path.exists():
            raise FileNotFoundError(f"Không tìm thấy STL: {stl_path}")

        logger.info(f"Loading mesh: {stl_path.name}")
        self.mesh = trimesh.load(str(stl_path), force='mesh')

        bounds = self.mesh.bounds
        logger.info(
            f"Mesh loaded: {len(self.mesh.faces)} faces | "
            f"Bounds X[{bounds[0][0]:.1f}~{bounds[1][0]:.1f}] "
            f"Y[{bounds[0][1]:.1f}~{bounds[1][1]:.1f}] "
            f"Z[{bounds[0][2]:.1f}~{bounds[1][2]:.1f}]"
        )

    def build_height_map(self, resolution: float = 0.5) -> None:
        if self.mesh is None:
            raise RuntimeError("Chưa load mesh! Gọi load_mesh() trước.")

        self.grid_resolution = resolution
        bounds = self.mesh.bounds
        x_min, y_min = bounds[0][0], bounds[0][1]
        x_max, y_max = bounds[1][0], bounds[1][1]
        z_top = bounds[1][2] + 10.0   

        self.x_coords = np.arange(x_min, x_max + resolution, resolution)
        self.y_coords = np.arange(y_min, y_max + resolution, resolution)
        X_grid, Y_grid = np.meshgrid(self.x_coords, self.y_coords)
        H, W = X_grid.shape
        N = H * W

        logger.info(f"Ray casting: {W}×{H} grid ({N} rays) tại resolution={resolution}mm")

        origins = np.column_stack([
            X_grid.ravel(),
            Y_grid.ravel(),
            np.full(N, z_top)
        ])
        directions = np.tile([0.0, 0.0, -1.0], (N, 1))  

        locations, index_ray, _ = self.mesh.ray.intersects_location(
            ray_origins=origins,
            ray_directions=directions,
            multiple_hits=False   
        )

        self.height_map = np.full((H, W), np.nan)

        if len(locations) > 0:
            row_idx = index_ray // W
            col_idx = index_ray %  W
            self.height_map[row_idx, col_idx] = locations[:, 2]

        hit_count = np.sum(~np.isnan(self.height_map))
        logger.info(f"Ray casting xong: {hit_count}/{N} hits ({100*hit_count/N:.1f}%)")

        self._compute_normal_map()

    def _compute_normal_map(self) -> None:
        h = self.height_map.copy()
        nan_mask = np.isnan(h)

        if nan_mask.any():
            h[nan_mask] = np.nanmean(h)

        # ==========================================================
        # THUẬT TOÁN LÀM MƯỢT (GAUSSIAN SMOOTHING)
        # ==========================================================
        logger.info("  -> Đang làm mượt bề mặt STL (Gaussian Smoothing)...")
        h_smoothed = ndimage.gaussian_filter(h, sigma=2.0)
        
        # Cập nhật lại height_map chính thức với dữ liệu đã làm mượt
        self.height_map = h_smoothed.copy()
        self.height_map[nan_mask] = np.nan
        # ==========================================================

        res = self.grid_resolution
        dh_dx = np.gradient(h_smoothed, res, axis=1)   
        dh_dy = np.gradient(h_smoothed, res, axis=0)   

        nx = -dh_dx
        ny = -dh_dy
        nz = np.ones_like(h_smoothed)

        length = np.sqrt(nx**2 + ny**2 + nz**2)
        length = np.maximum(length, 1e-10)  

        H, W = h_smoothed.shape
        self.normal_map = np.zeros((H, W, 3))
        self.normal_map[:, :, 0] = nx / length
        self.normal_map[:, :, 1] = ny / length
        self.normal_map[:, :, 2] = nz / length

        self.normal_map[nan_mask, :] = np.nan

        logger.debug("Normal map computed and smoothed.")

    def get_surface_info(self, x: float, y: float) -> Optional[SurfaceInfo]:
        if self.height_map is None:
            raise RuntimeError("Chưa build height map! Gọi build_height_map() trước.")

        j = int(round((x - self.x_coords[0]) / self.grid_resolution))
        i = int(round((y - self.y_coords[0]) / self.grid_resolution))

        H, W = self.height_map.shape
        if not (0 <= i < H and 0 <= j < W):
            return None

        z_surface = self.height_map[i, j]
        if np.isnan(z_surface):
            return None   

        normal = self.normal_map[i, j]
        if np.any(np.isnan(normal)):
            return None

        tilt = float(np.degrees(np.arccos(np.clip(normal[2], -1.0, 1.0))))
        is_top = tilt <= self.max_tilt_angle

        return SurfaceInfo(
            x=x, y=y,
            z_surface=float(z_surface),
            normal=normal.copy(),
            tilt_angle=tilt,
            is_top_surface=is_top,
        )

    def get_z_offset(self, x: float, y: float,
                     current_z: float, layer_height: float,
                     max_offset: float = 5.0) -> float:
        info = self.get_surface_info(x, y)

        if info is None:
            return 0.0  

        if not info.is_top_surface:
            return 0.0  

        z_offset = info.z_surface - current_z
        z_offset = float(np.clip(z_offset, -max_offset, max_offset))

        return z_offset

    def get_normals_batch(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        if self.normal_map is None:
            raise RuntimeError("Chưa build height map!")

        N = len(xs)
        normals = np.full((N, 3), np.nan)

        js = np.round((xs - self.x_coords[0]) / self.grid_resolution).astype(int)
        is_ = np.round((ys - self.y_coords[0]) / self.grid_resolution).astype(int)

        H, W = self.height_map.shape
        valid = (js >= 0) & (js < W) & (is_ >= 0) & (is_ < H)

        for k in np.where(valid)[0]:
            n = self.normal_map[is_[k], js[k]]
            if not np.any(np.isnan(n)):
                normals[k] = n

        return normals

    def visualize_height_map(self, output_path: str = None) -> None:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            logger.warning("matplotlib chưa install. Bỏ qua visualization.")
            return

        plt.figure(figsize=(8, 6))
        plt.imshow(
            self.height_map,
            origin='lower',
            extent=[self.x_coords[0], self.x_coords[-1],
                    self.y_coords[0], self.y_coords[-1]],
            cmap='viridis'
        )
        plt.colorbar(label='Z surface (mm)')
        plt.title('Height Map')
        plt.xlabel('X (mm)')
        plt.ylabel('Y (mm)')

        if output_path:
            plt.savefig(output_path, dpi=150, bbox_inches='tight')
            logger.info(f"Saved height map: {output_path}")
        else:
            plt.show()
        plt.close()