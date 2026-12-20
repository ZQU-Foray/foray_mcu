"""读 SolidWorks 导出的 URDF（swURDF）：逐零件的网格、位姿与几何量。

导出器把每个零件写成所属 link 下的一个 `<visual>`（网格 + origin），关节全是 fixed、
origin 全是 0，所以每个零件的 origin 就是它在基座系（SolidWorks 装配体坐标系）里的位姿。
本模块只做读取与几何计算，不做分组；分组与关节见各车的 spec。
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

# 导出器在网格文件名后加的 16 位哈希
_HASH_SUFFIX = re.compile(r"_[0-9a-f]{16}\.stl$", re.IGNORECASE)
# 紧固件与小标准件：质量小，按接触归到相邻零件所在的刚体
FASTENER = re.compile(r"螺栓|螺母|垫片|螺钉|顶丝|卡簧|铆|弹垫|平垫|销")


def pose_matrix(xyz, rpy) -> np.ndarray:
    """URDF origin（xyz + 固定轴 XYZ 的 rpy）→ 4×4 齐次矩阵。"""
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    transform[:3, 3] = xyz
    return transform


@dataclass
class Part:
    """一个零件实例：来源 link、序号、名字、网格文件与基座系位姿。"""

    link: str
    index: int
    name: str
    mesh_file: str
    pose: np.ndarray
    _mesh: trimesh.Trimesh | None = field(default=None, repr=False)
    _points: np.ndarray | None = field(default=None, repr=False)

    @property
    def key(self) -> str:
        return f"{self.link}:{self.index}"

    @property
    def is_fastener(self) -> bool:
        return FASTENER.search(self.name) is not None


class CadExport:
    """一次导出：URDF 与 meshes 目录。网格按文件缓存，零件位姿按需施加。"""

    def __init__(self, directory: Path, urdf_name: str | None = None) -> None:
        self.directory = Path(directory)
        if urdf_name is None:
            candidates = sorted(self.directory.glob("*.urdf"))
            if len(candidates) != 1:
                raise FileNotFoundError(f"{self.directory} 下应恰有一个 .urdf")
            urdf_path = candidates[0]
        else:
            urdf_path = self.directory / urdf_name
        self.urdf_path = urdf_path
        root = ET.parse(urdf_path).getroot()
        self.parts: list[Part] = []
        for link in root.findall("link"):
            for index, visual in enumerate(link.findall("visual")):
                origin = visual.find("origin")
                xyz = [float(v) for v in origin.get("xyz").split()]
                rpy = [float(v) for v in origin.get("rpy").split()]
                mesh_file = visual.find("geometry/mesh").get("filename")
                name = _HASH_SUFFIX.sub("", mesh_file.split("/")[-1])
                self.parts.append(
                    Part(
                        link.get("name"), index, name, mesh_file, pose_matrix(xyz, rpy)
                    )
                )
        self._raw: dict[str, trimesh.Trimesh] = {}
        self._by_key = {part.key: part for part in self.parts}

    def part(self, key: str) -> Part:
        return self._by_key[key]

    def find(self, pattern: str, link: str | None = None) -> list[Part]:
        regex = re.compile(pattern)
        return [
            p
            for p in self.parts
            if regex.search(p.name) and (link is None or p.link == link)
        ]

    def raw_mesh(self, mesh_file: str) -> trimesh.Trimesh:
        """网格文件本身（零件自己的坐标系，单位 m）。"""
        if mesh_file not in self._raw:
            self._raw[mesh_file] = trimesh.load(
                self.directory / mesh_file, force="mesh", process=True
            )
        return self._raw[mesh_file]

    def mesh(self, part: Part) -> trimesh.Trimesh:
        """零件在基座系里的网格。"""
        if part._mesh is None:
            mesh = self.raw_mesh(part.mesh_file).copy()
            mesh.apply_transform(part.pose)
            part._mesh = mesh
        return part._mesh

    def points(self, part: Part, count: int = 6000) -> np.ndarray:
        """零件表面的采样点（含顶点抽样），用于接触判断。"""
        if part._points is None:
            mesh = self.mesh(part)
            samples, _ = trimesh.sample.sample_surface(mesh, count, seed=1)
            step = max(1, len(mesh.vertices) // count)
            part._points = np.vstack([samples, mesh.vertices[::step]])
        return part._points

    def distance(self, a: Part, b: Part) -> float:
        """两个零件表面的近似最近距离（m），按采样点算。"""
        tree = cKDTree(self.points(b))
        distances, _ = tree.query(self.points(a))
        return float(distances.min())


def mass_properties(
    mesh: trimesh.Trimesh,
) -> tuple[float, np.ndarray, np.ndarray, bool]:
    """密度 1 时的体积、质心、绕质心惯量（基座系）。不封闭的网格改用凸包，返回 False。"""
    closed = bool(mesh.is_watertight) and mesh.volume > 0
    source = mesh if closed else mesh.convex_hull
    props = source.mass_properties
    return (
        float(props.mass),
        np.array(props.center_mass),
        np.array(props.inertia),
        closed,
    )


def symmetry_axis(mesh: trimesh.Trimesh) -> tuple[np.ndarray, np.ndarray, float]:
    """回转体的轴：质心与对称轴方向（主惯量里与另外两个不同的那一个）。

    返回 (质心, 单位方向, 不对称度)。不对称度是另外两个主惯量的相对差，越接近 0 越像回转体。
    方向的符号取最大分量为正。
    """
    _, center, inertia, _ = mass_properties(mesh)
    values, vectors = np.linalg.eigh(inertia)
    gaps = [
        abs(values[1] - values[2]),
        abs(values[0] - values[2]),
        abs(values[0] - values[1]),
    ]
    axis_index = int(np.argmin(gaps))
    direction = vectors[:, axis_index]
    direction = direction * np.sign(direction[np.argmax(np.abs(direction))])
    asymmetry = gaps[axis_index] / max(values.max(), 1e-18)
    return center, direction / np.linalg.norm(direction), float(asymmetry)


def radial_extent(mesh: trimesh.Trimesh, point: np.ndarray, direction: np.ndarray):
    """网格相对一根轴的最大半径与沿轴宽度（m）。"""
    relative = mesh.vertices - point
    along = relative @ direction
    radial = np.linalg.norm(relative - np.outer(along, direction), axis=1)
    return float(radial.max()), float(along.max() - along.min())
