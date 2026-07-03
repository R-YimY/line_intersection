'''
file:geometry.py
Date:2026/04/07 16:40:42
Author:YimyRan
Description: 几何基本要素，用于拓扑的几何构建
'''

from typing import List, Tuple, Dict
from shapely import Point, LineString
from shapely.ops import substring
from loguru import logger


__all__ = ["Point2D","Segment2D","Polyline2D"]

class Point2D:
    def __init__(self, x: float, y: float, intersect:bool = False,extended:bool = False):
        self.x =x
        self.y = y
        self._eps = 1e-6
        self.intersect = intersect  # 是否为交点
        self.extended = extended  # 是否为延长线交点

    def __eq__(self, other):
        return (abs(self.x - other.x) < self._eps and
                abs(self.y - other.y) < self._eps)

    def __hash__(self):
        return hash((self.x, self.y))

    def to_tuple(self) -> Tuple[float, float]:
        return (self.x, self.y)

    def to_list(self):
        return[self.x, self.y]

    def get_point_geom(self):
        return Point(self.x, self.y)

    def __repr__(self):
        return f"Point2D({self.x:.10f}, {self.y:.10f})"
    
    
    def distance_to(self, other: 'Point2D') -> float:
        return ((self.x - other.x) ** 2 + (self.y - other.y) ** 2) ** 0.5

    def inner_seg(self, seg: 'Segment2D') -> bool:
        """判断点是否在线段内"""
        # 计算点到线段两端点的距离之和
        dist_sum = self.distance_to(seg.start) + self.distance_to(seg.end)
        # 如果距离之和与线段长度相等，则点在线段上
        return abs(dist_sum - seg.length) < self._eps



class Segment2D:
    def __init__(self, start: Point2D, end: Point2D, poly_idx: int = -1, seg_idx: int = -1):
        self.start = start
        self.end = end
        self.poly_idx = poly_idx  # 所属多段线的编号
        self.seg_idx = seg_idx    # 多段线内的线段索引编号
        self.geom = self.get_seg_geom()  # 线段的几何表示
        self.length = self.geom.length  # 线段长度

    def get_seg_geom(self):
        linecoords = [(self.start.x, self.start.y), (self.end.x, self.end.y)]
        return LineString(linecoords)

    def __repr__(self):
        return f"Segment2D(poly_idx={self.poly_idx}, seg_idx={self.seg_idx})"



class Polyline2D:
    def __init__(self, vertices: List[Point2D], poly_idx: int):
        self.poly_idx = poly_idx                            #多段线编号
        self.points = vertices                              #多段线上的点
        self.segments = self._split_to_segments()           #多段线上的线段
        self.start = self.points[0]                         #多段线起点
        self.end = self.points[-1]                          #多段线终点
        self.intersect_info = list()                       #交点(保存坐标和相应的线段编号)
        self.property = None 
        self.geoms = self.get_line_geom()  # 多段线的几何表示
        self.to_delete = False  # 标记该多段线是否需要删除


    def _split_to_segments(self) -> List[Segment2D]:
        segments = []
        for i in range(len(self.points) - 1):
            seg = Segment2D(
                self.points[i], self.points[i+1], self.poly_idx, i
            )
            segments.append(seg)
        return segments

    def get_line_geom(self):
        linecoords = [(pt.x, pt.y) for pt in self.points]
        return LineString(linecoords)

    def update(self, new_vertices: List[Point2D]):
        self.points = new_vertices
        self.segments = self._split_to_segments()
        self.start = self.points[0]
        self.end = self.points[-1]
        self.geoms = self.get_line_geom()
        self.intersect_point = list()
        self.intersect_point_related_segment = None



    def inteoplate_update(self, newpt:Point2D,  type:int = 0, shrink_dist:float = 1.0):
        '''缩减直线，并更新所有点的坐标信息'''
        # type=0表示从起点向内缩减distance, type=1表示从终点向内缩减distance


        if type == 0:
            # 从起点向内缩减distance
            # 判断长度
            
            if self.geoms.length <= shrink_dist:
                # 如果总长度小于等于shrink_dist，则直接将第一个点替换为newpt
                new_coords = [(newpt.x, newpt.y)] + [(pt.x, pt.y) for pt in self.points[1:]]
                self.update([Point2D(coord[0], coord[1]) for coord in new_coords])
                return True


            total_len = self.geoms.length
            shrunk_line = substring(self.geoms, start_dist = shrink_dist, end_dist=total_len)
            # 后续所有的点坐标
            new_coords = list(shrunk_line.coords[:])
            all_points = [newpt]
            for coord in new_coords:
                pt = Point2D(coord[0], coord[1])
                all_points.append(pt)
            self.update(all_points)

        elif type == 1:
            # 从终点向内缩减distance
            # 首先判断最后一个分段长度是否大于shrink_dist
            
            if self.geoms.length <= shrink_dist:
                # 如果最后一个分段长度小于等于shrink_dist，则直接将最后一个点替换为newpt
                new_coords = [(pt.x, pt.y) for pt in self.points[:-1]] + [(newpt.x, newpt.y)]
                self.update([Point2D(coord[0], coord[1]) for coord in new_coords])
                return True

            total_len = self.geoms.length
            shrunk_line = substring(self.geoms, start_dist=0.0, end_dist=total_len-shrink_dist)
            # 前续所有的点坐标
            new_coords = list(shrunk_line.coords[:])
            all_points = [Point2D(coord[0], coord[1]) for coord in new_coords ]
            all_points.append(newpt)
            self.update(all_points)
        else:
            logger.error(f"Invalid type {type} for inteoplate_update. Must be 0 or 1.")
            return False
        
        return True
    
