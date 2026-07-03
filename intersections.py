from typing import List, Tuple, Dict, Set
from shapely import Point, LineString
import matplotlib.pyplot as plt
import json, os
import numpy as np
from geometry import *
from loguru import logger
import collections
import copy
import pymap3d

__all__ = ["IntersectionGenerater"]



class IntersectionGenerater:

    def __init__(self, input_polylines: List[List[Tuple[float, float]]],refgps):
        self._original_polylines = dict()
        for idx, vertices in enumerate(input_polylines):
            if len(vertices) < 2:
                logger.warning(f"Polyline {idx} has less than 2 vertices and will be skipped.")
                continue
            # 将坐标元组转换为Point2D对象
            point_objects = [Point2D(pt[0], pt[1]) for pt in vertices]
            self._original_polylines[idx] = Polyline2D(point_objects, poly_idx=idx)


        self.dis_eps = 1e-6  # 距离阈值，用于判断线段是否相交
        self.refgps = refgps  # 用于将ENU坐标转换回经纬度

        self.inter_to_polyline_map = {}  # 用于存储交点与分割后的多段线的映射关系
        self.min_line_length = 4.0  # 最小多段线长度阈值

        self.ori_intersections = {}  # 原始交点信息，key为交点坐标，value为包含该交点的多段线索引列表
        self.ori_split_polylines = {}  # 用于存储分割后的多段线

        self.opt_intersections = {}  # 优化后的交点信息，key为交点坐标，value为包含该交点的多段线索引列表
        self.opt_split_polylines = {}  # 优化后的分割多段线，key为多段线索引，value为Polyline2D对象

    def run(self) -> None:

        self.ori_intersections = self.find_intersections()
        self.insert_intersection(self.ori_intersections)
        self.optimize_intersections()
        



    def find_intersections(self, eps=1e-6):
        '''找到所有的交点,需要注意:
        1. 交点可能在多段线的端点,也可能在多段线的中间;
        2.自己的多段线可能会和自己相交,也可能和其他多段线相交,所以需要遍历所有的多段线的所有线段,寻找交点;
        3. 交点可能会有多个,所以需要去重,并且需要记录交点所在的多段线和线段索引; 
        '''

        intersections = {}
        
        for poly_a_index, poly_a in self._original_polylines.items():
            # 首先判断是否自相交,如果自相交,则需要判断是否是端点相交,
            # 如果是端点相交,则不算交点,如果是中间相交,则算交点
            for seg_a in poly_a.segments:
                seg_a_geom = seg_a.get_seg_geom()
                if seg_a_geom.length < eps:
                    continue
                for seg_b in poly_a.segments:

                    if seg_a.seg_idx >= seg_b.seg_idx:
                        continue
                    seg_b_geom = seg_b.get_seg_geom()
                    if seg_b_geom.length < eps:
                        continue

                    inter_point_geom,_  = self._seg_intersect(seg_a_geom, seg_b_geom, True)
                    if inter_point_geom is None or inter_point_geom.distance(Point(seg_a.start.x, seg_a.start.y))<self.dis_eps \
                        or inter_point_geom.distance(Point(seg_a.end.x, seg_a.end.y))<self.dis_eps \
                        or inter_point_geom.distance(Point(seg_b.start.x, seg_b.start.y))<self.dis_eps \
                        or inter_point_geom.distance(Point(seg_b.end.x, seg_b.end.y))<self.dis_eps:
                        continue

                    inter_x, inter_y = inter_point_geom.coords[0]
                    inter_pt = Point2D(inter_x, inter_y,True)
                    if inter_pt not in intersections:
                        intersections[inter_pt] = []

                    intersections[inter_pt].append({
                        'poly_idx': poly_a.poly_idx,
                        'seg_idx': seg_a.seg_idx
                    })
            # 然后判断是否和其他多段线相交
            for poly_b_index, poly_b in self._original_polylines.items():
                if poly_a_index >= poly_b_index:
                    continue
                for seg_a in poly_a.segments:
                    seg_a_geom = seg_a.get_seg_geom()
                    if seg_a_geom.length < eps:
                        continue
                    for seg_b in poly_b.segments:
                        seg_b_geom = seg_b.get_seg_geom()
                        if seg_b_geom.length < eps:
                            continue

                        inter_point_geom, extended= self._seg_intersect(seg_a_geom, seg_b_geom)
                        if inter_point_geom is None:
                            continue

                        inter_x, inter_y = inter_point_geom.coords[0]
                        inter_pt = Point2D(inter_x, inter_y,True,extended)
            
                        if inter_pt not in intersections:
                            intersections[inter_pt] = []

                        intersections[inter_pt].append({
                            'poly_idx': poly_a.poly_idx,
                            'seg_idx': seg_a.seg_idx
                        })

                        intersections[inter_pt].append({
                            'poly_idx': poly_b.poly_idx,
                            'seg_idx': seg_b.seg_idx
                        })

        # 2. 去重交点信息
        for inter_pt, seg_infos in intersections.items():
            unique_seg_infos = []
            seen = set()
            for info in seg_infos:
                key = (info['poly_idx'], info['seg_idx'])
                if key not in seen:
                    seen.add(key)
                    unique_seg_infos.append(info)
            intersections[inter_pt] = unique_seg_infos

        return intersections





    def insert_intersection(self, intersection_dict: Dict[Point2D, List[Dict[str, int]]]):
        '''将交点插入到多段线中,用于分割多段线'''

        # 1. 统计每个多段线上的交点
        inter_insegment_dict = collections.defaultdict(lambda: collections.defaultdict(list))
        for inter_pt, seg_infos in intersection_dict.items():
            for info in seg_infos:
                inter_insegment_dict[info['poly_idx']][info['seg_idx']].append(inter_pt)


        # 2. 将交点插入到多段线中,
        for poly_idx, inter_seg_list in inter_insegment_dict.items():

            polyline = self._original_polylines[poly_idx]
            new_polyline_points = self._insert_intersections_to_polyline(polyline, inter_seg_list)
            for pt in new_polyline_points:
                if pt in intersection_dict:
                    pt.intersect = True
            polyline.update(new_polyline_points)


        # 3. 每个多段线从交点分割成多个子多段线
        split_polylines = list()
        for polyidx, polyline in self._original_polylines.items():
            current_segment_points = [polyline.points[0]]
            for pt in polyline.points[1:]:
                current_segment_points.append(pt)
                if pt in intersection_dict:
                    split_polylines.append(Polyline2D(current_segment_points, 
                                                      poly_idx=len(split_polylines))
                                            )
                    current_segment_points = [pt]

            if len(current_segment_points) > 1:
                split_polylines.append(
                    Polyline2D(current_segment_points, poly_idx=len(split_polylines))
                )


        new_split_polylines = dict()
        for polyline in split_polylines:
            index = polyline.poly_idx
            new_split_polylines[index] = polyline
        # 更新分割结果
        self.ori_split_polylines = new_split_polylines


        # 构建交点与分割后的多段线的映射关系
        inter_to_split_polyline_map = collections.defaultdict(set)
        for index, line in self.ori_split_polylines.items():
            if line.start.intersect:
                inter_to_split_polyline_map[line.start].add(line.poly_idx)
            if line.end.intersect:
                inter_to_split_polyline_map[line.end].add(line.poly_idx)
        
        # 转换成list类型，以便后续使用
        self.inter_to_polyline_map = {k: list(v) for k, v in inter_to_split_polyline_map.items()}  
        return True



    def optimize_intersections(self):
        '''优化交点信息,去掉不必要的交点:
        一个多段线的起点和终点如果是交点，需要判断多段线长度是否满足要求
        '''
        split_polylines = copy.deepcopy(self.ori_split_polylines)

        for index, polyline in split_polylines.items():
            
            # 长度足够，则不处理
            if polyline.get_line_geom().length >= self.min_line_length:
                continue
            # 起点或终点不是交点,则不处理
            if not polyline.start.intersect or not polyline.end.intersect:
                continue

            # 长度过短，需要优化
            mid_pt = polyline.get_line_geom().interpolate(0.5, normalized=True)
            new_intersec = Point2D(mid_pt.x, mid_pt.y,True)


            # 分别查找起点和终点关联的多段线索引
            for search_pt in [polyline.start, polyline.end]:
                if search_pt in self.inter_to_polyline_map:
                    related_polyline_idxs = self.inter_to_polyline_map[search_pt]
                    for related_idx in related_polyline_idxs:
                        if related_idx == polyline.poly_idx:
                            continue  # 跳过当前的polyline

                        related_polyline = split_polylines[related_idx]
                        # 判断search_pt是起点还是终点
                        if search_pt.distance_to(related_polyline.start)<self.dis_eps:
                            related_polyline.inteoplate_update(newpt=new_intersec, type=0, shrink_dist=1.0)
                        elif search_pt.distance_to(related_polyline.end)<self.dis_eps:
                            related_polyline.inteoplate_update(newpt=new_intersec, type=1, shrink_dist=1.0)
                        else:
                            continue  # 如果search_pt既不是起点也不是终点，跳过
            
            # 处理完了，将polyline从split_polylines中标记为待删除
            polyline.to_delete = True


        # 删除标记为待删除的多段线
        
        for index, polyline in split_polylines.items():
            polyindex = polyline.poly_idx
            if hasattr(polyline, 'to_delete') and polyline.to_delete:
                continue
            else:
                self.opt_split_polylines[polyindex] = polyline


        # 更新self.inter_to_polyline_map，重新构建交点与分割后的多段线的映射关系
        inter_to_split_polyline_map = collections.defaultdict(set)
        for index, line in self.opt_split_polylines.items():
            if line.start.intersect:
                inter_to_split_polyline_map[line.start].add(line.poly_idx)
            if line.end.intersect:
                inter_to_split_polyline_map[line.end].add(line.poly_idx)
        # 转换成list类型，以便后续使用
        inter_to_split_polyline_map = {k: list(v) for k, v in inter_to_split_polyline_map.items()}
        self.inter_to_polyline_map = inter_to_split_polyline_map

        # 更新self.opt_intersections，重新构建优化后的交点信息
        self.opt_intersections = {}
        for inter_pt, polyline_idxs in self.inter_to_polyline_map.items():
            self.opt_intersections[inter_pt] = polyline_idxs

        self.save_to_geojson("output/opt_split_polylines.geojson", self.refgps, self.opt_split_polylines)




    # #####################################################################################
    # ##################################基本功能函数########################################





    def _seg_intersect(self, 
                       seg_a_geom: LineString, 
                       seg_b_geom: LineString,
                       same_polyline: bool = False, 
                       dis_eps: float = 0.2
    ):
        def extend_line(line: LineString, distance: float = 0.5) -> LineString:
            coords = list(line.coords)
            p_start = np.array(coords[0])
            p_end = np.array(coords[-1])
            
            vec = p_end - p_start
            vec_norm = np.linalg.norm(vec)
            if vec_norm < 1e-8:
                return line
            unit_vec = vec / vec_norm
            
            new_start = p_start - unit_vec * distance
            new_end = p_end + unit_vec * distance
            
            return LineString([new_start, new_end])


        result = None
        extended = False

        dis = seg_a_geom.distance(seg_b_geom)
        if dis > dis_eps:
            return result,extended
        
        # 同一条多段线的线段相交时，直接计算相交，不需要延长线段
        
        if same_polyline:
            inter = seg_a_geom.intersection(seg_b_geom)
            if str(inter.geom_type).upper() != 'POINT':
                result = None
            else:
                result = inter
        else:
            inter = seg_a_geom.intersection(seg_b_geom)
            if str(inter.geom_type).upper() != 'POINT':
                seg_a_geom_extend = extend_line(seg_a_geom)
                seg_b_geom_extend = extend_line(seg_b_geom)
                new_inter = seg_a_geom_extend.intersection(seg_b_geom_extend)
                if str(new_inter.geom_type).upper() != 'POINT':
                    result = None
                else:
                    result = new_inter
                    extended = True
            else:
                result = inter

        return result, extended


    def _insert_intersections_to_polyline(self, polyline: Polyline2D,seg_to_inters:Dict[int, List[Point2D]]):
        """将多段线上每个分段上的交点插入到原始的polyline集合中，并更新
            需要注意：
            1.交点可能没有在原始多段线上，为extended交点，需要插入到原始多段线上
            2.交点可能在原始多段线的端点上，需要去重，避免重复插入
            3.交点可能在原始多段线的中间，需要按照距离排序，保证插入顺序正确
        """
        
        # 判断是否有extended交点
        seg_to_inters_extend = dict()
        seg_to_inters_normal = dict()

        for seg_idx, pts in seg_to_inters.items():
            extended_pts = list()
            normal_pts = list()
            for pt in pts:
                if pt.extended and (seg_idx == 0 or seg_idx == len(polyline.segments)-1):
                    # 点在线段上
                    if not pt.inner_seg(polyline.segments[seg_idx]):
                        extended_pts.append(pt)
                    else:
                        normal_pts.append(pt)
                else:
                    normal_pts.append(pt)
        
            # 将其他点按照距离排序，保证插入顺序正确
            seg_start = polyline.points[seg_idx]
            normal_pts.sort(key=lambda pt: seg_start.distance_to(pt))

            seg_to_inters_extend[seg_idx] = extended_pts
            seg_to_inters_normal[seg_idx] = normal_pts
           

        # 将normal点插入
        new_vertices = list()
        for i in range(len(polyline.points)):
            curr_pt = polyline.points[i]
            new_vertices.append(curr_pt)
            if i < len(polyline.points) - 1 and i in seg_to_inters_normal:
                for inter_pt in seg_to_inters_normal[i]:
                    new_vertices.append(inter_pt)

        # 将extended点插入
        for seg_idx, pts in seg_to_inters_extend.items():
            seg_start = polyline.points[seg_idx]
            seg_end = polyline.points[seg_idx + 1]

            for inter_pt in pts:
                # 距离起点更近，则插入到起点前面，否则插入到终点后面
                if inter_pt.distance_to(seg_start) < inter_pt.distance_to(seg_end):

                    new_vertices = new_vertices[1:]
                    new_vertices[0].intersect = False
                    new_vertices = [inter_pt] + new_vertices
                else:
                    new_vertices = new_vertices[:-1]
                    new_vertices[-1].intersect = False
                    new_vertices.append(inter_pt)

        cleaned_vertices = list()
        for pt in new_vertices:
            if not cleaned_vertices or not (pt == cleaned_vertices[-1]):
                cleaned_vertices.append(pt)
        
        return cleaned_vertices



    def save_to_geojson(self, output_path: str,refgps,split_polylines):
        """将优化后的多段线保存为GeoJSON格式"""
        features = []
        for polyline in split_polylines.values():
            coords = [pt.to_tuple() for pt in polyline.points]
            # 将ENU坐标转换回经纬度
            latlon_coords = [pymap3d.enu2geodetic(pt[0], pt[1], 0, refgps[0], refgps[1], refgps[2]) for pt in coords]
            coords = [[lon, lat] for lat, lon, _ in latlon_coords]  # GeoJSON使用[lon, lat]格式

            feature = {
                "type": "Feature",
                "geometry": {
                    "type": "LineString",
                    "coordinates": coords
                },
                "properties": {
                    "poly_idx": polyline.poly_idx
                }
            }
            features.append(feature)

        geojson_data = {
            "type": "FeatureCollection",
            "features": features
        }

        with open(output_path, 'w') as f:
            json.dump(geojson_data, f, indent=4)
