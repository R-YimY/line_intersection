from typing import List, Tuple, Dict, Set
from shapely import Point, LineString
import matplotlib.pyplot as plt
import json, os
import numpy as np
from geometry import *
from loguru import logger
import collections


__all__ = ["IntersectionGenerater"]


class IntersectionGenerater:

    
    def __init__(self, input_polylines: List[List[Tuple[float, float]]]):
        self._original_polylines: List[Polyline2D] = []
        for idx, vertices in enumerate(input_polylines):
            if len(vertices) < 2:
                logger.warning(f"Polyline {idx} has less than 2 vertices and will be skipped.")
                continue
            self._original_polylines.append(Polyline2D(vertices, poly_idx=idx))


    def run(self) -> None:
        self._intersections = self.find_intersections()
        


    def find_intersections(self,eps=1e-6):
        '''找到所有的交点'''

        # 1. 遍历所有多段线的线段，寻找交点
        intersections = {}
        polylines = self._original_polylines
        for poly_a_index,poly_a in enumerate(polylines):
            for poly_b_index,poly_b in enumerate(polylines, start=poly_a_index + 1):

                for seg_a in poly_a.segments:
                    seg_a_geom = seg_a.get_seg_geom()
                    if seg_a_geom.length < eps:
                        continue
                    for seg_b in poly_b.segments:
                        seg_b_geom = seg_b.get_seg_geom()
                        if seg_b_geom.length < eps:
                            continue

                        # 判断相交
                        inter_point_geom = self._seg_intersect(seg_a_geom, seg_b_geom)
                        if inter_point_geom is None:
                            continue
                        inter_pt = Point2D(inter.x, inter.y)
                        if inter_pt not in intersections:
                            intersections[inter_pt] = []

                        # 保存交点信息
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

    def insert_and_split(self,intersection_dict: Dict[Point2D, List[Dict[str, int]]]):
        '''将交点插入到多段线中,并根据交点分割多段线'''
        
        # 统计每个多段线上的交点

        inter_insegment_dict = collections.defaultdict(list)
        for inter_pt, seg_infos in intersection_dict.items():
            for info in seg_infos:
                poly_idx = info['poly_idx']
                seg_idx = info['seg_idx']
                inter_insegment_dict[poly_idx].append((inter_pt, seg_idx))



        # 1. 将交点插入到多段线中
        for inter_pt, seg_infos in intersection_dict.items():
            for info in seg_infos:
                poly_idx = info['poly_idx']
                seg_idx = info['seg_idx']

                polyline = self._original_polylines[poly_idx]
                polylinepoints = polyline.points
                polyline.points.insert(seg_idx, inter_pt)
                polyline.update([(pt.x, pt.y) for pt in polylinepoints])

                polyline.intersect_point = inter_pt
                


        # 2. 根据交点分割多段线
        split_polylines = []
        for polyline in self._original_polylines:
            if polyline.intersect_point is None: # 没有交点的多段线直接加入结果列表
                newindex = len(split_polylines)
                new_polyline = Polyline2D([(pt.x, pt.y) for pt in polyline.points], poly_idx=newindex)
                split_polylines.append(new_polyline)
                
                continue
        
            # 处理有交点的多段线
            all_points = polyline.points
            # 交点处拆分

        

            newindex = len(split_polylines)

            

            else:
            



    # #####################################################################################
    # ##################################基本功能函数########################################


    def _seg_intersect(self, seg_a_geom: LineString, seg_b_geom: LineString, dis_eps: float = 0.2):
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

        dis = seg_a_geom.distance(seg_b_geom)
        if dis > dis_eps:
            return None
        
        inter = seg_a_geom.intersection(seg_b_geom)
        if str(inter.geom_type).upper() != 'POINT':
            seg_a_geom_extend = extend_line(seg_a_geom)
            seg_b_geom_extend = extend_line(seg_b_geom)
            new_inter = seg_a_geom_extend.intersection(seg_b_geom_extend)
            if str(new_inter.geom_type).upper() != 'POINT':
                return None
            result = new_inter
        else:
            result = inter

        return result

