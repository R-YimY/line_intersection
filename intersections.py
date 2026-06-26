'''
file: intersections.py
Date: 2026/04/07 16:41:12
Author: YimyRan
Description: 实现道路中心线交点检测、多段线拆分（含短子线过滤）及结果可视化功能
             核心逻辑：
             1. 输入多段线数据，转换为内部几何对象
             2. 检测任意两条多段线的线段交点（含近距离线段延长求交）
             3. 基于交点拆分原始多段线为子多段线
             4. 过滤长度<0.5的子多段线
             5. 构建交点与子多段线的映射关系
             6. 提供结果查询和可视化调试接口
'''

from typing import List, Tuple, Dict, Set
from shapely import Point, LineString
import matplotlib.pyplot as plt
import json, os
import numpy as np
from geometry import *


__all__ = ["IntersectionGenerater"]


class IntersectionGenerater:
    """
    道路中心线交点检测核心类
    【核心能力】
    1. 检测多条多段线之间的交点（支持近距离线段延长求交）
    2. 按交点拆分原始多段线为子多段线，并过滤长度<0.5的子多段线
    3. 提供交点信息（坐标+关联子多段线）和拆分后多段线的查询接口
    4. 可视化原始/拆分结果，辅助调试

    【对外接口】
    1. run(): 执行完整计算流程（必须先调用，否则查询接口会报错）
    2. get_intersection_info(): 获取所有交点的坐标及关联子多段线索引
    3. get_split_polylines(): 获取拆分后的子多段线坐标数据
    4. visualize(): 可视化原始/拆分结果，保存图片到指定路径
    """

    def __init__(self, input_polylines: List[List[Tuple[float, float]]]):
        self._original_polylines: List[Polyline2D] = []
        for idx, vertices in enumerate(input_polylines):
            if len(vertices) < 2:
                raise ValueError(f"多段线 {idx} 顶点数不足2（至少需要起点和终点）")
            self._original_polylines.append(Polyline2D(vertices, poly_idx=idx))

        self._intersections: Dict[Point2D, List[Dict]] = {}
        self._split_polylines: List[Polyline2D] = []
        self._point_to_subpolys: Dict[Point2D, List[int]] = {}
        self._has_run = False

    # -------------------------------------------------------------------------
    # 核心对外接口
    # -------------------------------------------------------------------------
    def run(self) -> None:
        self._intersections = self._find_all_intersections()
        
        self._split_polylines = []
        for poly in self._original_polylines:
            sub_polys = self._split_polyline_at_intersections(poly)
            self._split_polylines.extend(sub_polys)
        
        self._build_point_to_subpoly_map()
        self._has_run = True


    def get_intersection_info(self) -> List[Dict]:
        if not self._has_run:
            raise RuntimeError("请先调用 run() 方法执行计算流程")
        
        result = []
        for inter_pt in self._intersections.keys():
            connected_indices = self._point_to_subpolys.get(inter_pt, [])
            result.append({
                'coordinate': inter_pt.to_list(),
                'connected_sub_polylines': connected_indices
            })
        return result

    def get_split_polylines(self) -> List[List[Tuple[float, float]]]:
        if not self._has_run:
            raise RuntimeError("请先调用 run() 方法执行计算流程")
        return [[pt.to_list() for pt in poly.points] for poly in self._split_polylines]

    # -------------------------------------------------------------------------
    # 内部私有方法（新增：长度计算方法）
    # -------------------------------------------------------------------------
    def _calculate_polyline_length(self, polyline: Polyline2D) -> float:
        """
        私有方法：计算多段线的总长度
        :param polyline: 待计算长度的多段线（Polyline2D）
        :return: 多段线总长度（float）
        """
        length = 0.0
        points = polyline.points
        # 遍历相邻顶点，累加欧氏距离
        for i in range(1, len(points)):
            p1 = points[i-1]
            p2 = points[i]
            length += ((p2.x - p1.x) ** 2 + (p2.y - p1.y) ** 2) ** 0.5
        return length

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


    def _find_all_intersections(self, eps=1e-6) -> Dict[Point2D, List[Dict]]:
        intersections = {}
        polylines = self._original_polylines

        for poly_a_idx in range(len(polylines)):
            poly_a = polylines[poly_a_idx]
            for poly_b_idx in range(poly_a_idx + 1, len(polylines)):
                poly_b = polylines[poly_b_idx]
                
                for seg_a in poly_a.segments:
                    seg_a_geom = seg_a.get_seg_geom()
                    if seg_a_geom.length < eps:
                        continue
                    for seg_b in poly_b.segments:
                        seg_b_geom = seg_b.get_seg_geom()
                        if seg_b_geom.length < eps:
                            continue

                        inter = self._seg_intersect(seg_a_geom, seg_b_geom)
                        if inter is None:
                            continue

                        inter_pt = Point2D(inter.x, inter.y)
                        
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

        for pt, infos in intersections.items():
            unique_infos = []
            seen_keys = set()
            for info in infos:
                key = (info['poly_idx'], info['seg_idx'])
                if key not in seen_keys:
                    seen_keys.add(key)
                    unique_infos.append(info)
            intersections[pt] = unique_infos

        return intersections

    def _insert_intersections_to_polyline(self, polyline: Polyline2D) -> List[Point2D]:
        """私有方法：将交点插入到原始多段线的顶点列表中，保持顺序"""
        poly_idx = polyline.poly_idx
        seg_to_inters: Dict[int, List[Point2D]] = {}
        
        for inter_pt, infos in self._intersections.items():
            for info in infos:
                if info['poly_idx'] != poly_idx:
                    continue
                seg_idx = info['seg_idx']
                if seg_idx not in seg_to_inters:
                    seg_to_inters[seg_idx] = []
                seg_to_inters[seg_idx].append(inter_pt)
                break
        
        for seg_idx in seg_to_inters:
            seg_start = polyline.points[seg_idx]
            def dist_to_start(pt: Point2D) -> float:
                return ((pt.x - seg_start.x) ** 2 + (pt.y - seg_start.y) ** 2) ** 0.5
            seg_to_inters[seg_idx].sort(key=dist_to_start)
        
        new_vertices = []
        for i in range(len(polyline.points)):
            curr_pt = polyline.points[i]
            new_vertices.append(curr_pt)
            if i < len(polyline.points) - 1 and i in seg_to_inters:
                for inter_pt in seg_to_inters[i]:
                    new_vertices.append(inter_pt)
        
        cleaned_vertices = []
        for pt in new_vertices:
            if not cleaned_vertices or not (pt == cleaned_vertices[-1]):
                cleaned_vertices.append(pt)
        
        return cleaned_vertices

    def _split_polyline_at_intersections(self, polyline: Polyline2D) -> List[Polyline2D]:
        """
        私有方法：按交点拆分单条原始多段线为子多段线，并过滤长度<0.5的子多段线
        :param polyline: 待拆分的原始多段线（Polyline2D）
        :return: 拆分并过滤后的子多段线列表（Polyline2D）
        """
        new_vertices = self._insert_intersections_to_polyline(polyline)
        
        has_intersection_on_this_poly = False
        for inter_pt in self._intersections:
            for info in self._intersections[inter_pt]:
                if info['poly_idx'] == polyline.poly_idx:
                    has_intersection_on_this_poly = True
                    break
            if has_intersection_on_this_poly:
                break
        
        if len(new_vertices) == len(polyline.points) and not has_intersection_on_this_poly:
            # 【修改点1】对未拆分的原始多段线也进行长度过滤
            length = self._calculate_polyline_length(polyline)
            return [polyline] if length >= 0.5 else []

        sub_polylines = []
        start_idx = 0
        base_poly_idx = polyline.poly_idx

        for i in range(1, len(new_vertices)):
            curr_pt = new_vertices[i]
            is_intersection = curr_pt in self._intersections
            is_last_point = (i == len(new_vertices) - 1)
            
            if is_intersection or is_last_point:
                sub_vertices = new_vertices[start_idx:i+1]
                sub_vertices_tuples = [pt.to_tuple() for pt in sub_vertices]
                new_poly_idx = f"{base_poly_idx}_{len(sub_polylines)}"
                sub_poly = Polyline2D(sub_vertices_tuples, new_poly_idx)
                
                # 【修改点2】计算子多段线长度，仅保留长度>=0.5的子多段线
                length = self._calculate_polyline_length(sub_poly)
                if length >= 0.5:
                    sub_polylines.append(sub_poly)
                
                start_idx = i

        return sub_polylines

    def _build_point_to_subpoly_map(self) -> None:
        """ 私有方法：构建交点与子多段线的映射关系，便于查询每个交点关联的子多段线索引
        """
        self._point_to_subpolys = {}
        for sub_idx, sub_poly in enumerate(self._split_polylines):
            start_pt = sub_poly.start
            end_pt = sub_poly.end
            
            if start_pt not in self._point_to_subpolys:
                self._point_to_subpolys[start_pt] = []
            self._point_to_subpolys[start_pt].append(sub_idx)
            
            if end_pt not in self._point_to_subpolys:
                self._point_to_subpolys[end_pt] = []
            self._point_to_subpolys[end_pt].append(sub_idx)

    # -------------------------------------------------------------------------
    # 可选：可视化调试接口
    # -------------------------------------------------------------------------
    def visualize(self, title: str = "result visualize") -> None:
        if not self._has_run:
            raise RuntimeError("请先调用 run() 方法执行计算流程")
        
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(18, 8))
        
        # 左图：原始多段线
        ax1.set_title(f"【原始多段线】{title}", fontsize=14)
        colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728']
        for idx, poly in enumerate(self._original_polylines):
            x, y = zip(*[p.to_tuple() for p in poly.points])
            ax1.plot(x, y, color=colors[idx % len(colors)], linewidth=3, label=f'原始 {idx}')
        for pt in self._intersections.keys():
            ax1.scatter(pt.x, pt.y, c='red', s=100, zorder=10, edgecolors='black')
        ax1.legend(), ax1.grid(True, linestyle='--'), ax1.axis('equal')
        
        # 右图：拆分并过滤后的子多段线
        ax2.set_title(f"【拆分后多段线（已过滤短子线）】{title}", fontsize=14)
        split_colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728', '#9467bd', '#8c564b']
        for idx, poly in enumerate(self._split_polylines):
            x, y = zip(*[p.to_tuple() for p in poly.points])
            color = split_colors[idx % len(split_colors)]
            ax2.plot(x, y, color=color, linewidth=2.5, label=f'sub line: [{idx}]')
            if len(poly.points) >= 2:
                mid_pt = poly.points[len(poly.points) // 2]
                ax2.text(mid_pt.x + 0.05, mid_pt.y + 0.05, f'[{idx}]', 
                         fontsize=11, fontweight='bold', color=color,
                         bbox=dict(facecolor='white', alpha=0.8, edgecolor='none', pad=1))
        
        # 标注交点连接关系（仅关联保留的子多段线）
        for inter_pt in self._intersections.keys():
            ax2.scatter(inter_pt.x, inter_pt.y, c='red', s=150, zorder=10, edgecolors='black', linewidth=2)
            conn = self._point_to_subpolys.get(inter_pt, [])
            ax2.text(inter_pt.x, inter_pt.y + 0.15, f"connected: {conn}", 
                     fontsize=10, ha='center', bbox=dict(facecolor='yellow', alpha=0.9, edgecolor='orange', boxstyle='round,pad=0.3'))
        
        ax2.legend(bbox_to_anchor=(1.02, 1), loc='upper left', fontsize=10)
        ax2.grid(True, linestyle='--'), ax2.axis('equal')
        
        outdir = "/data/test"
        os.makedirs(outdir, exist_ok=True)
        img_path = f"{outdir}/intersection.png"
        plt.savefig(img_path)