from intersections import IntersectionGenerater
import json
import os
from matplotlib import pyplot as plt


if __name__ == "__main__":

    # 从geojson中加载数据

    with open("test.geojson", "r") as f:
        data = json.load(f)
    lines = []
    for feature in data["features"]:
        if feature["properties"]["RdType"] == "道路中心线":
            coords = feature["geometry"]["coordinates"]
            lines.append(coords)
    
    print(f"Loaded {len(lines)} polylines from geojson.")


    # 创建IntersectionGenerater实例
    intersection_generator = IntersectionGenerater(lines)
    intersection_generator.run()

    # 获取分割后的多段线和交点
    split_polylines = intersection_generator.get_split_polylines()
    intersections = intersection_generator.get_intersection_info()


    print(f"Found {len(intersections)} intersections.")