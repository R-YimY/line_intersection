from intersection import IntersectionGenerater
import json
import os
from matplotlib import pyplot as plt
import pymap3d




if __name__ == "__main__":

    # 从geojson中加载数据

    with open("data/test.geojson", "r") as f:
        data = json.load(f)
    lines = []
    for feature in data["features"]:
        if feature["properties"]["RdType"] == "道路中心线":
            coords = feature["geometry"]["coordinates"]
            lines.append(coords)
    
    print(f"Loaded {len(lines)} polylines from geojson.")

    # 找到最小经纬度，转换成enu坐标
    min_lat = min(coord[1] for line in lines for coord in line)
    min_lon = min(coord[0] for line in lines for coord in line)

    new_lines = []
    for line in lines:
        new_line = []
        for coord in line:
            x, y, z = pymap3d.geodetic2enu(coord[1], coord[0], 0, min_lat, min_lon, 0)
            new_line.append((x, y))
        new_lines.append(new_line)


    refgps = (min_lat, min_lon, 0)

    # 创建IntersectionGenerater实例
    intersection_generator = IntersectionGenerater(new_lines,refgps)
    intersection_generator.run()

    print()