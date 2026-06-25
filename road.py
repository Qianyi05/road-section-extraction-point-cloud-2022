from pathlib import Path
import argparse
import math
import sqlite3

import numpy as np
import open3d as o3d
from matplotlib import pyplot as plt


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DB_PATH = PROJECT_ROOT / "db_road.db"
DEFAULT_OUTPUT_PATH = PROJECT_ROOT / "output" / "sectionData.txt"


def load_points(db_path, max_points=None):
    if not db_path.exists():
        raise FileNotFoundError(f"找不到数据库文件: {db_path}")

    sql = "SELECT ID_pnt, X, Y, Z, R, G, B FROM tbl_Points ORDER BY ID_pnt"
    params = ()
    if max_points:
        sql += " LIMIT ?"
        params = (max_points,)

    with sqlite3.connect(db_path) as conn:
        rows = conn.execute(sql, params).fetchall()

    if not rows:
        raise RuntimeError("数据库 tbl_Points 表中没有点云数据")

    points = np.asarray(rows, dtype=float)
    print(f"从点云数据库读取 {points.shape[0]} 个点")
    return points


def build_point_cloud(point_rows, flatten_z=False):
    coords = point_rows[:, 1:4].copy()
    if flatten_z:
        coords[:, 2] = 0

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(coords)
    pcd.colors = o3d.utility.Vector3dVector(point_rows[:, 4:7])
    return pcd


def pick_line_points(point_rows):
    pcd = build_point_cloud(point_rows)
    vis = o3d.visualization.VisualizerWithEditing()
    vis.create_window("选择两个点构成纵断面线", width=1824, height=1026, left=50, top=50)
    vis.add_geometry(pcd)
    vis.run()
    vis.destroy_window()

    picked = vis.get_picked_points()
    if len(picked) < 2:
        raise RuntimeError("需要在 Open3D 窗口中至少选择两个点")

    return point_rows[picked[:2], 1:4]


def get_azimuth(points):
    delta_x = points[1, 0] - points[0, 0]
    delta_y = points[1, 1] - points[0, 1]
    return math.atan2(delta_x, delta_y) % (2 * math.pi)


def get_dist(points):
    delta_x = points[1, 0] - points[0, 0]
    delta_y = points[1, 1] - points[0, 1]
    return math.sqrt(delta_x * delta_x + delta_y * delta_y)


def get_coord_from_line(start_end_points, segment_dist):
    line_azimuth = get_azimuth(start_end_points)
    line_dist = get_dist(start_end_points)
    point_count = int(line_dist / segment_dist)
    segment_points = np.empty([point_count + 1, 3])
    segment_points[:, 2].fill(0)
    segment_points[0, 0] = start_end_points[0, 0]
    segment_points[0, 1] = start_end_points[0, 1]

    dist = segment_dist
    for point_index in range(point_count):
        delta_x = dist * math.sin(line_azimuth)
        delta_y = dist * math.cos(line_azimuth)
        segment_points[point_index + 1, 0] = start_end_points[0, 0] + delta_x
        segment_points[point_index + 1, 1] = start_end_points[0, 1] + delta_y
        dist += segment_dist

    return segment_points


def get_average_elevate(point, pcd_tree, all_points_z, nearest_count):
    point_2d = np.asarray(point, dtype=float).copy()
    point_2d[2] = 0

    _, indexes, _ = pcd_tree.search_knn_vector_3d(point_2d, nearest_count)

    if len(indexes) == 0:
        return 0.0

    return float(np.mean(all_points_z[indexes]))


def get_cross_section(
    pcd_tree,
    all_points_z,
    nearest_count,
    middle_point,
    direction_azimuth,
    section_length,
    segment_dist,
):
    one_side_count = int(section_length / segment_dist) + 1
    cross_points = np.empty([one_side_count * 2 + 1, 3])
    cross_points[one_side_count, :] = middle_point

    dist = segment_dist
    azimuth_left = direction_azimuth - math.pi / 2
    azimuth_right = direction_azimuth + math.pi / 2

    for point_index in range(one_side_count):
        left_index = point_index
        right_index = point_index + one_side_count + 1

        cross_points[left_index, 0] = middle_point[0] + dist * math.sin(azimuth_left)
        cross_points[left_index, 1] = middle_point[1] + dist * math.cos(azimuth_left)
        cross_points[left_index, 2] = get_average_elevate(
            cross_points[left_index, :], pcd_tree, all_points_z, nearest_count
        )

        cross_points[right_index, 0] = middle_point[0] + dist * math.sin(azimuth_right)
        cross_points[right_index, 1] = middle_point[1] + dist * math.cos(azimuth_right)
        cross_points[right_index, 2] = get_average_elevate(
            cross_points[right_index, :], pcd_tree, all_points_z, nearest_count
        )

        dist += segment_dist

    return cross_points


def show_results(point_rows, direction_points, direction_section, cross_sections, direction_dist):
    pcd = build_point_cloud(point_rows)
    o3d.visualization.draw_geometries(
        [pcd],
        window_name="原始点云",
        width=1824,
        height=1026,
        left=50,
        top=50,
    )

    x_dist = np.arange(direction_section.shape[0]) * direction_dist
    plt.rcParams["font.family"] = ["STFangsong", "Arial Unicode MS", "DejaVu Sans"]
    plt.figure()
    plt.title("纵断面曲线")
    plt.xlabel("纵断面距离")
    plt.ylabel("高程")
    plt.plot(x_dist, direction_section[:, 2], "-.ob")

    fig = plt.figure()
    ax = plt.axes(projection="3d")
    ax.plot3D(direction_section[:, 0], direction_section[:, 1], direction_section[:, 2], "-xb")

    for section_index in range(cross_sections.shape[0]):
        ax.plot3D(
            cross_sections[section_index, :, 0],
            cross_sections[section_index, :, 1],
            cross_sections[section_index, :, 2],
            "-or",
        )

    ax.scatter(direction_points[:, 0], direction_points[:, 1], direction_points[:, 2], c="green")
    plt.show()


def get_points_by_ids(point_rows, start_id, end_id):
    id_to_row = {int(row[0]): row for row in point_rows}
    missing = [point_id for point_id in (start_id, end_id) if point_id not in id_to_row]
    if missing:
        raise RuntimeError(f"数据库中找不到点号: {missing}")
    return np.asarray([id_to_row[start_id][1:4], id_to_row[end_id][1:4]], dtype=float)


def parse_args():
    parser = argparse.ArgumentParser(description="基于点云数据库提取道路纵横断面")
    parser.add_argument("--db", type=Path, default=DEFAULT_DB_PATH, help="SQLite 数据库路径")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT_PATH, help="横断面数据输出路径")
    parser.add_argument("--max-points", type=int, default=900000, help="最多读取的点数，设为 0 表示读取全部")
    parser.add_argument("--direction-dist", type=float, default=20, help="纵断面取点间距")
    parser.add_argument("--cross-dist", type=float, default=3, help="横断面取点间距")
    parser.add_argument("--cross-length", type=float, default=8, help="横断面单侧长度")
    parser.add_argument("--nearest-count", type=int, default=5, help="平均高程使用的最近邻点数")
    parser.add_argument("--start-id", type=int, help="直接指定纵断面起点点号，不打开选点窗口")
    parser.add_argument("--end-id", type=int, help="直接指定纵断面终点点号，不打开选点窗口")
    parser.add_argument("--no-show", action="store_true", help="只导出结果，不显示图形窗口")
    return parser.parse_args()


def main():
    args = parse_args()
    max_points = args.max_points if args.max_points > 0 else None
    point_rows = load_points(args.db, max_points=max_points)
    all_points_z = point_rows[:, 3].copy()
    pcd_flattened = build_point_cloud(point_rows, flatten_z=True)
    pcd_tree = o3d.geometry.KDTreeFlann(pcd_flattened)

    if args.start_id and args.end_id:
        line_points = get_points_by_ids(point_rows, args.start_id, args.end_id)
    else:
        line_points = pick_line_points(point_rows)

    line_azimuth = get_azimuth(line_points)
    line_dist = get_dist(line_points)
    print(f"所选两点间方位角: {math.degrees(line_azimuth):.3f} 度; 距离: {line_dist:.3f}")

    direction_section = get_coord_from_line(line_points, args.direction_dist)
    cross_sections = np.empty(
        [
            direction_section.shape[0],
            (int(args.cross_length / args.cross_dist) + 1) * 2 + 1,
            3,
        ]
    )

    for index, point in enumerate(direction_section):
        point[2] = get_average_elevate(point, pcd_tree, all_points_z, args.nearest_count)
        cross_sections[index, :, :] = get_cross_section(
            pcd_tree,
            all_points_z,
            args.nearest_count,
            point,
            line_azimuth,
            args.cross_length,
            args.cross_dist,
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(args.output, cross_sections.reshape(-1, 3), fmt="%1.3f", delimiter=",")
    print(f"横断面数据保存成功: {args.output}")

    if not args.no_show:
        show_results(point_rows, line_points, direction_section, cross_sections, args.direction_dist)


if __name__ == "__main__":
    main()
