#!/usr/bin/env python3
"""
PGM-PCD 对齐可视化工具 v2
移动PCD点云来对齐固定的PGM地图，然后反推出正确的origin

使用方法:
    python3 pgm_pcd_aligner.py <pgm_file> <pcd_file> [resolution]

键盘控制:
    W/S: Y轴移动PCD (+/-)
    A/D: X轴移动PCD (+/-)
    Q/E: 旋转PCD (逆/顺时针)
    +/-: 调整移动步长
    P: 打印计算出的origin坐标
    R: 重置位置
    ESC: 退出

原理说明:
    - PGM地图固定在原点（左下角为0,0）
    - 通过移动PCD来找到正确对齐位置
    - origin = -pcd_offset (反向计算)
"""

import sys
import numpy as np
import open3d as o3d
from PIL import Image


class PgmPcdAligner:
    def __init__(self, pgm_path, pcd_path, resolution=0.05):
        self.pgm_path = pgm_path
        self.pcd_path = pcd_path
        self.resolution = resolution
        self.step = 0.1  # 移动步长(米)
        self.rotation_step = 0.02  # 旋转步长(弧度)
        
        # PCD的偏移量（相对于原始位置）
        self.pcd_offset_x = 0.0
        self.pcd_offset_y = 0.0
        self.pcd_rotation = 0.0
        
        # 加载数据
        self.load_pgm()
        self.load_pcd()
        
        # 创建可视化
        self.vis = o3d.visualization.VisualizerWithKeyCallback()
        self.setup_visualization()
    
    def load_pgm(self):
        """加载PGM并转换为点云（仅障碍物点），固定在原点"""
        img = Image.open(self.pgm_path)
        self.pgm_data = np.array(img)
        self.pgm_height, self.pgm_width = self.pgm_data.shape
        
        print(f"PGM尺寸: {self.pgm_width} x {self.pgm_height} 像素")
        print(f"分辨率: {self.resolution} m/pixel")
        
        map_width_m = self.pgm_width * self.resolution
        map_height_m = self.pgm_height * self.resolution
        print(f"地图范围: {map_width_m:.2f} x {map_height_m:.2f} 米")
        
        # 提取障碍物点 (深色区域)
        obstacle_threshold = 100
        obstacles = np.where(self.pgm_data < obstacle_threshold)
        
        # 转换为世界坐标，PGM左下角为原点(0,0)
        points = []
        for row, col in zip(obstacles[0], obstacles[1]):
            x = col * self.resolution
            y = (self.pgm_height - row - 1) * self.resolution
            z = 0.0
            points.append([x, y, z])
        
        self.pgm_cloud = o3d.geometry.PointCloud()
        self.pgm_cloud.points = o3d.utility.Vector3dVector(np.array(points))
        
        # PGM用蓝色显示
        colors = np.zeros((len(points), 3))
        colors[:, 2] = 1.0
        self.pgm_cloud.colors = o3d.utility.Vector3dVector(colors)
        
        print(f"PGM障碍物点数: {len(points)}")
        print(f"PGM X范围: [0, {map_width_m:.2f}]")
        print(f"PGM Y范围: [0, {map_height_m:.2f}]")
    
    def load_pcd(self):
        """加载PCD点云"""
        self.pcd_cloud_original = o3d.io.read_point_cloud(self.pcd_path)
        points = np.asarray(self.pcd_cloud_original.points)
        
        # 只保留地面附近的点
        z_min, z_max = -0.5, 0.5
        mask = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
        self.pcd_points_original = points[mask].copy()
        self.pcd_points_original[:, 2] = 0.0  # 投影到Z=0平面
        
        self.pcd_cloud = o3d.geometry.PointCloud()
        self.pcd_cloud.points = o3d.utility.Vector3dVector(self.pcd_points_original)
        
        # PCD用红色显示
        colors = np.ones((len(self.pcd_points_original), 3))
        colors[:, 0] = 1.0
        colors[:, 1] = 0.3
        colors[:, 2] = 0.3
        self.pcd_cloud.colors = o3d.utility.Vector3dVector(colors)
        
        print(f"\nPCD点数: {len(self.pcd_points_original)}")
        print(f"PCD原始 X范围: [{self.pcd_points_original[:,0].min():.3f}, {self.pcd_points_original[:,0].max():.3f}]")
        print(f"PCD原始 Y范围: [{self.pcd_points_original[:,1].min():.3f}, {self.pcd_points_original[:,1].max():.3f}]")
    
    def update_pcd_transform(self):
        """根据当前偏移量更新PCD点云位置"""
        cos_r = np.cos(self.pcd_rotation)
        sin_r = np.sin(self.pcd_rotation)
        
        transformed = self.pcd_points_original.copy()
        
        # 先旋转
        transformed[:, 0] = self.pcd_points_original[:, 0] * cos_r - self.pcd_points_original[:, 1] * sin_r
        transformed[:, 1] = self.pcd_points_original[:, 0] * sin_r + self.pcd_points_original[:, 1] * cos_r
        
        # 再平移
        transformed[:, 0] += self.pcd_offset_x
        transformed[:, 1] += self.pcd_offset_y
        
        self.pcd_cloud.points = o3d.utility.Vector3dVector(transformed)
    
    def get_origin(self):
        """
        计算YAML中的origin
        
        原理：
        - PGM固定在原点(0,0)
        - 我们把PCD移动了(offset_x, offset_y)来对齐
        - 这意味着在真实世界中，PGM左下角的位置是(-offset_x, -offset_y)
        - 因此 origin = [-offset_x, -offset_y, 0]
        """
        # PCD->MAP: p_map = R * p_pcd + t
        # MAP->PCD: p_pcd = R^T * (p_map - t)
        # origin 是 map 坐标(0,0)在 pcd/world 下的位置
        cos_r = np.cos(self.pcd_rotation)
        sin_r = np.sin(self.pcd_rotation)
        t_x = self.pcd_offset_x
        t_y = self.pcd_offset_y

        origin_x = -(cos_r * t_x + sin_r * t_y)
        origin_y = -(-sin_r * t_x + cos_r * t_y)
        origin_yaw = -self.pcd_rotation
        return origin_x, origin_y, origin_yaw
    
    def print_origin(self):
        """打印当前origin"""
        ox, oy, oz = self.get_origin()
        print("\n" + "="*60)
        print("当前YAML origin配置 (复制到floor1.yaml):")
        print(f"origin: [{ox:.2f}, {oy:.2f}, {oz:.3f}]")
        print("="*60)
        print(f"PCD偏移量: X={self.pcd_offset_x:.2f}, Y={self.pcd_offset_y:.2f}")
        print(f"旋转角度: {np.degrees(self.pcd_rotation):.1f}° (origin yaw 为其相反数)")
        print()
        return False
    
    def setup_visualization(self):
        """设置可视化窗口和键盘回调"""
        self.vis.create_window("PGM-PCD对齐 (蓝=PGM固定, 红=PCD可移动)", width=1280, height=720)
        
        self.vis.add_geometry(self.pgm_cloud)
        self.vis.add_geometry(self.pcd_cloud)
        
        # 添加坐标轴
        coord = o3d.geometry.TriangleMesh.create_coordinate_frame(size=2.0)
        self.vis.add_geometry(coord)
        
        # 添加网格辅助线
        self.add_grid()
        
        # 注册键盘回调
        self.vis.register_key_callback(ord('W'), lambda v: self.move(0, self.step))
        self.vis.register_key_callback(ord('S'), lambda v: self.move(0, -self.step))
        self.vis.register_key_callback(ord('A'), lambda v: self.move(-self.step, 0))
        self.vis.register_key_callback(ord('D'), lambda v: self.move(self.step, 0))
        self.vis.register_key_callback(ord('Q'), lambda v: self.rotate(-self.rotation_step))
        self.vis.register_key_callback(ord('E'), lambda v: self.rotate(self.rotation_step))
        self.vis.register_key_callback(ord('='), lambda v: self.change_step(1.5))
        self.vis.register_key_callback(ord('-'), lambda v: self.change_step(0.67))
        self.vis.register_key_callback(ord('P'), lambda v: self.print_origin())
        self.vis.register_key_callback(ord('R'), lambda v: self.reset())
        
        # 数字键快速切换步长
        self.vis.register_key_callback(ord('1'), lambda v: self.set_step(0.01))  # 1cm精细
        self.vis.register_key_callback(ord('2'), lambda v: self.set_step(0.05))  # 5cm
        self.vis.register_key_callback(ord('3'), lambda v: self.set_step(0.1))   # 10cm
        self.vis.register_key_callback(ord('4'), lambda v: self.set_step(0.5))   # 50cm粗调
    
    def add_grid(self):
        """添加地面网格"""
        lines = []
        points = []
        point_idx = 0
        
        # 创建10m x 10m网格
        for i in range(-5, 16):
            # 水平线
            points.append([i, -5, 0])
            points.append([i, 15, 0])
            lines.append([point_idx, point_idx + 1])
            point_idx += 2
            
            # 垂直线
            points.append([-5, i, 0])
            points.append([15, i, 0])
            lines.append([point_idx, point_idx + 1])
            point_idx += 2
        
        line_set = o3d.geometry.LineSet()
        line_set.points = o3d.utility.Vector3dVector(points)
        line_set.lines = o3d.utility.Vector2iVector(lines)
        colors = [[0.3, 0.3, 0.3] for _ in range(len(lines))]
        line_set.colors = o3d.utility.Vector3dVector(colors)
        
        self.vis.add_geometry(line_set)
    
    def move(self, dx, dy):
        """移动PCD"""
        self.pcd_offset_x += dx
        self.pcd_offset_y += dy
        self.update_pcd_transform()
        self.vis.update_geometry(self.pcd_cloud)
        ox, oy, _ = self.get_origin()
        print(f"PCD偏移: ({self.pcd_offset_x:.2f}, {self.pcd_offset_y:.2f}) → origin: [{ox:.2f}, {oy:.2f}, yaw]")
        return False
    
    def rotate(self, angle):
        """旋转PCD"""
        self.pcd_rotation += angle
        self.update_pcd_transform()
        self.vis.update_geometry(self.pcd_cloud)
        print(f"旋转: {np.degrees(self.pcd_rotation):.1f}°")
        return False
    
    def change_step(self, factor):
        """调整步长"""
        self.step *= factor
        print(f"步长: {self.step:.3f} 米")
        return False
    
    def set_step(self, value):
        """设置步长为指定值"""
        self.step = value
        print(f"步长设为: {self.step:.2f} 米 ({int(self.step*100)}cm)")
        return False
    
    def reset(self):
        """重置位置"""
        self.pcd_offset_x = 0.0
        self.pcd_offset_y = 0.0
        self.pcd_rotation = 0.0
        self.update_pcd_transform()
        self.vis.update_geometry(self.pcd_cloud)
        print("位置已重置")
        return False
    
    def run(self):
        """运行可视化"""
        print("\n" + "="*60)
        print("使用说明:")
        print("  蓝色 = PGM地图 (固定不动)")
        print("  红色 = PCD点云 (用键盘移动)")
        print("")
        print("  W/S: 上下移动PCD")
        print("  A/D: 左右移动PCD")
        print("  Q/E: 旋转PCD")
        print("  +/-: 调整步长")
        print("  P: 打印计算出的origin")
        print("  R: 重置")
        print("="*60 + "\n")
        
        self.vis.run()
        self.vis.destroy_window()
        
        print("\n最终配置:")
        self.print_origin()


def main():
    if len(sys.argv) < 3:
        print("用法: python3 pgm_pcd_aligner.py <pgm_file> <pcd_file> [resolution]")
        print("")
        print("示例:")
        print("  python3 pgm_pcd_aligner.py floor1.pgm floor1.pcd 0.05")
        sys.exit(1)
    
    pgm_path = sys.argv[1]
    pcd_path = sys.argv[2]
    resolution = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
    
    aligner = PgmPcdAligner(pgm_path, pcd_path, resolution)
    aligner.run()


if __name__ == "__main__":
    main()
