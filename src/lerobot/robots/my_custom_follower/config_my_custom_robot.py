#!/usr/bin/env python

from dataclasses import dataclass, field
from lerobot.cameras import CameraConfig
from ..config import RobotConfig


@RobotConfig.register_subclass("my_custom_robot")
@dataclass
class MyCustomRobotConfig(RobotConfig):
    # 网络连接配置
    type: str = "my_custom_robot"
    host: str = "127.0.0.1"
    observation_port: int = 65435
    articulation_port: int = 65436
    
    # 机器人结构配置
    joint_names: list = field(default_factory=lambda: ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"])
    camera_names: list = field(default_factory=lambda: ["wrist", "front"])
    
    # 安全配置
    max_relative_target: float = None
    
    # 相机配置 - 直接在字段中设置默认值
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    
    
    # 添加缺失的字段
    use_degrees: bool = False

    def __post_init__(self):
        # 调用父类初始化
        super().__post_init__()
        # 确保 camera_names 与 cameras 的键一致
        self.camera_names = list(self.cameras.keys())
        # 对于仿真环境的摄像头，移除 index_or_path 要求
        for cam_name, cam_config in self.cameras.items():
            if hasattr(cam_config, 'index_or_path'):
                # 移除 index_or_path 属性，因为仿真环境不需要
                cam_config.index_or_path = None