#!/usr/bin/env python

import logging
import time
from functools import cached_property
from typing import Any
import numpy as np

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from .config_my_custom_robot import MyCustomRobotConfig

from lerobot.m_script.articulation_socket import ArticulationSender
from lerobot.m_script.observation_socket import ObservationReceiver


logger = logging.getLogger(__name__)


class MyCustomRobot(Robot):
    """
    自定义仿真机器人
    """

    config_class = MyCustomRobotConfig
    name = "my_custom_robot"

    def __init__(self, config: MyCustomRobotConfig):
        super().__init__(config)
        self.config = config
        
        # 初始化仿真连接
        self._sim_interface = None
        
        # 初始化关节状态
        self._joint_state = {joint: 0.0 for joint in config.joint_names}
        self._camera_state = {}
        for camera_name in self.config.camera_names:
            self._camera_state[camera_name] = np.zeros((480, 640, 3), dtype=np.uint8)

        self.articulation_sender = None
        self.observation_receiver = None
        
        # 标定状态
        self._calibrated = False
        
        self.cameras = self.config.cameras
        
    def on_data_received(self, articulation, images, timestamp):
        """回调函数，处理接收到的数据"""
        self._joint_state = {key: articulation[i] for i, key in enumerate(self.config.joint_names)}
        self._camera_state = {key: images[i] for i, key in enumerate(self.config.camera_names)}

    @property
    def _motors_ft(self) -> dict[str, Any]:
        """关节特征 - 不使用 images 前缀"""
        print("【DEBUG】",{f"{joint}.pos": float for joint in self.config.joint_names})
        return {f"{joint}.pos": float for joint in self.config.joint_names}
    @property
    def _cameras_ft(self) -> dict[str, Any]:
        """相机特征 - 使用正确的格式"""
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, Any]:
        return {**self._motors_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, Any]:
        return {f"{joint}.pos": float for joint in self.config.joint_names}

    @property
    def is_connected(self) -> bool:
        """检查是否连接到仿真环境"""
        return self._sim_interface is not None 

    def _connect_to_simulation(self, host: str, observation_port: int, articulation_port: int) -> dict:
        """连接到仿真环境的辅助方法"""
        # 创建动作数据发送器
        self.articulation_sender = ArticulationSender(host, articulation_port)
        time.sleep(1)  # 等待连接稳定
        # 创建观察数据接收器
        self.observation_receiver = ObservationReceiver(host, observation_port)
        self.observation_receiver.set_data_callback(self.on_data_received)

        # 启动观察数据接收
        self.observation_receiver.start_receiving()
        
        # 等待连接建立
        max_wait_time = 100
        start_time = time.time()
        
        print(f"开始连接到仿真环境: {host}:{observation_port}(观察), {host}:{articulation_port}(动作)")
        
        while time.time() - start_time < max_wait_time:
            if self.observation_receiver.is_connected():
                print("✓ 仿真环境连接成功!")
                
                # 更新关节和相机名称
                self.config.joint_names = self.observation_receiver.articulation_names
                self.config.camera_names = self.observation_receiver.image_names
                
                # 更新相机状态缓冲区
                for camera in self.config.camera_names:
                    if camera not in self._camera_state:
                        # 使用仿真环境提供的图像尺寸，如果没有则使用默认值
                        if hasattr(self.observation_receiver, 'image_shapes') and self.observation_receiver.image_shapes:
                            idx = self.observation_receiver.image_names.index(camera)
                            shape = self.observation_receiver.image_shapes[idx]
                            self._camera_state[camera] = np.zeros(shape, dtype=np.uint8)
                        else:
                            self._camera_state[camera] = np.zeros((480, 640, 3), dtype=np.uint8)
                
                # 初始化 cameras 字典用于兼容性（空字典，因为不需要实际摄像头）
                self.cameras = {cam: None for cam in self.config.camera_names}
                
                connection_status = {
                    'success': True,
                    'message': "成功连接到仿真环境",
                    'host': host,
                    'observation_port': observation_port,
                    'articulation_port': articulation_port
                }
                return connection_status
                
            print("等待观察数据连接...")
            time.sleep(1)
        
        raise DeviceNotConnectedError(f"在{max_wait_time}秒内未能建立连接")

    def connect(self, calibrate: bool = True) -> None:
        """连接到仿真环境"""
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        try:
            self._sim_interface = self._connect_to_simulation(
                self.config.host,
                self.config.observation_port, 
                self.config.articulation_port
            )
            
            # 初始化机器人状态
            self._initialize_robot_state()
            
            # 如果需要标定，执行标定
            if calibrate:
                self.calibrate()
            
            logger.info(f"{self} connected to simulation.")
            print("✓ 机器人连接完成")
            
        except Exception as e:
            raise DeviceNotConnectedError(f"Failed to connect to simulation: {e}")

    def _initialize_robot_state(self) -> None:
        """初始化机器人状态"""
        # 从仿真环境获取初始关节状态
        if self._sim_interface:
            self._joint_state = self._get_sim_joint_states()

    def _get_sim_joint_states(self) -> dict[str, float]:
        """从仿真环境获取关节状态"""
        return self._joint_state

    def _set_sim_joint_commands(self, commands: dict[str, float]) -> None:
        """向仿真环境发送关节命令（弧度转角度）"""
        if self.articulation_sender:
            joint_states = [
                np.deg2rad(commands[joint.removesuffix('.pos')]) 
                for joint in self.config.joint_names
            ]
            self.articulation_sender.send_array(np.array(joint_states, dtype=np.float32))
            
    def get_observation(self) -> dict[str, Any]:
        """获取机器人当前观测"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        obs_dict = {}
        
        # 读取关节位置 - 修复多余的 .pos 后缀
        joint_states = self._get_sim_joint_states()
        for joint, pos in joint_states.items():
            # 移除多余的 .pos 后缀
            if joint.endswith('.pos.pos'):
                key = joint[:-4]  # 移除最后一个 .pos
            elif joint.endswith('.pos'):
                key = joint  # 保持原样
            else:
                key = f"{joint}.pos"  # 添加 .pos
            obs_dict[key] = pos

        # 捕获摄像头图像（从仿真环境接收）
        for cam_key, cam in self._camera_state.items():
            # 添加图像数据检查
            if cam is not None and isinstance(cam, np.ndarray):
                obs_dict[cam_key] = cam
                # 调试输出（只在第一次时打印）
                if not hasattr(self, '_image_debug_printed'):
                    print(f"Image data - {cam_key}: shape={cam.shape}, dtype={cam.dtype}, range=[{cam.min()}, {cam.max()}]")
            else:
                # 如果没有图像数据，创建默认图像
                obs_dict[cam_key] = np.zeros((480, 640, 3), dtype=np.uint8)
                if not hasattr(self, '_image_debug_printed'):
                    print(f"WARNING: No image data for {cam_key}, using zeros")
        
        # 标记已打印调试信息
        self._image_debug_printed = True
        
        return obs_dict

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """发送动作命令到仿真机器人"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # 提取目标关节位置
        goal_pos = {
            key.removesuffix(".pos"): val 
            for key, val in action.items() 
            if key.endswith(".pos")
        }
        if self.config.max_relative_target is not None:
            present_pos = self.bus.sync_read("Present_Position")
            goal_present_pos = {key: (g_pos, present_pos[key]) for key, g_pos in goal_pos.items()}
            goal_pos = ensure_safe_goal_position(goal_present_pos, self.config.max_relative_target)
        # 发送命令到仿真环境
        self._set_sim_joint_commands(goal_pos)
        
        # 返回实际发送的动作
        return action

    def disconnect(self) -> None:
        """断开与仿真环境的连接"""
        if self._sim_interface:
            print("正在断开仿真环境连接...")
            time.sleep(2)
            # 停止观察数据接收
            if self.observation_receiver:
                self.observation_receiver.stop()
            
            # 关闭动作数据发送器 - 由于 ArticulationSender 没有 close 方法，直接设为 None
            if self.articulation_sender:
                # ArticulationSender 每次发送都会新建连接并自动关闭，所以不需要显式关闭
                self.articulation_sender = None
            
            self._sim_interface = None
            self._calibrated = False
            self.cameras = {}
            print("仿真环境连接已断开")

    def calibrate(self) -> None:
        """标定机器人"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected for calibration")
        
        logger.info(f"Starting calibration for {self}")
        
        # 这里实现你的标定逻辑
        # 例如：移动到标定位置、读取传感器数据等
        
        # 模拟标定过程
        time.sleep(2)  # 模拟标定时间
        
        self._calibrated = True
        logger.info(f"{self} calibration completed")

    def is_calibrated(self) -> bool:
        """检查机器人是否已标定"""
        return self._calibrated

    def configure(self, **kwargs) -> None:
        """配置机器人参数"""
        # 更新配置参数
        for key, value in kwargs.items():
            if hasattr(self.config, key):
                setattr(self.config, key, value)
                logger.info(f"Updated {key} to {value}")
            else:
                logger.warning(f"Unknown configuration parameter: {key}")

    # 仿真特有的方法
    def reset(self) -> None:
        """重置仿真环境到初始状态"""
        if self.is_connected:
            # 实现重置逻辑
            self._initialize_robot_state()
            logger.info(f"{self} reset to initial state.")

    def step_simulation(self) -> None:
        """单步仿真（如果仿真环境需要手动推进）"""
        if self._sim_interface:
            # 实现单步仿真逻辑
            pass

    def __del__(self):
        """析构函数，确保断开连接"""
        self.disconnect()