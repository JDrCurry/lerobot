# python client_teleoperate.py --fps 40 --websocket_url ws://localhost:7885 --teleop.type=so101_leader --teleop.port=/dev/ttyACM0 --teleop.id=my_awesome_leader_arm

# 在现有代码基础上添加摄像头接收功能
import websockets
import asyncio
import json
import time
import numpy as np
from typing import Dict, Any, Optional
import base64
import cv2
import threading
import os

import logging
import time
from dataclasses import asdict, dataclass, field
from pprint import pformat

import draccus
import rerun as rr

from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig  # noqa: F401

from lerobot.teleoperators import (  # noqa: F401
    Teleoperator,
    TeleoperatorConfig,
    bi_so100_leader,
    gamepad,
    homunculus,
    koch_leader,
    make_teleoperator_from_config,
    so100_leader,
    so101_leader,
)
from lerobot.utils.robot_utils import busy_wait
from lerobot.utils.utils import init_logging, move_cursor_up
from lerobot.utils.visualization_utils import _init_rerun, log_rerun_data

def teleop_offset(action: list[float]):
    """关节偏置量"""
    action[0] -= -0.0612
    action[1] -= 0.0175
    action[2] -= 0.112
    action[3] -= 0.0447
    action[4] -= 0.35
    # 夹爪模型安装孔位与leader不同，但与follower相同，要再偏置0.795
    action[5] -= 0.948 - 0.795

@dataclass
class TeleoperateConfig:
    # 为teleop提供默认配置
    teleop: TeleoperatorConfig = field(default_factory=TeleoperatorConfig)
    
    # Limit the maximum frames per second.
    fps: int = 60
    teleop_time_s: float | None = None
    # Display all cameras on screen
    display_data: bool = False
    # WebSocket 配置
    websocket_url: str = "ws://localhost:7885"
    websocket_timeout: float = 10.0
    # 图片保存配置
    save_images: bool = True
    save_interval: float = 5.0  # 保存间隔（秒）
    save_directory: str = "saved_frames"  # 保存目录


class LerobotWebSocketClient:
    def __init__(self, server_url: str = "ws://localhost:7885", save_images: bool = True, save_interval: float = 5.0, save_directory: str = "saved_frames"):
        self.server_url = server_url
        self.websocket: Optional[websockets.WebSocketClientProtocol] = None
        self.connected = False
        self.save_images = save_images
        self.save_interval = save_interval
        self.save_directory = save_directory
        self.latest_camera_frame = None
        self.camera_frame_lock = threading.Lock()
        self._last_save_time = 0
        
        # 创建保存目录
        if self.save_images:
            os.makedirs(self.save_directory, exist_ok=True)
            print(f"📁 图片将保存到目录: {os.path.abspath(self.save_directory)}")
        
    async def connect(self, timeout: float = 10.0):
        """连接到WebSocket服务器"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            try:
                self.websocket = await websockets.connect(self.server_url)
                self.connected = True
                print(f"✅ 成功连接到WebSocket服务器: {self.server_url}")
                
                # 启动消息接收任务
                asyncio.create_task(self._receive_messages())
                
                return True
            except Exception as e:
                print(f"❌ 连接失败: {e}, 重试...")
                await asyncio.sleep(1.0)
        
        print("❌ 连接超时")
        return False
    
    async def _receive_messages(self):
        """接收服务器消息"""
        try:
            async for message in self.websocket:
                data = json.loads(message)
                
                if data.get('type') == 'camera_frame':
                    # 处理摄像头数据
                    camera_data = data.get('camera_data', '')
                    if camera_data:
                        # 解码base64图像数据
                        try:
                            jpg_data = base64.b64decode(camera_data)
                            np_arr = np.frombuffer(jpg_data, np.uint8)
                            img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                            
                            if img is not None:
                                # 保存图片功能
                                if self.save_images:
                                    current_time = time.time()
                                    if current_time - self._last_save_time >= self.save_interval:
                                        # 生成文件名：年月日-时分秒格式
                                        from datetime import datetime
                                        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                                        filename = f"{self.save_directory}/camera_frame_{timestamp}.jpg"
                                        
                                        # 保存图片
                                        success = cv2.imwrite(filename, img)
                                        if success:
                                            print(f"📸 保存图片: {filename}")
                                        else:
                                            print(f"❌ 保存图片失败: {filename}")
                                        
                                        self._last_save_time = current_time
                                
                                # 仍然保存最新的帧（可选，用于其他用途）
                                with self.camera_frame_lock:
                                    self.latest_camera_frame = img
                                    
                        except Exception as e:
                            print(f"❌ 解码摄像头数据错误: {e}")
                
                elif data.get('type') == 'connection':
                    print(f"📡 服务器消息: {data.get('message')}")
                
        except Exception as e:
            if self.connected:  # 只在连接状态下报告错误
                print(f"❌ 接收消息错误: {e}")

    async def send_action(self, action: Dict[str, float], joint_values: np.ndarray) -> bool:
        """发送遥操作action数据到ROS2"""
        if not self.connected or not self.websocket:
            print("❌ 未连接到服务器")
            return False
        
        try:
            message = {
                'type': 'joint_state',
                'action': action,
                'joint_values': joint_values.tolist(),
                'joint_names': ['shoulder_pan', 'shoulder_lift', 'elbow_flex',
                                'wrist_flex', 'wrist_roll', 'gripper'],
                'timestamp': time.time()
            }
            
            await self.websocket.send(json.dumps(message))
            return True
                
        except Exception as e:
            print(f"❌ 发送错误: {e}")
            return False
    
    async def close(self):
        """关闭连接"""
        if self.websocket:
            await self.websocket.close()
            self.connected = False
            print("✅ WebSocket连接已关闭")


async def teleop_loop_async(
    teleop: Teleoperator, 
    websocket_client: LerobotWebSocketClient,
    fps: int, 
    display_data: bool = False, 
    duration: float | None = None
):
    """异步遥操作主循环"""
    start = time.perf_counter()
    message_count = 0
    
    # 获取action键名用于显示
    sample_action = teleop.get_action()
    action_keys = list(sample_action.keys())
    display_len = max(len(key) for key in action_keys)
    
    while True:
        loop_start = time.perf_counter()
        
        # 获取遥操作action
        action = teleop.get_action()
        joint_values = [
                    action["shoulder_pan.pos"],
                    action["shoulder_lift.pos"],
                    action["elbow_flex.pos"],
                    action["wrist_flex.pos"],
                    action["wrist_roll.pos"],
                    action["gripper.pos"],
                ]
        
        joint_values = np.deg2rad(joint_values)
        teleop_offset(joint_values)

        # --- 低通滤波处理 ---
        alpha = 0.1  # 平滑系数，可调试
        if not hasattr(teleop_loop_async, "previous_joint_values"):
            teleop_loop_async.previous_joint_values = joint_values.copy()
        # 滤波: new = alpha * current + (1-alpha) * previous
        joint_values = alpha * np.array(joint_values) + (1 - alpha) * np.array(teleop_loop_async.previous_joint_values)
        teleop_loop_async.previous_joint_values = joint_values.copy()

        # 通过WebSocket发送action数据
        success = await websocket_client.send_action(action, joint_values)
        
        if success:
            message_count += 1
            print(f"✅ [{message_count}] 成功发送action数据")
        else:
            print("❌ 发送action数据失败")
        
        # 显示数据（可选）
        if display_data:
            # 这里可以添加其他显示逻辑
            pass
            
        # 控制循环频率
        dt_s = time.perf_counter() - loop_start
        await asyncio.sleep(max(0, 1/fps - dt_s))
        
        # 显示当前action信息
        loop_s = time.perf_counter() - loop_start
        print("\n" + "-" * (display_len + 10))
        print(f"{'ACTION':<{display_len}} | {'VALUE':>7}")
        for key, value in action.items():
            print(f"{key:<{display_len}} | {value:>7.2f} ")
        print(f"\n频率: {1/loop_s:.1f}Hz, 延时: {loop_s*1000:.1f}ms")
        print(f"总发送消息: {message_count}")
        
        # 检查是否达到运行时间限制
        if duration is not None and time.perf_counter() - start >= duration:
            print(f"⏰ 达到运行时间限制: {duration}秒")
            return
        
        # 清空之前的显示行
        move_cursor_up(len(action) + 6)


@draccus.wrap()
def teleoperate(cfg: TeleoperateConfig):
    """主遥操作函数（整合WebSocket）"""
    init_logging()
    logging.info(pformat(asdict(cfg)))
    
    if cfg.display_data:
        _init_rerun(session_name="teleoperation")

    # 初始化遥操作设备
    teleop = make_teleoperator_from_config(cfg.teleop)
    teleop.connect()
    
    # 初始化WebSocket客户端
    websocket_client = LerobotWebSocketClient(
        cfg.websocket_url, 
        cfg.save_images,
        cfg.save_interval,
        cfg.save_directory
    )
    
    async def run_async():
        """异步运行主循环"""
        # 连接WebSocket服务器
        if not await websocket_client.connect(cfg.websocket_timeout):
            logging.error("无法连接到WebSocket服务器")
            return
        
        try:
            print("🚀 开始遥操作循环...")
            print("按 Ctrl+C 停止")
            if cfg.save_images:
                print(f"📸 图片保存功能已启用，每 {cfg.save_interval} 秒保存一张图片到 {cfg.save_directory} 目录")
            
            await teleop_loop_async(
                teleop=teleop,
                websocket_client=websocket_client,
                fps=cfg.fps,
                display_data=cfg.display_data,
                duration=cfg.teleop_time_s
            )
            
        except KeyboardInterrupt:
            print("\n⏹️ 用户中断操作")
        except Exception as e:
            logging.error(f"运行错误: {e}")
            import traceback
            traceback.print_exc()
        finally:
            # 清理资源
            if cfg.display_data:
                rr.rerun_shutdown()
            await websocket_client.close()
            teleop.disconnect()
            print("✅ 资源清理完成")

    # 运行异步主循环
    asyncio.run(run_async())


def main():
    """主函数"""
    teleoperate()


if __name__ == "__main__":
    main()