import websockets
import asyncio
import json
import time
import numpy as np
from typing import Dict, Any, Optional

class LerobotWebSocketClient:
    def __init__(self, server_url: str = "ws://localhost:7885"):
        self.server_url = server_url
        self.websocket: Optional[websockets.WebSocketClientProtocol] = None
        self.connected = False
        
    async def connect(self, timeout: float = 10.0):
        """连接到WebSocket服务器"""
        start_time = time.time()
        while time.time() - start_time < timeout:
            try:
                self.websocket = await websockets.connect(self.server_url)
                self.connected = True
                print(f"✅ 成功连接到WebSocket服务器: {self.server_url}")
                return True
            except Exception as e:
                print(f"❌ 连接失败: {e}, 重试...")
                await asyncio.sleep(1.0)
        
        print("❌ 连接超时")
        return False
    
    async def send_joint_state(self, joint_positions: np.ndarray, 
                             joint_names: Optional[list] = None,
                             velocities: Optional[np.ndarray] = None,
                             efforts: Optional[np.ndarray] = None) -> bool:
        """发送关节状态到ROS2"""
        if not self.connected or not self.websocket:
            print("❌ 未连接到服务器")
            return False
        
        try:
            if joint_names is None:
                joint_names = [f'joint_{i}' for i in range(len(joint_positions))]
            
            if velocities is None:
                velocities = np.zeros_like(joint_positions)
            
            if efforts is None:
                efforts = np.zeros_like(joint_positions)
            
            message = {
                'type': 'joint_state',
                'joint_names': joint_names,
                'positions': joint_positions.tolist(),
                'velocities': velocities.tolist(),
                'efforts': efforts.tolist(),
                'timestamp': time.time()
            }
            
            await self.websocket.send(json.dumps(message))
            
            # 等待服务器响应
            response = await asyncio.wait_for(self.websocket.recv(), timeout=5.0)
            response_data = json.loads(response)
            
            if response_data.get('status') == 'success':
                return True
            else:
                print(f"❌ 服务器返回错误: {response_data}")
                return False
                
        except asyncio.TimeoutError:
            print("❌ 发送超时")
            return False
        except Exception as e:
            print(f"❌ 发送错误: {e}")
            return False
    
    async def send_robot_state(self, gripper_position: float, 
                             additional_data: Dict[str, Any] = None) -> bool:
        """发送机器人状态到ROS2"""
        if not self.connected:
            return False
        
        try:
            message = {
                'type': 'robot_state',
                'gripper_position': gripper_position,
                'timestamp': time.time()
            }
            
            if additional_data:
                message.update(additional_data)
            
            await self.websocket.send(json.dumps(message))
            response = await asyncio.wait_for(self.websocket.recv(), timeout=5.0)
            response_data = json.loads(response)
            
            return response_data.get('status') == 'success'
            
        except Exception as e:
            print(f"发送机器人状态错误: {e}")
            return False
    
    async def close(self):
        """关闭连接"""
        if self.websocket:
            await self.websocket.close()
            self.connected = False
            print("连接已关闭")

# 示例使用类 - 你的lerobot应用
class LerobotApplication:
    def __init__(self):
        self.client = LerobotWebSocketClient()
        self.joint_positions = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        
    async def initialize(self):
        """初始化应用"""
        # 连接到WebSocket服务器
        if not await self.client.connect():
            return False
        
        print("✅ Lerobot应用初始化完成")
        return True
    
    def get_robot_data(self) -> np.ndarray:
        """获取机器人数据（替换为你的实际代码）"""
        # 模拟数据变化
        self.joint_positions += np.random.uniform(-0.05, 0.05, 6)
        # 限制关节范围
        self.joint_positions = np.clip(self.joint_positions, -3.14, 3.14)
        return self.joint_positions
    
    def format_joint_data(self, joint_data: np.ndarray, num_joints: int = 3) -> str:
        """格式化关节数据显示"""
        # 将numpy数组转换为列表并格式化每个元素
        formatted = [f"{x:.3f}" for x in joint_data[:num_joints]]
        return ", ".join(formatted)
    
    async def run_main_loop(self, duration: float = 60.0):
        """运行主循环"""
        if not self.client.connected:
            print("❌ 未连接到服务器")
            return
        
        print(f" 开始运行主循环，持续时间: {duration}秒")
        start_time = time.time()
        message_count = 0
        
        try:
            while time.time() - start_time < duration:
                # 获取lerobot数据
                joint_data = self.get_robot_data()
                
                # 发送到ROS2
                success = await self.client.send_joint_state(joint_data)
                
                if success:
                    message_count += 1
                    formatted_data = self.format_joint_data(joint_data, 3)
                    print(f" [{message_count}] 发送关节数据: [{formatted_data}]...")
                else:
                    print("❌ 发送失败")
                
                # 控制发送频率 (10Hz)
                await asyncio.sleep(0.05)
                
        except KeyboardInterrupt:
            print("⏹️ 用户中断")
        except Exception as e:
            print(f"❌ 运行错误: {e}")
            import traceback
            traceback.print_exc()  # 打印完整错误堆栈
        finally:
            await self.client.close()
            print(f" 总共发送了 {message_count} 条消息")

async def main():
    """主函数"""
    print("=== Lerobot WebSocket客户端 ===")
    
    # 创建应用实例
    app = LerobotApplication()
    
    # 初始化
    if not await app.initialize():
        print("❌ 初始化失败")
        return
    
    # 运行主循环
    await app.run_main_loop(duration=60)  # 运行60秒

if __name__ == "__main__":
    # 运行异步主函数
    asyncio.run(main())