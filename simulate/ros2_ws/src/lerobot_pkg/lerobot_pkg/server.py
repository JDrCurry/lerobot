#!/usr/bin/env python3
# server.py - 无GUI版本
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Image
from cv_bridge import CvBridge
import websockets
import asyncio
import json
import threading
import base64
import cv2

class WebSocketROS2Bridge(Node):
    def __init__(self):
        super().__init__('lerobot_websocket_bridge')
        self.joint_publisher = self.create_publisher(JointState, '/joint_command', 10)
        
        # 创建摄像头订阅者
        self.cv_bridge = CvBridge()
        self.camera_subscriber = self.create_subscription(
            Image, 
            '/rgb_front',  # 根据实际话题名称调整
            self.camera_callback, 
            10
        )
        
        self.latest_camera_frame = None
        self.frame_lock = threading.Lock()
        
        self.get_logger().info('WebSocket ROS2桥接器启动')
    
    def camera_callback(self, msg):
        """处理摄像头数据"""
        try:
            # 将ROS2 Image消息转换为OpenCV格式
            cv_image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            
            # 压缩图像以减少传输数据量
            encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 70]  # 70%质量，减少带宽
            result, encoded_image = cv2.imencode('.jpg', cv_image, encode_param)
            
            if result:
                with self.frame_lock:
                    # 转换为base64字符串以便通过JSON传输
                    self.latest_camera_frame = base64.b64encode(encoded_image).decode('utf-8')
            
        except Exception as e:
            self.get_logger().error(f'处理摄像头数据错误: {e}')
    
    def get_latest_camera_frame(self):
        """获取最新的摄像头帧"""
        with self.frame_lock:
            return self.latest_camera_frame
    
    def publish_joint_state(self, data):
        """发布关节状态到ROS2"""
        try:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'lerobot_base'
            
            joint_names = data.get('joint_names', [])
            positions = data.get('joint_values', [0.0] * len(joint_names))
            
            msg.name = joint_names
            msg.position = positions
            
            self.joint_publisher.publish(msg)
            self.get_logger().info(f'发布关节状态: {positions[:3]}...')
            
        except Exception as e:
            self.get_logger().error(f'发布关节状态错误: {e}')

class WebSocketServer:
    def __init__(self, ros2_bridge, host='localhost', port=7885):
        self.ros2_bridge = ros2_bridge
        self.host = host
        self.port = port
        self.clients = set()
        self.camera_broadcast_interval = 0.033  # ~30fps
        self.is_broadcasting_camera = False
    
    async def handle_client(self, websocket, path):
        """处理WebSocket客户端连接"""
        self.clients.add(websocket)
        self.ros2_bridge.get_logger().info(f'新的WebSocket客户端连接: {websocket.remote_address}')
        
        # 发送连接成功消息
        await websocket.send(json.dumps({
            'type': 'connection',
            'status': 'connected',
            'message': '成功连接到WebSocket服务器'
        }))
        
        # 开始摄像头广播（如果没有正在广播）
        if not self.is_broadcasting_camera and self.clients:
            self.is_broadcasting_camera = True
            asyncio.create_task(self.broadcast_camera_data())
        
        try:
            async for message in websocket:
                try:
                    data = json.loads(message)
                    message_type = data.get('type', 'joint_state')
                    
                    if message_type == 'joint_state':
                        self.ros2_bridge.publish_joint_state(data)
                    
                    # 发送确认回执
                    response = {'status': 'success', 'type': message_type, 'timestamp': data.get('timestamp')}
                    await websocket.send(json.dumps(response))
                    
                except json.JSONDecodeError:
                    error_response = {'status': 'error', 'message': '无效的JSON格式'}
                    await websocket.send(json.dumps(error_response))
                except Exception as e:
                    self.ros2_bridge.get_logger().error(f'处理消息错误: {e}')
                    error_response = {'status': 'error', 'message': str(e)}
                    await websocket.send(json.dumps(error_response))
                    
        except websockets.exceptions.ConnectionClosed:
            self.ros2_bridge.get_logger().info('WebSocket连接关闭')
        finally:
            self.clients.remove(websocket)
            if not self.clients:
                self.is_broadcasting_camera = False
    
    async def broadcast_camera_data(self):
        """定期广播摄像头数据"""
        while self.is_broadcasting_camera and self.clients:
            try:
                camera_frame = self.ros2_bridge.get_latest_camera_frame()
                if camera_frame and self.clients:
                    message = {
                        'type': 'camera_frame',
                        'camera_data': camera_frame,
                        'timestamp': time.time(),
                        'format': 'jpg_base64'
                    }
                    
                    await self.broadcast(json.dumps(message))
                
                await asyncio.sleep(self.camera_broadcast_interval)
                
            except Exception as e:
                self.ros2_bridge.get_logger().error(f'广播摄像头数据错误: {e}')
                await asyncio.sleep(0.1)
    
    async def broadcast(self, message):
        """向所有客户端广播消息"""
        disconnected_clients = []
        
        for client in self.clients:
            try:
                await client.send(message)
            except (websockets.exceptions.ConnectionClosed, BrokenPipeError):
                disconnected_clients.append(client)
            except Exception as e:
                self.ros2_bridge.get_logger().error(f'发送消息错误: {e}')
                disconnected_clients.append(client)
        
        for client in disconnected_clients:
            self.clients.remove(client)
    
    async def start_server(self):
        """启动WebSocket服务器"""
        self.ros2_bridge.get_logger().info(f'启动WebSocket服务器: {self.host}:{self.port}')
        async with websockets.serve(self.handle_client, self.host, self.port):
            await asyncio.Future()

async def run_ros2_and_websocket():
    """同时运行ROS2和WebSocket服务器"""
    rclpy.init()
    ros2_bridge = WebSocketROS2Bridge()
    websocket_server = WebSocketServer(ros2_bridge)
    
    try:
        ros2_task = asyncio.create_task(run_ros2_spin(ros2_bridge))
        websocket_task = asyncio.create_task(websocket_server.start_server())
        
        await asyncio.wait([ros2_task, websocket_task], return_when=asyncio.FIRST_COMPLETED)
        
    except KeyboardInterrupt:
        ros2_bridge.get_logger().info('收到中断信号，关闭服务器...')
    finally:
        ros2_task.cancel()
        websocket_task.cancel()
        ros2_bridge.destroy_node()
        rclpy.shutdown()

async def run_ros2_spin(node):
    """在异步环境中运行ROS2 spin"""
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        await asyncio.sleep(0.01)

def main():
    print("启动WebSocket ROS2桥接服务器...")
    print("服务器将运行在: ws://localhost:7885")
    print("摄像头数据将从 /rgb_front 话题获取")
    print("按Ctrl+C停止服务器")
    
    asyncio.run(run_ros2_and_websocket())

if __name__ == "__main__":
    import time
    main()