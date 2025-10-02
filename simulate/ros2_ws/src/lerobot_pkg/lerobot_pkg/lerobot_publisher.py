import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import time
 
 
class TestROS2Bridge(Node):
    def __init__(self):
 
        super().__init__("test_ros2bridge")
 
        # 创建发布者。此发布者将发布 JointState 消息到 /joint_command 主题。
        self.publisher_ = self.create_publisher(JointState, "joint_command", 10)
 
        # 创建 JointState 消息
        self.joint_state = JointState()
 
        self.joint_state.name = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
            "gripper"
        ]
 
        num_joints = len(self.joint_state.name)
 
        # 确保 Kit 的编辑器处于播放状态以接收消息
        self.joint_state.position = np.array([0.0] * num_joints, dtype=np.float64).tolist()
        self.default_joints = [0, 0, 0, 0, 0, 0]
 
        # 将运动限制在较小范围内（增加幅度但保持平滑）
        self.max_joints = np.array(self.default_joints) + 0.2  # 增加到0.2弧度（约11.5度）
        self.min_joints = np.array(self.default_joints) - 0.2
 
        # 使用位置控制让机器人围绕每个关节摆动
        self.time_start = time.time()
        
        # 添加平滑滤波用的变量
        self.previous_position = np.array(self.default_joints, dtype=float)
        
        # 添加启动渐变控制，避免启动时突然抖动
        self.startup_duration = 2.0  # 启动缓冲期2秒
        self.is_startup_complete = False

        timer_period = 0.04  # 降低到25Hz，减少抖动风险
        self.timer = self.create_timer(timer_period, self.timer_callback)
 
    def timer_callback(self):
        self.joint_state.header.stamp = self.get_clock().now().to_msg()
        
        # 计算启动经过的时间
        elapsed_time = time.time() - self.time_start
        
        # 启动渐变控制
        if elapsed_time < self.startup_duration:
            # 启动期间：渐进式增加运动幅度和响应速度
            startup_progress = elapsed_time / self.startup_duration  # 0到1的进度
            
            # 渐进式运动幅度（从0开始逐渐增加到目标幅度）
            amplitude_factor = startup_progress ** 2  # 使用平方函数，让启动更平滑
            
            # 渐进式alpha系数（从很小开始逐渐增加）
            alpha = 0.05 + (0.20 * startup_progress)  # 从0.05渐增到0.25
            
            # 启动时的运动频率也要渐进
            frequency_factor = startup_progress * 0.5  # 频率从0逐渐增加到0.5Hz
        else:
            # 启动完成后：使用正常参数
            if not self.is_startup_complete:
                self.is_startup_complete = True
                self.get_logger().info("启动渐变完成，进入正常运动模式")
            
            amplitude_factor = 1.0
            alpha = 0.25
            frequency_factor = 0.5
        
        # 使用渐变参数计算正弦波运动
        slow_time = (elapsed_time) * frequency_factor
        
        # 计算目标位置（应用幅度渐变）
        target_position = (
            np.sin(slow_time) * (self.max_joints - self.min_joints) * 0.5 * amplitude_factor + self.default_joints
        )
        
        # 应用动态alpha低通滤波器
        filtered_position = alpha * target_position + (1 - alpha) * self.previous_position
        
        # 更新上一次的位置
        self.previous_position = filtered_position
        
        # 设置关节位置
        self.joint_state.position = filtered_position.tolist()
 
        # 将消息发布到主题
        self.publisher_.publish(self.joint_state)
 
 
def main(args=None):
    rclpy.init(args=args)
 
    ros2_publisher = TestROS2Bridge()
 
    rclpy.spin(ros2_publisher)
 
    # 显式销毁节点
    ros2_publisher.destroy_node()
    rclpy.shutdown()
 
 
if __name__ == "__main__":
    main()
