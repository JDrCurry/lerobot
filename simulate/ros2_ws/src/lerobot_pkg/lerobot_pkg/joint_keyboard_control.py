#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import sys
import termios
import tty
import select

class JointKeyboardControl(Node):
    def __init__(self):
        super().__init__('joint_keyboard_control')
        self.publisher_ = self.create_publisher(JointState, '/joint_command', 10)
        
        # 使用定时器保持稳定发布频率
        self.timer = self.create_timer(0.01, self.publish_joint_command)  # 100Hz，降低频率

        self.joint_names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 
                           'wrist_flex', 'wrist_roll', 'gripper']
        
        # 当前位置和目标位置
        self.joint_positions = [0.0] * 6
        self.target_positions = [0.0] * 6
        
        self.selected_joint = 0
        self.step_size = 0.01  # 进一步减小步长，避免突变
        self.smoothing_factor = 0.05  # 降低平滑系数，减少抖动
        
        self.old_settings = termios.tcgetattr(sys.stdin)
        self.print_instructions()

    def print_instructions(self):
        print("\n=== 機械臂鍵盤控制 ===")
        print("1-6: 選擇關節")
        print("a/d: 調整目標位置（a=減小, d=增大）")
        print("z: 重新選擇關節")
        print("q: 退出程式")
        print("當前關節:", self.joint_names[self.selected_joint])
        print("目標位置:", self.target_positions[self.selected_joint])
        print("實際位置:", self.joint_positions[self.selected_joint])

    def get_key(self):
        if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
            return sys.stdin.read(1)
        return None

    def publish_joint_command(self):
        # 平滑过渡到目标位置，添加死区避免微小抖动
        for i in range(len(self.joint_positions)):
            error = self.target_positions[i] - self.joint_positions[i]
            
            # 添加死区，避免微小误差导致的抖动
            if abs(error) > 0.001:  # 1mm的死区
                self.joint_positions[i] += error * self.smoothing_factor
            else:
                # 在死区内，直接设置为目标位置
                self.joint_positions[i] = self.target_positions[i]
        
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.joint_positions
        self.publisher_.publish(msg)

    def run(self):
        try:
            tty.setcbreak(sys.stdin.fileno())

            while rclpy.ok():
                key = self.get_key()
                if key is not None:
                    if key in ['1', '2', '3', '4', '5', '6']:
                        self.selected_joint = int(key) - 1
                        print("\n已選擇關節:", self.joint_names[self.selected_joint])
                    
                    elif key == 'z':
                        print("\n重新選擇關節...")
                        self.print_instructions()
                    
                    elif key == 'a':
                        self.target_positions[self.selected_joint] -= self.step_size
                        print("目標位置 -:", round(self.target_positions[self.selected_joint], 3))
                    
                    elif key == 'd':
                        self.target_positions[self.selected_joint] += self.step_size
                        print("目標位置 +:", round(self.target_positions[self.selected_joint], 3))
                    
                    elif key == 'q':
                        print("\n退出程式...")
                        break
                
                rclpy.spin_once(self, timeout_sec=0.001)

        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)

def main(args=None):
    rclpy.init(args=args)
    joint_keyboard_control = JointKeyboardControl()
    
    try:
        joint_keyboard_control.run()
    except KeyboardInterrupt:
        pass
    finally:
        joint_keyboard_control.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()