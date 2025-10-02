from lerobot.robots import (  # noqa: F401
    Robot,
    RobotConfig,
    bi_so100_follower,
    hope_jr,
    koch_follower,
    make_robot_from_config,
    so100_follower,
    so101_follower,
    my_custom_follower
)
from robots.my_custom_follower.config_my_custom_robot import MyCustomRobotConfig
import time
import cv2
import numpy as np
# 创建完整的配置
robot_config = MyCustomRobotConfig(
    type="my_custom_robot",
    id="my_robot_v1",
    host="127.0.0.1",
    observation_port=65435,  # 接收观察数据的端口
    articulation_port=65433,  # 发送动作数据的端口
    # joint_names=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", 
    #              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],  # 根据你的机器人实际关节命名
    # camera_names=["wrist_camera", "overhead_camera"],  # 根据你的相机命名
    # max_relative_target=0.1  # 限制每次关节位置最大变化为0.1弧度
)

if __name__ == "__main__":
    # try:
        print("=== 简化调试版本 ===")
        
        robot = make_robot_from_config(robot_config)
        print("1. 机器人实例创建成功")
        
        robot.connect()
        print("2. connect() 方法调用完成")
        obs = robot.get_observation()  # 触发第一次数据接收
        print("   初始观测:", obs)
        
        while True:
            action = {}
    
    # 为每个关节设置不同的随机范围
            action['shoulder_pan'] = np.random.uniform(-1.5, 1.5)  # 弧度，较小范围
            action['shoulder_lift'] = np.random.uniform(-120, -80)  # 角度，大范围负值
            action['elbow_flex'] = np.random.uniform(80, 110)       # 角度，大范围正值
            action['wrist_flex'] = np.random.uniform(60, 80)        # 角度，中等范围
            action['wrist_roll'] = np.random.uniform(-20, 30)       # 角度，中等范围
            action['gripper'] = np.random.uniform(10, 25)           # 开合度，较小范围
            robot.send_action(action)
            time.sleep(1)
        
    #     # 直接检查关键属性
    #     print("3. 检查关键状态:")
    #     print(f"   is_connected(): {robot.is_connected()}")
    #     print(f"   observation_receiver: {hasattr(robot, 'observation_receiver')}")
        
    #     if hasattr(robot, 'observation_receiver'):
    #         print(f"   receiver.is_connected(): {robot.observation_receiver.is_connected()}")
    #         print(f"   articulation_names: {getattr(robot.observation_receiver, 'articulation_names', 'None')}")
    #         print(f"   image_names: {getattr(robot.observation_receiver, 'image_names', 'None')}")
        
    #     print("4. 等待5秒观察状态...")
    #     time.sleep(5)
        
    #     print("5. 最终状态检查:")
    #     print(f"   is_connected(): {robot.is_connected()}")
        
    #     if robot.is_connected():
    #         print("✓ 测试成功！")
    #     else:
    #         print("✗ 连接失败")
            
    # except Exception as e:
    #     print(f"错误: {e}")
    #     import traceback
    #     traceback.print_exc()
    # finally:
    #     if 'robot' in locals():
    #         robot.disconnect()