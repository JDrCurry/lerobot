#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class ImageSubscriber(Node):
    """
    图像话题订阅节点
    """
    
    def __init__(self):
        super().__init__('image_subscriber')
        
        # 创建CV桥接器
        self.bridge = CvBridge()
        
        # 创建图像订阅者
        self.subscription = self.create_subscription(
            Image,
            'rgb_front',  # 请根据实际情况修改话题名
            self.image_callback,
            10
        )
        self.subscription  # 防止未使用变量警告
        
        self.get_logger().info('图像订阅节点已启动，等待图像消息...')
    
    def image_callback(self, msg):
        """
        图像话题回调函数
        """
        try:
            # 将ROS2 Image消息转换为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # 获取图像信息
            height, width, channels = cv_image.shape
            self.get_logger().info(f'收到图像: {width}x{height}, 通道数: {channels}')
            
            # 显示图像
            cv2.imshow('Image Subscriber', cv_image)
            cv2.waitKey(1)  # 需要这个来更新窗口
            
            # 可选：保存图像
            # cv2.imwrite('received_image.jpg', cv_image)
            
        except Exception as e:
            self.get_logger().error(f'图像处理错误: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    
    try:
        rclpy.spin(image_subscriber)
    except KeyboardInterrupt:
        pass
    finally:
        # 清理资源
        cv2.destroyAllWindows()
        image_subscriber.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()