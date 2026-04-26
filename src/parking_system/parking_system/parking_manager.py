import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PoseStamped
import math
import threading
import time

class ParkingManager(Node):
    def __init__(self):
        super().__init__('parking_manager')

        # ==========================================
        # 1. 🌟 终极核心可调参数区 (全部解耦，自由调参)
        # ==========================================
        # --- [车位物理尺寸] ---
        self.declare_parameter('perp_width', 1.0)    # 垂直车位宽
        self.declare_parameter('perp_length', 1.5)   # 垂直车位长
        self.declare_parameter('para_width', 1.1)    # 侧方车位宽 (侧方通常更长)
        self.declare_parameter('para_length', 1.5)   # 侧方车位长
        self.declare_parameter('angl_width', 1.04)   # 斜列车位宽
        self.declare_parameter('angl_length', 2.0)   # 斜列车位长
        self.declare_parameter('angl_yaw', -2.618)   # 🌟 修正：斜列最终驻车朝向 (车头朝外)

        # --- [垂直泊车 (PERP) 逻辑微调] ---
        self.declare_parameter('perp_stage_x', 2.2)      # 往前多开的距离
        self.declare_parameter('perp_stage_y', 2.0)      # 旁边的通道偏移量
        self.declare_parameter('perp_stage_yaw', 0.0)    # 车身保持平直
        self.declare_parameter('perp_final_offset', 0.2) # 终点往车位深处多扎的距离

        # --- [侧方泊车 (PARA) 前置点微调] ---
        # 🌟 根据实测 5 号车位: spot(-3.0, 3.5) -> stage(-1.8, 5.0, 1.571) -> final(-3.2, 3.35, 1.571)
        self.declare_parameter('para_stage_x', 1.2)        # 倒车起点 X 偏移 (-1.8 - (-3.0) = 1.2)
        self.declare_parameter('para_stage_y', 2.3)       # 倒车起点 Y 偏移 (5.0 - 3.5 = 1.5)
        self.declare_parameter('para_stage_yaw', 1.571)    # 侧方倒车起点车身朝向 (平行通道)
        self.declare_parameter('para_final_offset_x', -0.2)  # 终点最佳位置 X 补偿 (-3.2 - (-3.0) = -0.2)
        self.declare_parameter('para_final_offset_y', -0.15) # 终点最佳位置 Y 补偿 (3.35 - 3.5 = -0.15)

        # --- [斜列泊车 (ANGL) 逻辑微调] ---
        # 🌟 根据实测 57 号车位: spot(15.0, 1.9) -> stage(13.7, 0.15, -1.571) -> final(15.2, 2.0, -2.618)
        self.declare_parameter('angl_stage_x', -2.0)     # 倒车起点 X 偏移
        self.declare_parameter('angl_stage_y', -3.0)    # 倒车起点 Y 偏移
        self.declare_parameter('angl_stage_yaw', -1.571) # 倒车起点车身朝向 (向下)
        self.declare_parameter('angl_final_offset_x', 0.2) # 终点最佳位置 X 补偿
        self.declare_parameter('angl_final_offset_y', 0.1) # 终点最佳位置 Y 补偿

        # 读取参数
        self.p_w = {'PERP': self.get_parameter('perp_width').value, 
                    'PARA': self.get_parameter('para_width').value, 
                    'ANGL': self.get_parameter('angl_width').value}
        self.p_l = {'PERP': self.get_parameter('perp_length').value, 
                    'PARA': self.get_parameter('para_length').value, 
                    'ANGL': self.get_parameter('angl_length').value}
        self.angl_yaw_val = self.get_parameter('angl_yaw').value

        # ==========================================
        # 2. 载入 78 个车位坐标 (已根据 txt 完整录入)
        # ==========================================
        raw_spots = [
            # --- 侧方停车位 (PARA) ---
            (1, 'PARA', -3.000, -2.500, False), (3, 'PARA', -3.000, 0.500, False),
            (4, 'PARA', -3.000, 2.000, False), (6, 'PARA', -3.000, 5.000, False),
            (9, 'PARA', -3.000, 9.500, False), (2, 'PARA', -3.000, -1.000, True),
            (5, 'PARA', -3.000, 3.500, True), (7, 'PARA', -3.000, 6.500, True),
            (8, 'PARA', -3.000, 8.000, True),

            # --- 垂直停车位 (PERP) ---
            (10, 'PERP', 0.500, -2.500, False), (11, 'PERP', 1.500, -2.500, False),
            (13, 'PERP', 3.500, -2.500, False), (15, 'PERP', 5.500, -2.500, False),
            (16, 'PERP', 6.500, -2.500, False), (18, 'PERP', 8.500, -2.500, False),
            (19, 'PERP', 9.500, -2.500, False), (20, 'PERP', 10.500, -2.500, False),
            (21, 'PERP', 0.500, 2.500, False), (22, 'PERP', 1.500, 2.500, False),
            (23, 'PERP', 2.500, 2.500, False), (26, 'PERP', 5.500, 2.500, False),
            (28, 'PERP', 7.500, 2.500, False), (30, 'PERP', 9.500, 2.500, False),
            (32, 'PERP', 0.500, 4.500, False), (35, 'PERP', 3.500, 4.500, False),
            (37, 'PERP', 5.500, 4.500, False), (39, 'PERP', 7.500, 4.500, False),
            (41, 'PERP', 9.500, 4.500, False), (42, 'PERP', 10.500, 4.500, False),
            (43, 'PERP', 0.500, 10.500, False), (44, 'PERP', 1.500, 10.500, False),
            (46, 'PERP', 3.500, 10.500, False), (48, 'PERP', 5.500, 10.500, False),
            (50, 'PERP', 7.500, 10.500, False), (12, 'PERP', 2.500, -2.500, True),
            (14, 'PERP', 4.500, -2.500, True), (17, 'PERP', 7.500, -2.500, True),
            (24, 'PERP', 3.500, 2.500, True), (25, 'PERP', 4.500, 2.500, True),
            (27, 'PERP', 6.500, 2.500, True), (29, 'PERP', 8.500, 2.500, True),
            (31, 'PERP', 10.500, 2.500, True), (33, 'PERP', 1.500, 4.500, True),
            (34, 'PERP', 2.500, 4.500, True), (36, 'PERP', 4.500, 4.500, True),
            (38, 'PERP', 6.500, 4.500, True), (40, 'PERP', 8.500, 4.500, True),
            (45, 'PERP', 2.500, 10.500, True), (47, 'PERP', 4.500, 10.500, True),
            (49, 'PERP', 6.500, 10.500, True), (51, 'PERP', 8.500, 10.500, True),
            (52, 'PERP', 9.500, 10.500, True), (53, 'PERP', 10.500, 10.500, True),

            # --- 斜列停车位 (ANGL) ---
            (54, 'ANGL', 15.000, -1.700, False), (56, 'ANGL', 15.000, 0.700, False),
            (58, 'ANGL', 15.000, 3.100, False), (59, 'ANGL', 15.000, 4.300, False),
            (61, 'ANGL', 15.000, 6.700, False), (64, 'ANGL', 15.000, 10.300, False),
            (55, 'ANGL', 15.000, -0.500, True), (57, 'ANGL', 15.000, 1.900, True),
            (60, 'ANGL', 15.000, 5.500, True), (62, 'ANGL', 15.000, 7.900, True),
            (63, 'ANGL', 15.000, 9.100, True),
        ]

        self.parking_spots = {}
        for sid, s_type, x, y, is_empty in raw_spots:
            if s_type == 'PARA':
                yaw = 1.571 
            elif s_type == 'ANGL':
                yaw = self.angl_yaw_val # 更新为 -2.618
            else: 
                if y in [-2.5, -3.25, 3.75, 4.5, 7.5]: 
                    yaw = 1.57
                else: 
                    yaw = -1.57
            
            self.parking_spots[sid] = {'type': s_type, 'x': x, 'y': y, 'yaw': yaw, 'is_empty': is_empty}

        # ==========================================
        # 3. 状态机与两阶段目标
        # ==========================================
        self.state = 'IDLE'          
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.target_staging = None   
        self.target_final = None     

        # ==========================================
        # 4. 通信接口
        # ==========================================
        self.odom_sub = self.create_subscription(Odometry, '/odom/bot', self.odom_callback, 10)
        self.nav_goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/parking_spots_viz', 10)
        self.timer = self.create_timer(1.0, self.publish_markers)

        self.input_thread = threading.Thread(target=self.terminal_interactive_loop, daemon=True)
        self.input_thread.start()

    def terminal_interactive_loop(self):
        time.sleep(2.0)
        while rclpy.ok():
            if self.state == 'IDLE':
                empty_spots = [str(k) for k, v in self.parking_spots.items() if v['is_empty']]
                
                print("\n" + "="*60)
                print(f"🟢 当前可用空车位编号: {', '.join(empty_spots)}")
                print("="*60)
                
                try:
                    user_input = input("👉 请输入您想泊入的车位编号 (输入 q 退出): ").strip()
                    if user_input.lower() == 'q':
                        print("👋 退出终端交互。")
                        break
                    
                    if not user_input.isdigit():
                        print("❌ 错误：请输入纯数字编号！")
                        continue
                        
                    spot_id = int(user_input)
                    self.process_user_selection(spot_id)
                except EOFError:
                    break
            else:
                time.sleep(1.0)

    def process_user_selection(self, spot_id):
        if spot_id not in self.parking_spots:
            print(f"❌ 错误：车位 P{spot_id} 不存在，请重新输入！")
            return
            
        target_spot = self.parking_spots[spot_id]
        if not target_spot['is_empty']:
            print(f"❌ 拒绝：车位 P{spot_id} 已经被占用，请选择空闲车位！")
            return

        target_spot['is_empty'] = False
        self.publish_markers()
        s_type = target_spot['type']
        self.get_logger().info(f"🎯 成功锁定 [{s_type}] 空位 P{spot_id}！")

        yaw_final = target_spot['yaw']

        # ---------------- 终点：车位正中心 (加入各类型泊车深度补偿) ----------------
        self.target_final = PoseStamped()
        self.target_final.header.frame_id = 'map'
        
        if s_type == 'PERP':
            self.target_final.pose.position.x = target_spot['x']
            perp_offset = self.get_parameter('perp_final_offset').value
            if yaw_final > 0:
                self.target_final.pose.position.y = target_spot['y'] - perp_offset
            else:
                self.target_final.pose.position.y = target_spot['y'] + perp_offset
                
        elif s_type == 'ANGL':
            self.target_final.pose.position.x = target_spot['x'] + self.get_parameter('angl_final_offset_x').value
            self.target_final.pose.position.y = target_spot['y'] + self.get_parameter('angl_final_offset_y').value
            
        elif s_type == 'PARA':
            # 🌟 侧方车位终点最佳位置补偿 
            self.target_final.pose.position.x = target_spot['x'] + self.get_parameter('para_final_offset_x').value
            self.target_final.pose.position.y = target_spot['y'] + self.get_parameter('para_final_offset_y').value
            
        self.target_final.pose.orientation.z = math.sin(yaw_final / 2.0)
        self.target_final.pose.orientation.w = math.cos(yaw_final / 2.0)

        # ---------------- 动态计算前置点 (根据不同车位类型独立调参) ----------------
        self.target_staging = PoseStamped()
        self.target_staging.header.frame_id = 'map'
        
        if s_type == 'PERP':
            x_off = self.get_parameter('perp_stage_x').value 
            y_off = self.get_parameter('perp_stage_y').value 
            yaw_stage = self.get_parameter('perp_stage_yaw').value 
            
            self.target_staging.pose.position.x = target_spot['x'] + x_off
            
            if yaw_final > 0: 
                self.target_staging.pose.position.y = target_spot['y'] + y_off
            else:
                self.target_staging.pose.position.y = target_spot['y'] - y_off
                
            yaw_staging = yaw_stage

        elif s_type == 'PARA':
            # 🌟 侧方车位前置点计算 
            x_off = self.get_parameter('para_stage_x').value
            y_off = self.get_parameter('para_stage_y').value
            yaw_staging = self.get_parameter('para_stage_yaw').value
            
            self.target_staging.pose.position.x = target_spot['x'] + x_off
            self.target_staging.pose.position.y = target_spot['y'] + y_off

        elif s_type == 'ANGL':
            x_off = self.get_parameter('angl_stage_x').value
            y_off = self.get_parameter('angl_stage_y').value
            yaw_staging = self.get_parameter('angl_stage_yaw').value
            
            self.target_staging.pose.position.x = target_spot['x'] + x_off
            self.target_staging.pose.position.y = target_spot['y'] + y_off

        # 转换姿态
        self.target_staging.pose.orientation.z = math.sin(yaw_staging / 2.0)
        self.target_staging.pose.orientation.w = math.cos(yaw_staging / 2.0)

        self.get_logger().info(f"🚀 [第一阶段] 开始导航至 P{spot_id} 的前置点...")
        self.target_staging.header.stamp = self.get_clock().now().to_msg()
        self.nav_goal_pub.publish(self.target_staging)
        self.state = 'STAGE_1'

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        if self.state == 'STAGE_1' and self.target_staging:
            dist = math.hypot(self.robot_x - self.target_staging.pose.position.x, 
                              self.robot_y - self.target_staging.pose.position.y)
            if dist < 0.4:
                self.get_logger().info("✅ [第一阶段完成] 到达前置点！")
                self.get_logger().info("🔄 [第二阶段] 方向盘反打，开始倒车入库！")
                self.target_final.header.stamp = self.get_clock().now().to_msg()
                self.nav_goal_pub.publish(self.target_final)
                self.state = 'STAGE_2'

        elif self.state == 'STAGE_2' and self.target_final:
            dist = math.hypot(self.robot_x - self.target_final.pose.position.x, 
                              self.robot_y - self.target_final.pose.position.y)
            if dist < 0.010:
                self.get_logger().info("🎉 [泊车完成] 完美入库，拉紧手刹！")
                self.state = 'IDLE'

    def publish_markers(self):
        marker_array = MarkerArray()
        for spot_id, spot in self.parking_spots.items():
            s_type = spot['type']
            m = Marker()
            m.header.frame_id = "map"
            m.ns = "spots"
            m.id = spot_id * 2
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = spot['x']
            m.pose.position.y = spot['y']
            m.pose.position.z = 0.02
            
            q = [0.0, 0.0, math.sin(spot['yaw']/2), math.cos(spot['yaw']/2)]
            m.pose.orientation.x = q[0]; m.pose.orientation.y = q[1]; m.pose.orientation.z = q[2]; m.pose.orientation.w = q[3]
            
            m.scale.x = self.p_l[s_type]
            m.scale.y = self.p_w[s_type]
            m.scale.z = 0.02
            
            if spot['is_empty']:
                m.color.r = 0.0; m.color.g = 1.0; m.color.b = 0.0; m.color.a = 0.35
            else:
                m.color.r = 1.0; m.color.g = 0.0; m.color.b = 0.0; m.color.a = 0.5
                
            t = Marker()
            t.header.frame_id = "map"
            t.ns = "texts"
            t.id = spot_id * 2 + 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = spot['x']
            t.pose.position.y = spot['y']
            t.pose.position.z = 0.5
            t.text = f"P{spot_id}\n({s_type})"
            t.scale.z = 0.3
            t.color.r = 1.0; t.color.g = 1.0; t.color.b = 1.0; t.color.a = 1.0

            marker_array.markers.append(m)
            marker_array.markers.append(t)
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = ParkingManager()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()