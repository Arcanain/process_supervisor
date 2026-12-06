import os
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_msgs.msg import Bool
from nav_msgs.msg import Odometry
import json
import signal
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix
import math

from ament_index_python.packages import get_package_share_directory

class DynamicLaunchManager(Node):
    def __init__(self):
        super().__init__('dynamic_launch_manager')
        # まずはうごくものでOK 
        
        ###### PROCESS CONFIGURATION ######
        # command of launch each process
        # p1: スタート地点から市役所裏まで→gnss+dwa(agressive)  
        self._command_1 = "bash -c 'source ~/ros2_ws/install/setup.bash && ros2 launch keep_going_arcanain process_1_gnss_dwa.launch.py'"
        
        # p2: 市役所裏から屋根下入口まで→emcl+purepursuit
        self._command_2 = "bash -c 'source ~/ros2_ws/install/setup.bash && ros2 launch keep_going_arcanain process_2_emcl_pure_pursuit.launch.py'"
        
        # p3: 屋根下入口から終点まで→dwa+gnss
        self._command_3 = "bash -c 'source ~/ros2_ws/install/setup.bash && ros2 launch keep_going_arcanain process_3_gnss_dwa.launch.py'"

        # p4: 切り替え点から GNSS + Pure Pursuit で走行する。
        self._command_4 = "bash -c 'source ~/ros2_ws/install/setup.bash && ros2 launch keep_going_arcanain process_4_gnss_purepursuit.launch.py'"

        # process 1 (gnss dwa) の終了
        self.ps_1_topic = "/gnss_emcl_1" 
        #↑ スタートから屋根下入口に到達した時にture，decision_contrllerが発行する
        self.ps_1_topic_type = Bool
        
        # EMCLの終了
        self.ps_2_topic = "/emcl_gnss_1" 
        # 屋根下区間の終端に来た時にture，emclのときのpurepursuitが発行する→まじ？
        # emclからgnssに切り替える
        self.ps_2_topic_type = Bool

        # EMCL→GNSS 切り替え条件: RTK Fix(status==2) かつ 指定ポイントから半径内
        self.emcl_to_gnss_point =  (13.11411180826601,74.58847356259326) # 型：`gnss_preprocessing` を通した後の /gnss_pose
        self.emcl_to_gnss_radius = 2.0              # [m]
        self.gnss_msg_timeout = 1.0                  # [s] これより古いデータは使わない
        self.last_fix_status = None
        self.last_fix_time = None
        self.last_gnss_xy = None
        self.last_gnss_time = None

        # GNSS DWA→Pure Pursuit 切り替え条件: RTK Fix(status==2) かつ指定ポイントから半径内，往路
        self.p3_to_p4_point = (246.254, 170.163)  # /gnss_pose の (x, y) [m]
        self.p3_to_p4_radius = 2.0  # [m]
        self.p3_fix_status = None
        self.p3_fix_time = None
        self.p3_gnss_xy = None
        self.p3_gnss_time = None

        # subprocesses
        self.process_1 = None # start to the front of the roof: GPS
        self.process_2 = None # unter the roof: Lider, EMCL
        self.process_3 = None # roof to end: GPS
        self.process_4 = None # GNSS + Pure Pursuit

        ## Subscriber 
        # For process 1
        self.p1_subscriber = self.create_subscription(
            self.ps_1_topic_type,
            self.ps_1_topic, # topic name
            self.ps_1_callback,
            10
            )
        
        # For process 2 
        self.p2_subscriber = self.create_subscription(
            self.ps_2_topic_type,
            self.ps_2_topic,
            self.ps_2_callback,
            10
            )
        
        # For process 2 -> 3 (RTK Fix かつ 指定ポイント近傍)
        self.fix_subscriber = self.create_subscription(
            NavSatFix,
            '/ublox_gps_node/fix',
            self.fix_callback,
            10
        )
        self.gnss_pose_subscriber = self.create_subscription(
            PoseStamped,
            '/gnss_pose',
            self.gnss_pose_callback,
            10
        )

        # For process 3 -> 4 (RTK Fix かつ 指定ポイント近傍)
        self.p3_fix_subscriber = self.create_subscription(
            NavSatFix,
            '/ublox_gps_node/fix',
            self.p3_fix_callback,
            10
        )
        self.p3_gnss_pose_subscriber = self.create_subscription(
            PoseStamped,
            '/gnss_pose',
            self.p3_gnss_pose_callback,
            10
        )


        # 最初のプロセスを起動
        self.get_logger().info("Starting launch file...")
        self.start_process_1()
        

        self.process_1_to_2_flag = False # process 1が終了し，processs2が起動したことを表すフラグ
        self.process_2_to_3_flag = False # process 2が終了し，processs3が起動したことを表すフラグ
        self.process_3_to_4_flag = False # process 3が終了し，process 4が起動したことを表すフラグ

    ## 以上コンストラクタ

    # Process 1
    def start_process_1(self)->bool:
        """指定されたlaunchファイルを起動"""
        
        self.get_logger().info(f"Executing command: {self._command_1}")
        # サブプロセスを開始（bash環境を指定）
        self.process_1 = subprocess.Popen(self._command_1, shell=True, executable='/bin/bash')
        self.get_logger().info("Launch file started.")

        if not self.process_1:
            return False
        return True 

    def stop_process_1(self)->bool:
        '''terminate subprocess process 1'''
        if self.process_1:
            self.get_logger().info("Sending SIGINT (Ctrl+C) to the subprocess...")
            try:
                # SIGINT を送信
                os.kill(self.process_1.pid, signal.SIGINT)
                self.process_1.wait()  # プロセスが終了するまで待つ
                self.get_logger().info("Launch file stopped.")
                result = True
            except Exception as e:
                self.get_logger().error(f"Failed to stop subprocess: {e}")
                result = False
            finally:
                self.process_1 = None
                return result


    # Process 2
    def start_process_2(self)->bool:
        """指定されたlaunchファイルを起動"""

        self.get_logger().info(f"Executing command: {self._command_2}")
        # サブプロセスを開始（bash環境を指定）
        self.process_2 = subprocess.Popen(self._command_2, shell=True, executable='/bin/bash')
        self.get_logger().info("Launch file started.")
        if not self.process_2:
            return False
        return True 

    def stop_process_2(self)->bool:
        '''terminate subprocess: process 2'''
        if self.process_2:
            self.get_logger().info("Sending SIGINT (Ctrl+C) to the subprocess...")
            try:
                # SIGINT を送信
                os.kill(self.process_2.pid, signal.SIGINT)
                self.process_2.wait()  # プロセスが終了するまで待つ
                self.get_logger().info("Launch file stopped.")
                result = True
            except Exception as e:
                self.get_logger().error(f"Failed to stop subprocess: {e}")
                result = False
            finally:
                self.process_2 = None
                return result


    # Process 3
    def start_process_3(self)->bool:
        """指定されたlaunchファイルを起動"""

        self.get_logger().info(f"Executing command: {self._command_3}")
        # サブプロセスを開始（bash環境を指定）
        self.process_3 = subprocess.Popen(self._command_3, shell=True, executable='/bin/bash')
        self.get_logger().info("Launch file started.")
        
        if not self.process_3:
            return False
        return True
    
    def stop_process_3(self)->bool:
        '''terminate subprocess: process 2'''
        if self.process_3:
            self.get_logger().info("Sending SIGINT (Ctrl+C) to the subprocess...")
            try:
                # SIGINT を送信
                os.kill(self.process_3.pid, signal.SIGINT)
                self.process_3.wait()  # プロセスが終了するまで待つ
                self.get_logger().info("Launch file stopped.")
                result = True
            except Exception as e:
                self.get_logger().error(f"Failed to stop subprocess: {e}")
                result = False
            finally:
                self.process_3 = None
                return result
            
    
    
    # Process 4
    def start_process_4(self)->bool:
        """指定されたlaunchファイルを起動"""

        self.get_logger().info(f"Executing command: {self._command_4}")
        # サブプロセスを開始（bash環境を指定）
        self.process_4 = subprocess.Popen(self._command_4, shell=True, executable='/bin/bash')
        self.get_logger().info("Launch file started.")

        if not self.process_4:
            return False
        return True

    ###################
    #### Callbacks ####
    ###################
    def ps_1_callback(self,msg:Bool):

        if self.process_1_to_2_flag:
            return
        if  msg.data and (self.process_1 is not None):
            self.get_logger().info(f"Flag received on {self.ps_1_topic}. Switching to next process...")
            stop_result = self.stop_process_1()
            if stop_result:  # stop_process_1 Sucess
                 result = self.start_process_2()
                 if result == True:
                    self.get_logger().info("Process switched from 1 to 2 successfully.")
                    self.process_1_to_2_flag = True
                    #tell_publisher = self.create_publisher(Bool,'/process_1_to_2_done',10)
                    #msg = Bool()
                    #msg.data = True
                    #tell_publisher.publish(msg)


    def ps_2_callback(self,msg:Bool):
        # 無効化: process 2 -> 3 は check_emcl_to_gnss() (RTK Fix かつ 指定ポイント近傍) で判定する
        return

    def fix_callback(self, msg: NavSatFix):
        self.last_fix_status = msg.status.status
        self.last_fix_time = self.get_clock().now()
        self.check_emcl_to_gnss()

    def gnss_pose_callback(self, msg: PoseStamped):
        self.last_gnss_xy = (msg.pose.position.x, msg.pose.position.y)
        self.last_gnss_time = self.get_clock().now()
        self.check_emcl_to_gnss()

    def check_emcl_to_gnss(self):
        '''RTK Fix かつ 指定ポイントから半径内なら process 2 -> 3 に切り替える'''
        if self.process_2_to_3_flag or self.process_2 is None:
            return
        if self.last_fix_time is None or self.last_gnss_time is None:
            return
        now = self.get_clock().now()
        if (now - self.last_fix_time).nanoseconds * 1e-9 > self.gnss_msg_timeout:
            return
        if (now - self.last_gnss_time).nanoseconds * 1e-9 > self.gnss_msg_timeout:
            return
        if self.last_fix_status != 2:
            return
        px, py = self.emcl_to_gnss_point
        dist = math.hypot(self.last_gnss_xy[0] - px, self.last_gnss_xy[1] - py)
        if dist > self.emcl_to_gnss_radius:
            return

        self.get_logger().info(
            f"RTK fix (status={self.last_fix_status}) and {dist:.2f} m from {self.emcl_to_gnss_point}. "
            "Switching from process 2 to 3...")
        stop_result = self.stop_process_2()
        if stop_result:
            result = self.start_process_3()
            if result == True:
                self.get_logger().info("Process switched from 2 to 3 successfully.")
                self.process_2_to_3_flag = True

    def p3_fix_callback(self, msg: NavSatFix):
        if self.process_3 is None:
            return
        self.p3_fix_status = msg.status.status
        self.p3_fix_time = self.get_clock().now()
        self.check_process_3_to_4()

    def p3_gnss_pose_callback(self, msg: PoseStamped):
        if self.process_3 is None:
            return
        self.p3_gnss_xy = (msg.pose.position.x, msg.pose.position.y)
        self.p3_gnss_time = self.get_clock().now()
        self.check_process_3_to_4()

    def check_process_3_to_4(self):
        '''RTK Fix かつ 指定ポイントから半径内なら process 3 -> 4 に切り替える'''
        if self.process_3_to_4_flag or self.process_3 is None:
            return
        if self.process_3.poll() is not None:
            return
        if self.p3_fix_time is None or self.p3_gnss_time is None:
            return
        now = self.get_clock().now()
        if (now - self.p3_fix_time).nanoseconds * 1e-9 > self.gnss_msg_timeout:
            return
        if (now - self.p3_gnss_time).nanoseconds * 1e-9 > self.gnss_msg_timeout:
            return
        if self.p3_fix_status != 2:
            return

        px, py = self.p3_to_p4_point
        dist = math.hypot(self.p3_gnss_xy[0] - px, self.p3_gnss_xy[1] - py)
        if not math.isfinite(dist) or dist > self.p3_to_p4_radius:
            return

        self.get_logger().info(
            f"RTK fix (status={self.p3_fix_status}) and {dist:.2f} m from {self.p3_to_p4_point}. "
            "Switching from process 3 to 4...")
        stop_result = self.stop_process_3()
        if stop_result:
            result = self.start_process_4()
            if result == True:
                self.get_logger().info("Process switched from 3 to 4 successfully.")
                self.process_3_to_4_flag = True


def main(args=None):
    rclpy.init(args=args)
    node = DynamicLaunchManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down DynamicLaunchManager.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
