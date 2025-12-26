import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

from cv_bridge import CvBridge
import cv2
import numpy as np
import math

import tf2_ros
import tf2_geometry_msgs

class VisionMarkerNode(Node):
    def __init__(self):
        super().__init__('vision_marker')

        # QoS 설정 (센서 데이터이므로 Best Effort 권장되나 기본값 사용)
        qos_profile = QoSProfile(depth=10)

        # 1. ROS2 통신 초기화
        # [수신] BT로부터 마커 검출 수행 여부 수신
        self.sub_active = self.create_subscription(
            Bool,
            '/detect_now',
            self.active_callback,
            qos_profile
        )
        
        # [수신] 카메라 이미지 수신
        self.sub_image = self.create_subscription(
            Image,
            # '/indy_eye_camera/image_raw',
            '/camera/camera/color/image_raw', # !!!!! 

            self.img_callback,
            qos_profile
        )

        # [발행] 대상 물체 및 목표 위치 Pose 발행
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 변환된 Pose를 발행할 Publisher 추가 (선택 사항)
        self.pub_obj_pose = self.create_publisher(PoseStamped, '/cam_pose_obj', qos_profile)
        self.pub_tgt_pose = self.create_publisher(PoseStamped, '/cam_pose_tgt', qos_profile)
        self.pub_obj_pose_base = self.create_publisher(PoseStamped, '/base_pose_obj', qos_profile)
        self.pub_tgt_pose_base = self.create_publisher(PoseStamped, '/base_pose_tgt', qos_profile)
        self.pub_debug_img = self.create_publisher(Image, '/vision_marker/debug_image', qos_profile)

        # 2. 멤버 변수 및 설정
        self.bridge = CvBridge()
        self.is_active = False  # 초기에는 검출 안 함
        
        # 마커 설정
        self.OBJ_MARKER_ID = 201    # 대상 물체 (Cube)
        self.TGT_MARKER_ID = 7    # 목표 위치 (Goal)
        self.OBJ_MARKER_SIZE = 0.025   # 미터 단위 0.03 -> 0.025
        self.TGT_MARKER_SIZE = 0.150   # 미터 단위 (실제로는 0.150 !!!!)

        # AruCo 사전 설정 (DICT_6X6_250 사용 예시, 실제 환경에 맞게 변경 필요)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
        self.aruco_params = cv2.aruco.DetectorParameters_create()  
        # 3. 카메라 Calibration 정보 (하드코딩)
        # 실제 카메라의 Intrinsic Matrix와 Distortion Coefficients로 교체해야 함
        # 예시: 640x480 해상도 가정
        # self.camera_matrix = np.array([[554.3827, 0.0, 320.5],
        #                                [0.0, 554.3827, 240.5],
        #                                [0.0, 0.0, 1.0]], dtype=np.float32)
        self.camera_matrix = np.array([[607.64648438,   0, 324.72152],
                                       [0,  607.47607422, 242.17912292],
                                       [0, 0, 1]], dtype=np.float32) # !!!!!
        self.dist_coeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)

        self.get_logger().info("VisionMarker Node Initialized. Waiting for activation...")

    def active_callback(self, msg):
        """BT로부터 검출 활성화/비활성화 명령 수신"""
        self.is_active = msg.data
        status = "ACTIVATED" if self.is_active else "DEACTIVATED"
        self.get_logger().info(f"Vision Marker Detection {status}")

    def img_callback(self, msg):
        """카메라 이미지 콜백"""
        # 비활성화 상태면 이미지 처리 스킵 (자원 절약)
        if not self.is_active:
            return

        try:
            # ROS Image -> OpenCV Image 변환
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.detect_marker(cv_image, msg.header)
        except Exception as e:
            self.get_logger().error(f"Image conversion error: {e}")

    def detect_marker(self, img, header):
        """입력된 이미지로부터 비전 마커 검출 및 Pose 발행"""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        
        # 마커 검출
        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray, self.aruco_dict, parameters=self.aruco_params
        )

        cv2.aruco.drawDetectedMarkers(img, corners, ids)

        if ids is not None:
            # 각 검출된 마커에 대해 개별 루프 진행
            for i, marker_id_arr in enumerate(ids):
                marker_id = marker_id_arr[0]
                
                # 마커 ID에 따른 크기 및 Publisher 매칭
                if marker_id == self.OBJ_MARKER_ID:
                    marker_size = self.OBJ_MARKER_SIZE
                    cam_pub = self.pub_obj_pose        # /cam_pose_obj
                    base_pub = self.pub_obj_pose_base  # /base_pose_obj (새로 추가)
                elif marker_id == self.TGT_MARKER_ID:
                    marker_size = self.TGT_MARKER_SIZE
                    cam_pub = self.pub_tgt_pose        # /cam_pose_tgt
                    base_pub = self.pub_tgt_pose_base  # /base_pose_tgt (새로 추가)
                else:
                    continue

                # 2. Pose 추정 (카메라 기준)
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    [corners[i]], marker_size, self.camera_matrix, self.dist_coeffs
                )

                # 3. 카메라 기준 PoseStamped 메시지 생성
                cam_pose_msg = self.create_pose_msg(rvecs[0], tvecs[0], header)
                cam_pose_msg.header.frame_id = 'indy_eye_optical' # 소스 프레임 명시
                cam_pub.publish(cam_pose_msg)

                # 4. 제안한 함수를 통해 'indy_mount_link' 기준 좌표로 변환
                base_pose_msg = self.get_transformed_pose(cam_pose_msg, 'indy_mount_link') # !!!!!
                # base_pose_msg = self.get_transformed_pose(cam_pose_msg, 'world')

                # 5. 변환 성공 시 베이스 기준 Pose 발행
                if base_pose_msg is not None:
                    base_pub.publish(base_pose_msg)
                    self.get_logger().info(f"ID {marker_id} Base Pose Published")

                # 시각화: 3D 축 그리기
                cv2.drawFrameAxes(img, self.camera_matrix, self.dist_coeffs, rvecs[0], tvecs[0], marker_size * 0.5)
        
        else:
            # 마커 미검출 시 로그 (필요 시 주석 해제)
            # self.get_logger().info("No marker detected", once=True)
            pass

        # 3. 시각화된 이미지를 ROS 토픽으로 발행
        debug_img_msg = self.bridge.cv2_to_imgmsg(img, encoding="bgr8")
        debug_img_msg.header = header
        self.pub_debug_img.publish(debug_img_msg)
    
    def get_transformed_pose(self, source_pose_stamped, target_frame='indy_mount_link'):
        """
        특정 좌표계의 Pose를 target_frame 좌표계로 변환
        :param source_pose_stamped: 변환 전 PoseStamped 메시지
        :param target_frame: 변환 목표 좌표계 (기본값: 로봇 베이스)
        :return: 변환된 PoseStamped 또는 실패 시 None
        """
        try:
            # target_frame과 source_frame 사이의 Transform 조회
            # rclpy.time.Time()은 '가장 최근의 변환'을 사용함을 의미
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_pose_stamped.header.frame_id,
                rclpy.time.Time()
            )

            # 2. tf2_geometry_msgs를 사용하여 실제 좌표 변환 수행
            transformed_pose = tf2_geometry_msgs.do_transform_pose(
                source_pose_stamped.pose, 
                transform
            )

            # 3. 변환된 정보를 담은 새로운 PoseStamped 생성
            res_pose_stamped = PoseStamped()
            res_pose_stamped.header.stamp = self.get_clock().now().to_msg()
            res_pose_stamped.header.frame_id = target_frame
            res_pose_stamped.pose = transformed_pose
            
            return res_pose_stamped

        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().error(f"TF 변환 실패 ({source_pose_stamped.header.frame_id} -> {target_frame}): {e}")
            return None

    def create_pose_msg(self, rvec, tvec, header):
        """OpenCV rvec, tvec를 ROS PoseStamped 메시지로 변환"""
        pose_stamped = PoseStamped()
        pose_stamped.header = header  # 이미지의 타임스탬프와 프레임 ID 유지
        
        # Translation
        curr_tvec = np.array(tvec).ravel()
        pose_stamped.pose.position.x = float(curr_tvec[0])
        pose_stamped.pose.position.y = float(curr_tvec[1])
        pose_stamped.pose.position.z = float(curr_tvec[2])

        # Rotation (Rodrigues vector -> Rotation Matrix -> Quaternion)
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        q = self.rotation_matrix_to_quaternion(rotation_matrix)

        pose_stamped.pose.orientation.x = q[0]
        pose_stamped.pose.orientation.y = q[1]
        pose_stamped.pose.orientation.z = q[2]
        pose_stamped.pose.orientation.w = q[3]

        return pose_stamped

    def rotation_matrix_to_quaternion(self, R):
        """3x3 회전 행렬을 쿼터니언 (x, y, z, w)으로 변환"""
        tr = np.trace(R)
        if tr > 0:
            S = math.sqrt(tr + 1.0) * 2
            w = 0.25 * S
            x = (R[2, 1] - R[1, 2]) / S
            y = (R[0, 2] - R[2, 0]) / S
            z = (R[1, 0] - R[0, 1]) / S
        elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
            S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / S
            x = 0.25 * S
            y = (R[0, 1] + R[1, 0]) / S
            z = (R[0, 2] + R[2, 0]) / S
        elif R[1, 1] > R[2, 2]:
            S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / S
            x = (R[0, 1] + R[1, 0]) / S
            y = 0.25 * S
            z = (R[1, 2] + R[2, 1]) / S
        else:
            S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / S
            x = (R[0, 2] + R[2, 0]) / S
            y = (R[1, 2] + R[2, 1]) / S
            z = 0.25 * S
        return np.array([x, y, z, w])

def main(args=None):
    rclpy.init(args=args)
    node = VisionMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()