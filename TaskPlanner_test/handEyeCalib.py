#!/usr/bin/env python3

# import rclpy
# from rclpy.node import Node
# from rclpy.duration import Duration
# from sensor_msgs.msg import Image
# from cv_bridge import CvBridge
# import tf2_ros
# import cv2
# import numpy as np
# from dt_apriltags import Detector
# import apriltag
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import tf2_ros
import cv2
import numpy as np
from dt_apriltags import Detector
from scipy.spatial.transform import Rotation as R
import threading
import sys

'''
class HandEyeCalibrator(Node):
    def __init__(self):
        super().__init__('hand_eye_calibrator')
        
        # 1. 설정 및 하드코딩된 파라미터
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('base_frame', 'link0')
        self.declare_parameter('ee_frame', 'link6') # Indy7 끝단 프레임명
        
        # 카메라 내적 파라미터 (RealSense D435 예시 - 사용자 환경에 맞게 수정 필요)
        self.camera_matrix = np.array([[607.64648438,   0, 324.72152],
                                       [0,  615.10, 242.17912292],
                                       [0, 0, 1]], dtype=np.float64)
        self.dist_coeffs = np.zeros((5, 1)) # [k1, k2, p1, p2, k3]
        
        # AprilTag 설정 (36h11, ID 0, 100mm)
        self.tag_size = 0.1  # 100mm -> 0.1m
        # self.at_detector = Detector(families='tag36h11', nthreads=1, quad_decimate=1.0, quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25, debug=0)
        options = apriltag.DetectorOptions(families="tag36h11")
        self.detector = apriltag.Detector(options)

        s = self.tag_size / 2.0
        self.tag_3d_points = np.array([
            [-s,  s, 0], # 좌상단
            [ s,  s, 0], # 우상단
            [ s, -s, 0], # 우하단
            [-s, -s, 0]  # 좌하단
        ], dtype=np.float32)

        # 2. ROS 객체 초기화
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.subscription = self.create_subscription(Image, self.get_parameter('image_topic').value, self.image_callback, 10)
        
        # 데이터 저장소
        self.R_gripper2base = []
        self.t_gripper2base = []
        self.R_target2cam = []
        self.t_target2cam = []
        
        self.get_logger().info("Hand-Eye Calibration Node Started. Press 's' to capture, 'c' to calculate.")

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        # AprilTag 검출
        self.current_tags = self.detector.detect(gray)
        
        for tag in self.current_tags:
            if tag.tag_id == 0:
                # 1. 시각화 (테두리 그리기)
                for i in range(4):
                    pt1 = tuple(tag.corners[i].astype(int))
                    pt2 = tuple(tag.corners[(i+1)%4].astype(int))
                    cv2.line(cv_image, pt1, pt2, (0, 255, 0), 2)
                
                # 2. Pose Estimation (solvePnP)
                success, rvec, tvec = cv2.solvePnP(self.tag_3d_points, tag.corners.astype(np.float32), 
                                                   self.camera_matrix, self.dist_coeffs)
                
                if success:
                    # 좌표계 축 그리기 (검증용)
                    cv2.drawFrameAxes(cv_image, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.05)

        cv2.putText(cv_image, f"Samples: {len(self.R_gripper2base)}", (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
        cv2.imshow("Calibration View", cv_image)
        
        key = cv2.waitKey(1)
        if key == ord('s'):
            self.capture_pose()
        elif key == ord('c'):
            self.compute_calibration()

    def capture_pose(self, tags):
        try:
            # 1. 로봇 끝단 포즈 (Base -> EE) 획득
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(self.get_parameter('base_frame').value, self.get_parameter('ee_frame').value, now, timeout=Duration(seconds=1.0))
            
            # TF를 회전행렬과 평행이동 벡터로 변환
            q = [trans.transform.rotation.x, trans.transform.rotation.y, trans.transform.rotation.z, trans.transform.rotation.w]
            r_mat = cv2.Rodrigues(self.quat_to_rot_vec(q))[0]
            t_vec = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z])

            # 2. 카메라 내 AprilTag 포즈 (Cam -> Tag) 획득
            target_tag = next((t for t in tags if t.tag_id == 0), None)
            if target_tag:
                self.R_gripper2base.append(r_mat)
                self.t_gripper2base.append(t_vec)
                self.R_target2cam.append(target_tag.pose_R)
                self.t_target2cam.append(target_tag.pose_t)
                self.get_logger().info(f"Sample {len(self.R_gripper2base)} captured!")
            else:
                self.get_logger().warn("Tag not detected. Move camera.")
        except Exception as e:
            self.get_logger().error(f"Could not capture pose: {str(e)}")

    def quat_to_rot_vec(self, q):
        # Quaternion to Rotation Vector
        import scipy.spatial.transform as st
        return st.Rotation.from_quat(q).as_rotvec()

    def compute_calibration(self):
        if len(self.R_gripper2base) < 3:
            self.get_logger().error("Need at least 3 samples to calibrate.")
            return

        # OpenCV calibrateHandEye 실행
        # Eye-in-Hand 방식이므로 R_gripper2base, t_gripper2base 사용
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            self.R_gripper2base, self.t_gripper2base,
            self.R_target2cam, self.t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )

        self.get_logger().info("\n--- Calibration Result (EE to Camera) ---")
        self.get_logger().info(f"Rotation Matrix:\n{R_cam2gripper}")
        self.get_logger().info(f"Translation Vector (m): {t_cam2gripper.flatten()}")
        
        # Homogeneous Matrix 생성
        T = np.eye(4)
        T[:3, :3] = R_cam2gripper
        T[:3, 3] = t_cam2gripper.flatten()
        self.get_logger().info(f"Full Transformation Matrix:\n{T}")
'''

class HandEyeCalibrator(Node):
    def __init__(self):
        super().__init__('hand_eye_calibrator')
        
        # 1. 설정 및 하드코딩된 파라미터
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('base_frame', 'link0')
        self.declare_parameter('ee_frame', 'link6')
        
        self.cam_params = [607.64648438, 607.47607422, 324.72152, 242.17912292] # [fx, fy, cx, cy]
        # 카메라 내적 파라미터 (RealSense D435 예시 - 사용자 환경에 맞게 수정 필요)
        self.camera_matrix = np.array([[607.64648438,   0, 324.72152],
                                       [0,  607.47607422, 242.17912292],
                                       [0, 0, 1]], dtype=np.float64)
        # self.dist_coeffs = np.zeros((5, 1)) # [k1, k2, p1, p2, k3]

        # AprilTag 설정 (36h11, 100mm)
        self.tag_size = 0.1 
        self.at_detector = Detector(families='tag36h11', nthreads=1, quad_decimate=1.0, 
                                    quad_sigma=0.0, refine_edges=1, decode_sharpening=0.25, debug=0)

        # 2. ROS 객체 초기화
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 토픽 구독 및 발행
        self.subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.image_callback, 10)
        self.image_pub = self.create_publisher(Image, '/calibration/debug_image', 10)
        
        # 데이터 리스트
        self.R_gripper2base, self.t_gripper2base = [], []
        self.R_target2cam, self.t_target2cam = [], []
        self.last_tag_pose = None
        
        # 입력 대기 쓰레드
        self.input_thread = threading.Thread(target=self.terminal_input_loop, daemon=True)
        self.input_thread.start()

        self.get_logger().info("\n" + "="*50 + 
                               "\n[dt_apriltags] Calibrator Ready." +
                               "\n1. Watch /calibration/debug_image in rqt_image_view" +
                               "\n2. Type 's' + Enter to Capture pose" +
                               "\n3. Type 'c' + Enter to Compute result" +
                               "\n" + "="*50)

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        
        # AprilTag 검출 및 포즈 추정
        tags = self.at_detector.detect(gray, estimate_tag_pose=True, 
                                       camera_params=self.cam_params, tag_size=self.tag_size)
        
        self.last_tag_pose = None
        for tag in tags:
            if tag.tag_id == 0:
                self.last_tag_pose = (tag.pose_R, tag.pose_t)
                
                # 시각화: 테두리 그리기
                for i in range(4):
                    cv2.line(cv_image, tuple(tag.corners[i].astype(int)), 
                             tuple(tag.corners[(i+1)%4].astype(int)), (0, 255, 0), 2)
                
                # 시각화: 좌표축 그리기 (검증용)
                # dt_apriltags의 pose_t는 중심점이므로 축을 그려 방향 확인
                rvec, _ = cv2.Rodrigues(tag.pose_R)
                cv2.drawFrameAxes(cv_image, self.camera_matrix, np.zeros(5), rvec, tag.pose_t, 0.05)

        # 상태 정보 오버레이
        cv2.putText(cv_image, f"Samples: {len(self.R_gripper2base)}", (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        
        # 결과 이미지 발행
        self.image_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))

    def terminal_input_loop(self):
        while rclpy.ok():
            line = sys.stdin.readline().strip().lower()
            if line == 's':
                self.capture_pose()
            elif line == 'c':
                self.compute_calibration()

    def capture_pose(self):
        if self.last_tag_pose is None:
            print("[Warn] Tag 0 not detected. Cannot capture.")
            return

        try:
            # 1. 로봇 TF 획득 (Base -> End-Effector)
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.get_parameter('base_frame').value, 
                self.get_parameter('ee_frame').value, 
                now, timeout=Duration(seconds=0.5))
            
            q = [trans.transform.rotation.x, trans.transform.rotation.y, 
                 trans.transform.rotation.z, trans.transform.rotation.w]
            r_mat_ee = R.from_quat(q).as_matrix()
            t_vec_ee = np.array([trans.transform.translation.x, trans.transform.translation.y, trans.transform.translation.z])

            # 2. 데이터 저장
            self.R_gripper2base.append(r_mat_ee)
            self.t_gripper2base.append(t_vec_ee)
            self.R_target2cam.append(self.last_tag_pose[0])
            self.t_target2cam.append(self.last_tag_pose[1])
            
            print(f"[Success] Sample {len(self.R_gripper2base)} saved.")
        except Exception as e:
            print(f"[Error] TF failed: {str(e)}")

    def compute_calibration(self):
        if len(self.R_gripper2base) < 3:
            print(f"[Error] Need at least 3 samples. Current: {len(self.R_gripper2base)}")
            return

        # OpenCV Hand-Eye Calibration (Eye-in-Hand)
        R_cam2ee, t_cam2ee = cv2.calibrateHandEye(
            self.R_gripper2base, self.t_gripper2base,
            self.R_target2cam, self.t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )

        T = np.eye(4)
        T[:3, :3] = R_cam2ee
        T[:3, 3] = t_cam2ee.flatten()
        
        print("\n" + "="*50)
        print("FINAL CALIBRATION RESULT: EE to Camera")
        print("-" * 50)
        print(f"Homogeneous Matrix:\n{T}")
        print("-" * 50)
        print(f"Translation (x,y,z in m): {t_cam2ee.flatten()}")
        quat = R.from_matrix(R_cam2ee).as_quat()
        print(f"Rotation (Quat x,y,z,w): {quat}")
        print("="*50)
def main():
    rclpy.init()
    node = HandEyeCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()