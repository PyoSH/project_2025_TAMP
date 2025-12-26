import rclpy
import py_trees
import py_trees_ros.trees
import py_trees_ros.action_clients
import time # sleep을 위해 추가
from TaskPlanner_test.behaviors import *
from my_robot_interfaces.action import MoveArm

def create_root(node):
    root = py_trees.composites.Sequence(name="P&P baseline", memory=True)

    perceive_and_pick = py_trees.composites.Sequence(name="Pick sequence", memory=True)
    perceive_and_pick.add_children([
        PreparePreScanGoal1(name="Prep Search Pose"),
        py_trees_ros.action_clients.FromBlackboard(
            name="Move to Search Pose",
            action_type=MoveArm,
            action_name="move_to_pose",
            key="prescan_goal_1"
        ),
        
        ActionVisionEnable(name="Vision ON", node=node, enable=True),
        Perceive_test(name="Perceive Marker", node=node, what2see="/base_pose_obj"),
        ActionVisionEnable(name="Vision OFF", node=node, enable=False),
        
        py_trees_ros.action_clients.FromBlackboard(
            name="Move to Marker",
            action_type=MoveArm,
            action_name="move_to_pose",
            key="target_goal"
        ),

        PreparePreScanGoal2(name="Go to tgt_bird-eye"),
        py_trees_ros.action_clients.FromBlackboard(            
                name="Move TGT bird eye",            
            action_type=MoveArm,            
            action_name="move_to_pose",            
            key="prescan_goal_2"        
        ),
    ])

    perceive_and_place = py_trees.composites.Sequence(name="Place sequence", memory=True)
    perceive_and_place.add_children([
        ActionVisionEnable(name="Vision ON", node=node, enable=True),
        Perceive_test(name="Perceive Marker", node=node, what2see="/base_pose_tgt"),
        ActionVisionEnable(name="Vision OFF", node=node, enable=False),

        py_trees_ros.action_clients.FromBlackboard(
            name="Move to Marker",
            action_type=MoveArm,
            action_name="move_to_pose",
            key="target_goal"
        ),
        

        py_trees_ros.action_clients.FromBlackboard(
            name="Move to Search Pose",
            action_type=MoveArm,
            action_name="move_to_pose",
            key="prescan_goal_1"
        ),
    ])

    root.add_children([
        perceive_and_pick,
        perceive_and_place,
    ])

    return root

def main():
    rclpy.init()
    node = rclpy.create_node('bt_main_node')
    
    root = create_root(node)
    tree = py_trees_ros.trees.BehaviourTree(root, unicode_tree_debug=True)
    # 트리에 노드 연결 및 셋업
    try:
        tree.setup(timeout=15, node=node)
    except Exception as e:
        node.get_logger().error(f"Tree setup failed: {e}")
        return
    
    # --- 수정된 실행 루프 부분 ---
    node.get_logger().info("BT 실행을 시작합니다...")
    
    try:
        # 트리가 SUCCESS나 FAILURE가 될 때까지 반복
        while rclpy.ok():
            # 트리를 한 번 틱(Tick)함
            tree.tick()
            
            # 루트 노드의 상태 확인
            status = tree.root.status
            
            if status == py_trees.common.Status.SUCCESS:
                node.get_logger().info("전체 시퀀스 성공! 프로그램을 종료합니다.")
                break
            elif status == py_trees.common.Status.FAILURE:
                node.get_logger().error("시퀀스 실패... 프로그램을 종료합니다.")
                break
            
            # ROS 콜백 처리 (액션 피드백 등을 수신하기 위함)
            rclpy.spin_once(node, timeout_sec=0.1)
            
            # 과도한 CPU 점유 방지
            time.sleep(0.1)

    except KeyboardInterrupt:
        node.get_logger().info("사용자에 의해 중단되었습니다.")
    finally:
        # 종료 처리
        tree.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()