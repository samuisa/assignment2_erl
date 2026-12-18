#!/usr/bin/env python3
import os
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from plansys2_msgs.msg import ActionExecution
from nav2_msgs.action import NavigateToPose


class MoveToAction(Node):

    def __init__(self):
        super().__init__('move_to_action_node')
        self.action_name = 'move_to'
        self.node_id = self.get_name()
        self.is_executing = False
        self.current_args = []
        self.current_request_id = None
        self.nav_goal_handle = None

        # 1. Carica le coordinate dal file locations.yaml
        default_yaml = os.path.join(
            get_package_share_directory('treasure_hunt'),
            'config',
            'locations.yaml'
        )
        self.declare_parameter('locations_file', default_yaml)
        yaml_path = self.get_parameter('locations_file').value

        with open(yaml_path, 'r') as f:
            self.locations = yaml.safe_load(f)

        self.get_logger().info(f'Location loaded: {list(self.locations.keys())}')

        # 2. Comunicazione con PlanSys2 Executor sul topic /actions_hub
        self.hub_pub = self.create_publisher(ActionExecution, '/actions_hub', 10)
        self.hub_sub = self.create_subscription(ActionExecution, '/actions_hub', self.hub_callback, 10)

        # 3. Action Client verso Nav2 (/navigate_to_pose)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def hub_callback(self, msg: ActionExecution):
        # Ignora messaggi destinati ad altre azioni
        if msg.action != self.action_name:
            return

        # PlanSys2 richiede un'action da eseguire in base al piano
        if msg.type == ActionExecution.REQUEST and not self.is_executing:
            resp = ActionExecution()
            resp.type = ActionExecution.RESPONSE
            resp.request_id = msg.request_id
            resp.node_id = self.node_id
            resp.action = self.action_name
            resp.arguments = list(msg.arguments)
            resp.success = True
            resp.status = 'ready'
            self.hub_pub.publish(resp)

        # Conferma che ha ricevuto la risposta del nodo azione e si può iniziare
        elif msg.type == ActionExecution.CONFIRM and msg.node_id == self.node_id:
            self.is_executing = True
            self.current_request_id = msg.request_id
            self.current_args = list(msg.arguments)  # ['rosbot', from_loc, to_loc]
            self.get_logger().info(f'Starting move_to: {self.current_args}')
            self.start_navigation(self.current_args)

        elif msg.type == ActionExecution.CANCEL and msg.node_id == self.node_id:
            self.is_executing = False
            self.cancel_navigation()

    def start_navigation(self, args: list[str]):
        target_loc = args[2]
        if target_loc not in self.locations:
            self.finish_action(False, f'Unknown location: {target_loc}')
            return
        if not self.nav_client.server_is_ready():
            self.finish_action(False, 'Action server /navigate_to_pose not available')
            return

        x = float(self.locations[target_loc]['x'])
        y = float(self.locations[target_loc]['y'])
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0

        send_future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self.nav_feedback_callback
        )
        send_future.add_done_callback(self.nav_goal_response_callback)

    def nav_goal_response_callback(self, future):
        self.nav_goal_handle = future.result()
        if not self.nav_goal_handle.accepted:
            self.finish_action(False, 'Goal rifiutato da Nav2')
            return

        result_future = self.nav_goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)

    def nav_feedback_callback(self, feedback_msg):
        # Pubblica un avanzamento intermedio verso PlanSys2 mentre il robot cammina
        self.send_feedback(0.5, 'Navigating...')

    def nav_result_callback(self, future):
        status = future.result().status
        # status == 4 corrisponde a GoalStatus.STATUS_SUCCEEDED
        if status == 4:
            self.finish_action(True, 'Arrived at destination')
        else:
            self.finish_action(False, f'Navigazione fallita con status {status}')

    def cancel_navigation(self):
        if hasattr(self, 'nav_goal_handle') and self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()

    def send_feedback(self, completion: float, status: str = ''):
        fb = ActionExecution()
        fb.type = ActionExecution.FEEDBACK
        fb.request_id = self.current_request_id
        fb.node_id = self.node_id
        fb.action = self.action_name
        fb.arguments = self.current_args
        fb.completion = completion
        fb.status = status
        self.hub_pub.publish(fb)

    def finish_action(self, success: bool, status: str = ''):
        fin = ActionExecution()
        fin.type = ActionExecution.FINISH
        fin.request_id = self.current_request_id
        fin.node_id = self.node_id
        fin.action = self.action_name
        fin.arguments = self.current_args
        fin.success = success
        fin.completion = 1.0 if success else 0.0
        fin.status = status
        self.hub_pub.publish(fin)

        self.is_executing = False
        self.current_request_id = None
        self.get_logger().info(f'Terminata move_to ({success}): {status}')


def main(args=None):
    rclpy.init(args=args)
    node = MoveToAction()
    node.get_logger().info('Waiting Nav2 (/navigate_to_pose)...')
    node.nav_client.wait_for_server()
    node.get_logger().info('Nav2 ready!')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()