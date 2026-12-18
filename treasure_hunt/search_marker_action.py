#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from plansys2_msgs.msg import ActionExecution
from aruco_opencv_msgs.msg import ArucoDetection

MARKER_IDS = {
    'a': 1,
    'b': 2,
    'c': 3,
    'd': 4,
}


class SearchMarkerAction(Node):

    def __init__(self):
        super().__init__('search_marker_action_node')
        self.action_name = 'search_marker'
        self.node_id = self.get_name()
        self.is_executing = False
        self.current_args = []
        self.current_request_id = None
        self.target_marker_id = None
        self.search_timer = None
        self.elapsed_time = 0.0
        self.max_search_time = 25.0  # timeout di sicurezza (secondi)

        # 1. Comunicazione con PlanSys2 Executor sul topic /actions_hub
        self.hub_pub = self.create_publisher(ActionExecution, '/actions_hub', 10)
        self.hub_sub = self.create_subscription(ActionExecution, '/actions_hub', self.hub_callback, 10)

        # 2. Publisher verso /cmd_vel e Subscriber verso /aruco_detections
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.aruco_sub = self.create_subscription(
            ArucoDetection, '/aruco_detections', self.aruco_callback, 10
        )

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
            resp.completion = 0.0
            resp.status = 'ready'
            self.hub_pub.publish(resp)

        # Conferma che ha ricevuto la risposta del nodo azione e si può iniziare
        elif msg.type == ActionExecution.CONFIRM and msg.node_id == self.node_id:
            self.is_executing = True
            self.current_request_id = msg.request_id
            self.current_args = list(msg.arguments)  # ['rosbot', loc]
            self.get_logger().info(f'Starting research marker: {self.current_args}')
            self.start_search(self.current_args)

        elif msg.type == ActionExecution.CANCEL and msg.node_id == self.node_id:
            self.stop_robot()
            self.is_executing = False
            self.current_request_id = None
            self.get_logger().info('search_marker cancelled')

    def start_search(self, args: list[str]):
        loc = args[1]
        if loc not in MARKER_IDS:
            self.finish_action(False, f'Unknown marker for location: {loc}')
            return

        self.target_marker_id = MARKER_IDS[loc]
        self.elapsed_time = 0.0
        # timer che pubblica ogni 0.1s su /cmd_vel
        self.search_timer = self.create_timer(0.1, self.search_timer_callback)

    def search_timer_callback(self):
        if not self.is_executing:
            return

        self.elapsed_time += 0.1
        if self.elapsed_time > self.max_search_time:
            self.stop_robot()
            self.finish_action(
                False, f'Timeout: marker {self.target_marker_id} not found'
            )
            return

        cmd = Twist()
        cmd.angular.z = 0.3
        self.cmd_vel_pub.publish(cmd)

        # feedback
        progress = min(self.elapsed_time / self.max_search_time, 0.95)
        self.send_feedback(progress, f'Searching marker {self.target_marker_id}...')

    def aruco_callback(self, msg: ArucoDetection):
        if not self.is_executing or self.target_marker_id is None:
            return

        for marker in msg.markers:
            if marker.marker_id == self.target_marker_id:
                self.get_logger().info(f'Marker ID {marker.marker_id} detected!')
                self.stop_robot()
                self.finish_action(True, f'Marker {marker.marker_id} in view')
                return

    def stop_robot(self):
        if self.search_timer is not None:
            self.search_timer.cancel()
            self.search_timer = None

        cmd = Twist()  # tutto a 0.0
        self.cmd_vel_pub.publish(cmd)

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
        self.target_marker_id = None
        self.get_logger().info(f'Terminata search_marker ({success}): {status}')


def main(args=None):
    rclpy.init(args=args)
    node = SearchMarkerAction()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()