#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from plansys2_msgs.msg import ActionExecution


class ClaimTreasureAction(Node):

    def __init__(self):
        super().__init__('claim_treasure_action_node')
        self.action_name = 'claim_treasure'
        self.node_id = self.get_name()

        self.is_executing = False
        self.current_args = []
        self.current_request_id = None

        self.hub_pub = self.create_publisher(ActionExecution, '/actions_hub', 10)
        self.hub_sub = self.create_subscription(
            ActionExecution, '/actions_hub', self.hub_callback, 10
        )

    def hub_callback(self, msg: ActionExecution):
        if msg.action != self.action_name:
            return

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

        elif msg.type == ActionExecution.CONFIRM and msg.node_id == self.node_id:
            self.is_executing = True
            self.current_request_id = msg.request_id
            self.current_args = list(msg.arguments)  # ['rosbot', loc]
            loc = self.current_args[1]
            self.finish_action(True, f'Treasure claimed at {loc}')

        elif msg.type == ActionExecution.CANCEL and msg.node_id == self.node_id:
            self.is_executing = False
            self.current_request_id = None
            self.get_logger().info('claim_treasure cancelled')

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
        self.get_logger().info(f'ENDED claim_treasure ({success}): {status}')


def main(args=None):
    rclpy.init(args=args)
    node = ClaimTreasureAction()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()