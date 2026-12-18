#!/usr/bin/env python3
"""This action talks with the oracle and updates the plan with the new information available."""
import rclpy
from rclpy.node import Node
from plansys2_msgs.msg import ActionExecution, Param, Node as PlanSysNode
from plansys2_msgs.srv import AffectNode
from treasure_hunt_interfaces.srv import GetClue

MARKER_IDS = {
    'a': 1,
    'b': 2,
    'c': 3,
    'd': 4,
}


class ReadClueAction(Node):

    def __init__(self):
        super().__init__('read_clue_action_node')
        self.action_name = 'read_clue'
        self.node_id = self.get_name()

        self.is_executing = False
        self.current_args = []
        self.current_request_id = None

        # 1. Comunicazione con PlanSys2 Executor sul topic /actions_hub
        self.hub_pub = self.create_publisher(ActionExecution, '/actions_hub', 10)
        self.hub_sub = self.create_subscription(
            ActionExecution, '/actions_hub', self.hub_callback, 10
        )

        # 2. Client verso ProblemExpert per aggiungere le nuove scoperte (target, key_at, treasure_at)
        self.add_predicate_client = self.create_client(
            AffectNode, '/problem_expert/add_problem_predicate'
        )

        # 3. Client verso il servizio dell'Oracolo (/get_clue)
        self.oracle_client = self.create_client(GetClue, '/get_clue')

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
            self.get_logger().info(f'Starting read_clue: {self.current_args}')
            self.start_reading(self.current_args)

        elif msg.type == ActionExecution.CANCEL and msg.node_id == self.node_id:
            self.is_executing = False
            self.current_request_id = None
            self.get_logger().info('read_clue cancelled')

    def start_reading(self, args: list[str]):
        loc = args[1]
        if loc not in MARKER_IDS:
            self.finish_action(False, f'Unknown marker ID for location: {loc}')
            return

        if not self.oracle_client.service_is_ready():
            self.finish_action(False, 'Service /get_clue not available')
            return

        req = GetClue.Request()
        req.marker_id = MARKER_IDS[loc]
        future = self.oracle_client.call_async(req)
        future.add_done_callback(self.oracle_response_callback)

    def oracle_response_callback(self, future):
        res = future.result()
        loc = self.current_args[1]
        if not res.valid:
            self.finish_action(False, f'Oracolo: marker non valido in {loc}')
            return

        self.get_logger().info(f'Clue in {loc}: "{res.description}"')

        # 1. Nuovi indizi da esplorare -> (target <loc>)
        for next_loc in res.clue_locations:
            if next_loc:
                self.add_predicate('target', [next_loc.lower()])

        # 2. Posizione della chiave (rivelata oppure proprio qui) -> (key_at <loc>)
        if res.key_here:
            self.add_predicate('key_at', [loc])
        elif res.key_location:
            self.add_predicate('key_at', [res.key_location.lower()])
            self.add_predicate('target', [res.key_location.lower()])

        # 3. Posizione del tesoro (rivelata oppure proprio qui) -> (treasure_at <loc>)
        if res.treasure_here:
            self.add_predicate('treasure_at', [loc])
        elif res.treasure_location:
            self.add_predicate('treasure_at', [res.treasure_location.lower()])
            self.add_predicate('target', [res.treasure_location.lower()])

        # Chiude l'azione: PlanSys2 metterà automaticamente (clue_read <loc>) a true!
        self.finish_action(True, f'Clue read at {loc}')

    def add_predicate(self, predicate_name: str, args: list[str]):
        req = AffectNode.Request()
        req.node = PlanSysNode()
        req.node.node_type = PlanSysNode.PREDICATE
        req.node.name = predicate_name
        for arg in args:
            p = Param()
            p.name = arg
            req.node.parameters.append(p)
        # Chiamata asincrona (non blocca rclpy.spin)
        self.add_predicate_client.call_async(req)
        self.get_logger().info(f'New predicate added: ({predicate_name} {" ".join(args)})')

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
        self.get_logger().info(f'ENDED read_clue ({success}): {status}')


def main(args=None):
    rclpy.init(args=args)
    node = ReadClueAction()
    node.get_logger().info('Waiting /get_clue and /problem_expert/add_problem_predicate...')
    node.oracle_client.wait_for_service()
    node.add_predicate_client.wait_for_service()
    node.get_logger().info('read_clue_action_node ready!')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()