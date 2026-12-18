#!/usr/bin/env python3
import rclpy
import threading
from rclpy.node import Node
from rclpy.action import ActionClient
import time

from plansys2_msgs.srv import (
    AffectParam,
    AffectNode,
    GetStates,
    AddProblemGoal,
    GetDomain,
    GetProblem,
    GetPlan,
)

from plansys2_msgs.msg import Param, Node as PlanSysNode, Tree

from plansys2_msgs.action import ExecutePlan


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')

        # Client verso ProblemExpert
        self.add_instance_client = self.create_client(
            AffectParam, '/problem_expert/add_problem_instance')
        self.add_predicate_client = self.create_client(
            AffectNode, '/problem_expert/add_problem_predicate')
        self.get_predicates_client = self.create_client(
            GetStates, '/problem_expert/get_problem_predicates')
        self.add_goal_client = self.create_client(
            AddProblemGoal, '/problem_expert/add_problem_goal')
        self.get_problem_client = self.create_client(
            GetProblem, '/problem_expert/get_problem')

        # Client verso DomainExpert e Planner
        self.get_domain_client = self.create_client(
            GetDomain, '/domain_expert/get_domain')
        self.get_plan_client = self.create_client(
            GetPlan, '/planner/get_plan')

        # Action Client verso Executor
        self.execute_plan_client = ActionClient(
            self, ExecutePlan, '/execute_plan')


    def wait_for_services(self):
        clients = [
            self.add_instance_client,
            self.add_predicate_client,
            self.get_predicates_client,
            self.add_goal_client,
            self.get_problem_client,
            self.get_domain_client,
            self.get_plan_client,
        ]
        for client in clients:
            while not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(f'waiting for the service {client.service_name}...')

        while not self.execute_plan_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('waiting for the action server /execute_plan...')


    def call_service(self, client, request):
        future = client.call_async(request)
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        event.wait()
        return future.result()

    def add_instance(self, name: str, instance_type: str):
        req = AffectParam.Request()
        req.param = Param()
        req.param.name = name
        req.param.type = instance_type
        res = self.call_service(self.add_instance_client, req)
        if not res.success:
            self.get_logger().error(f"Error: Instance not added {name}")
        else:
            self.get_logger().info(f"Instance added: {name} {instance_type}")
        

    def add_predicate(self, predicate_name: str, args: list[str]):
        req = AffectNode.Request()
        req.node = PlanSysNode()
        req.node.node_type = PlanSysNode.PREDICATE
        req.node.name = predicate_name
        for arg in args:
            p = Param()
            p.name = arg
            req.node.parameters.append(p)
        res = self.call_service(self.add_predicate_client, req)
        if not res.success:
            self.get_logger().error(f"Error: Predicate not added {predicate_name}")
        else:
            self.get_logger().info(f"Predicate added: {predicate_name}")

    def set_goal(self, predicates: list[tuple[str, list[str]]]):
        req = AddProblemGoal.Request()
        req.tree = Tree() 
        
        #Nodo 0: AND
        root = PlanSysNode()
        root.node_type = PlanSysNode.AND
        root.children = list(range(1,len(predicates)+1))
        req.tree.nodes.append(root)
        
        #Nodi 1...N: predicati del goal
        for pred_name, args in predicates:
            node = PlanSysNode()
            node.node_type = PlanSysNode.PREDICATE
            node.name = pred_name
            for arg in args:
                p = Param()
                p.name = arg
                node.parameters.append(p)
            req.tree.nodes.append(node)

        res = self.call_service(self.add_goal_client, req)
        if not res.success:
            self.get_logger().error(f"Error: GOAL not added ")
        else:
            self.get_logger().info(f"GOAL added: {predicates}")

        
        
    def get_unread_targets(self) -> set[str]:

        req = GetStates.Request()
        res = self.call_service(self.get_predicates_client,req)

        targets = set()
        read = set()

        for pred in res.states:
            if pred.name == 'target' and len(pred.parameters) == 1:
                targets.add(pred.parameters[0].name)
            elif pred.name == 'clue_read' and len(pred.parameters) == 1:
                read.add(pred.parameters[0].name)
        unread = targets - read
        self.get_logger().info(f"Targets: {targets}, read: {read} -> to be read: {unread}")
        return unread



    def try_plan_and_execute(self, goal_predicates: list[tuple[str, list[str]]]) -> bool:
        
        # 1. Imposta il nuovo goal nel ProblemExpert
        self.set_goal(goal_predicates)

        # 2. Legge domain e problem aggiornati
        domain_res = self.call_service(self.get_domain_client, GetDomain.Request())
        problem_res = self.call_service(self.get_problem_client, GetProblem.Request())

        if not domain_res.success or not problem_res.success:
            self.get_logger().error("Cannot read domain or problem from PlanSys2.")
            return False

        # 3. Chiede al Planner di calcolare il piano
        plan_req = GetPlan.Request()
        plan_req.domain = domain_res.domain
        plan_req.problem = problem_res.problem
        plan_res = self.call_service(self.get_plan_client, plan_req)

        if not plan_res.success:
            self.get_logger().info(f"No plan is available for goal: {goal_predicates}")
            return False

        self.get_logger().info(f"Plan found with {len(plan_res.plan.items)} actions! Starting execution...")

        # 4. Invia il piano all'Action Server /execute_plan e aspetta il completamento
        goal_msg = ExecutePlan.Goal()
        goal_msg.plan = plan_res.plan

        send_goal_future = self.execute_plan_client.send_goal_async(goal_msg)
        send_event = threading.Event()
        send_goal_future.add_done_callback(lambda _: send_event.set())
        send_event.wait()

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Plan rejected from Executor!")
            return False

        result_future = goal_handle.get_result_async()
        result_event = threading.Event()
        result_future.add_done_callback(lambda _: result_event.set())
        result_event.wait()

        exec_result = result_future.result().result
        if exec_result.result== ExecutePlan.Result.SUCCESS:
            self.get_logger().info("Plan successfully completed!")
            return True
        else:
            self.get_logger().error(f" Plan failed: {exec_result.result}")
            return False

    def init_problem(self):
        
        #instances
        self.add_instance('rosbot','robot')
        for loc in ['start','a','b','c','d']:
            self.add_instance(loc, 'location')

        # predicates
        self.add_predicate("robot_at", ['rosbot','start'])
        self.add_predicate("robot_free", ['rosbot'])
        self.add_predicate("target", ['a'])



    def run_mission(self):
        while rclpy.ok():
            # 1. Prova prima l'obiettivo finale: trovare il tesoro
            if self.try_plan_and_execute([('treasure_found', [])]):
                self.get_logger().info("MISSION ENDED: Treasure found!")
                return

            # 2. Altrimenti cerca i target scoperti ma non ancora letti
            unread = self.get_unread_targets()
            if len(unread) == 0:
                self.get_logger().error("Nowhere to go, FAILED")
                return

            # 3. Costruisce il goal temporaneo: (and (clue_read l1) (clue_read l2) ...)
            # perche clue_read sia vero devo aver completato move_to, search e marker_in_view = true
            temp_goal = [('clue_read', [loc]) for loc in unread]
            self.get_logger().info(f"Exploration of unread targets: {unread}")

            if not self.try_plan_and_execute(temp_goal):
                self.get_logger().error("planning of the temporay goal Failed!")
                return




def main(args=None):
    rclpy.init(args=args)
    node = MissionController()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    node.wait_for_services()
    time.sleep(5.0)
    node.init_problem()
    node.run_mission()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()