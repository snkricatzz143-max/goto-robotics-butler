#!/usr/bin/env python3
import rospy
import actionlib
from enum import Enum
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import Int32MultiArray, Bool, Int32
from tf.transformations import quaternion_from_euler

class State(Enum):
    IDLE = 0
    TO_KITCHEN = 1
    WAIT_KITCHEN = 2
    TO_TABLE = 3
    WAIT_TABLE = 4
    RETURN_KITCHEN = 5
    RETURN_HOME = 6

class ButlerRobot:
    def __init__(self):
        rospy.init_node('butler_robot_node')
        self.waypoints = rospy.get_param('~waypoints')
        self.timeout = rospy.get_param('~settings/confirmation_timeout', 10.0)
        self.require_confirm = rospy.get_param('~settings/require_confirmation', True)

        self.nav_client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("Waiting for move_base action server...")
        self.nav_client.wait_for_server()

        self.state = State.IDLE
        self.order_queue = []
        self.current_table = None
        self.confirmed = False
        self.has_food = False
        self.undelivered_food = False

        rospy.Subscriber('/orders', Int32MultiArray, self.order_cb)
        rospy.Subscriber('/confirm', Bool, self.confirm_cb)
        rospy.Subscriber('/cancel', Int32, self.cancel_cb)
        rospy.loginfo("Butler Robot Ready at HOME.")

    def order_cb(self, msg):
        if self.state == State.IDLE and len(msg.data) > 0:
            self.order_queue = list(msg.data)
            self.has_food = False
            self.undelivered_food = False
            rospy.loginfo(f"[ORDER] Received tables: {self.order_queue}")
            self.state = State.TO_KITCHEN
        else:
            rospy.logwarn("[ORDER] Robot busy or empty order.")

    def confirm_cb(self, msg):
        if msg.data:
            self.confirmed = True

    def cancel_cb(self, msg):
        target = msg.data
        if self.state == State.IDLE:
            return
        if self.state in [State.TO_KITCHEN, State.WAIT_KITCHEN]:
            rospy.logwarn("[CANCEL] Canceled before pickup. Returning HOME.")
            self.nav_client.cancel_all_goals()
            self.order_queue.clear()
            self.state = State.RETURN_HOME
        elif self.state in [State.TO_TABLE, State.WAIT_TABLE]:
            if target == self.current_table or target == 0:
                rospy.logwarn(f"[CANCEL] Active Table {self.current_table} canceled!")
                self.nav_client.cancel_all_goals()
                self.undelivered_food = True
                if target == 0:
                    self.order_queue.clear()
                self.advance_to_next_table()
            elif target in self.order_queue:
                rospy.logwarn(f"[CANCEL] Queued Table {target} removed.")
                self.order_queue.remove(target)
                self.undelivered_food = True

    def move_to(self, location_name):
        loc = self.waypoints[location_name]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = loc['x']
        goal.target_pose.pose.position.y = loc['y']
        q = quaternion_from_euler(0, 0, loc['yaw'])
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]

        rospy.loginfo(f"[NAV] Moving to {location_name}...")
        self.nav_client.send_goal(goal)
        self.nav_client.wait_for_result()
        return self.nav_client.get_state() == actionlib.GoalStatus.SUCCEEDED

    def wait_for_confirmation(self, location_name):
        if not self.require_confirm:
            rospy.sleep(1.0)
            return True
        self.confirmed = False
        start_time = rospy.Time.now().to_sec()
        rospy.loginfo(f"[WAIT] Waiting {self.timeout}s for confirmation at {location_name}...")
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.confirmed:
                rospy.loginfo(f"[OK] Confirmed at {location_name}!")
                return True
            if (rospy.Time.now().to_sec() - start_time) > self.timeout:
                rospy.logwarn(f"[TIMEOUT] No confirmation at {location_name}!")
                return False
            if self.state not in [State.WAIT_KITCHEN, State.WAIT_TABLE]:
                return False
            rate.sleep()
        return False

    def advance_to_next_table(self):
        if len(self.order_queue) > 0:
            self.current_table = self.order_queue.pop(0)
            self.state = State.TO_TABLE
        else:
            if self.undelivered_food:
                rospy.loginfo("[RETURN] Undelivered food left -> Returning to KITCHEN first.")
                self.state = State.RETURN_KITCHEN
            else:
                rospy.loginfo("[RETURN] All deliveries done -> Returning HOME.")
                self.state = State.RETURN_HOME

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.state == State.TO_KITCHEN:
                if self.move_to('kitchen'):
                    self.state = State.WAIT_KITCHEN
            elif self.state == State.WAIT_KITCHEN:
                if self.wait_for_confirmation('kitchen'):
                    self.has_food = True
                    self.advance_to_next_table()
                elif self.state == State.WAIT_KITCHEN:
                    self.state = State.RETURN_HOME
            elif self.state == State.TO_TABLE:
                if self.move_to(f"table{self.current_table}"):
                    self.state = State.WAIT_TABLE
            elif self.state == State.WAIT_TABLE:
                if self.wait_for_confirmation(f"table{self.current_table}"):
                    self.advance_to_next_table()
                elif self.state == State.WAIT_TABLE:
                    self.undelivered_food = True
                    self.advance_to_next_table()
            elif self.state == State.RETURN_KITCHEN:
                if self.move_to('kitchen'):
                    rospy.loginfo("[INFO] Dropped off undelivered food at kitchen.")
                    self.state = State.RETURN_HOME
            elif self.state == State.RETURN_HOME:
                if self.move_to('home'):
                    rospy.loginfo("[DONE] Back at HOME. Idle.")
                    self.state = State.IDLE
            rate.sleep()

if __name__ == '__main__':
    try:
        ButlerRobot().run()
    except rospy.ROSInterruptException:
        pass
