import rclpy
from rclpy.node import Node
from amazon_drop_interfaces.msg import Spots
from amazon_drop_interfaces.msg import RobotLoc
from amazon_drop_interfaces.msg import StationLoc
from amazon_drop_interfaces.msg import PackageLoc
from amazon_drop_interfaces.action import MovingGrid
from amazon_drop_interfaces.action import PickUp
from amazon_drop_interfaces.action import DropOff
from amazon_drop_interfaces.srv import SpawnRobot
from amazon_drop_interfaces.srv import SetSpot
from amazon_drop_interfaces.srv import DeleteBotPackage 
from geometry_msgs.msg import Pose2D
from amazon_drop_sim.field_entity import *
from rclpy.action import ActionClient
import random
import numpy as np

ROW_FIRST = 0
COL_FIRST = 1

PICK_UP = 0
DROP_OFF = 1
NO_JOB = -1

ID = 0 
DEFAULT_RAD=100

DEFAULT_THRESH = 10
class StationRecord():
    def __init__(self, name, row, col):
        self.package_count = 0
        self.name = name
        self.row = row
        self.column = col
        self.thresh_hold = 0
        self.assigned_robots = []

    def accumulate_threshold(self):
        self.thresh_hold = self.thresh_hold + self.package_count * DEFAULT_THRESH
    
    def reset_threshold(self):
        self.thresh_hold = self.package_count * DEFAULT_THRESH
    
    def assign_robot(self, robot):
        if len(self.assigned_robots) < self.package_count:
            self.assigned_robots.append(robot)

class Robot(FieldEntity):
    def __init__(self, manager, row, column,x, y):
        super().__init__(row, column, x,y)
        global ID
        self.name = 'robot_' + str(ID)
        ID = ID + 1
        
        self.future_row = row
        self.future_column = column
        
        self.radius = DEFAULT_RAD
        self.detected = False

        #self.publisher_ = None
        self._send_goal_future = None
        self._get_result_future = None
        self.manager = manager
        self.can_order = True

        self.destination = (-1,-1)
        self.priority = ROW_FIRST
        self.job = NO_JOB
        self.final_dest = (-1, -1)
        self.package_id = -1
        self.chut = None

    def set_job(self, row, col,job, priority, final_row, final_col):
        self.job = job
        self.destination = (row, col)
        self.priority = priority
        self.final_dest = (final_row, final_col)
    
    def feedback_callback(self, feedback_msg):
        self.x = self.x + feedback_msg.feedback.x_inc
        self.y = self.y + feedback_msg.feedback.y_inc
        self.future_column = feedback_msg.feedback.future_col
        self.future_row = feedback_msg.feedback.future_row
        #self.manager.get_logger().info(f'{self.name} is at x: {self.x} y:{self.y}')

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.can_order = True
            self.manager.get_logger().info(f'{self.name} movement rejected!')
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.result_callback)
    
    def result_callback(self, future):
        msg = future.result().result
        self.can_order = True
        if msg.success:   
            self.row = msg.new_row
            self.column = msg.new_col
            self.x = msg.x
            self.y = msg.y
            #self.manager.get_logger().info(f'{self.name}is at row: {self.row} column: {self.column}')

    def pick_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.manager.get_logger().info(f'{self.name} pick up rejected!')
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.pick_result_callback)
    
    def pick_result_callback(self, future):
        msg = future.result().result
        self.can_order = True
        if msg.success:
            self.package_id = msg.id
            chut = self.manager.find_chut_id(self.manager.find_package(self.package_id)[1])
            station = self.manager.find_station(self.row, self.column)
            station.reset_threshold()
            station.assigned_robots.remove(self)
            self.manager.assign_bot_chut(self, chut)
            self.chut = chut
            self.manager.get_logger().info('package picked and ready to drop off')
    
    def drop_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.manager.get_logger().info(f'{self.name} drop off rejected!')
            return
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.drop_result_callback)
    
    def drop_result_callback(self, future):
        msg = future.result().result
        self.can_order = True
        if msg.success:
            self.destination = (-1,-1)
            self.final_dest = (-1, -1)
            self.job = NO_JOB


def make_goal(robot, move):
    msg = MovingGrid.Goal()
    msg.row = robot.row
    msg.col = robot.column
    msg.movement = move
    return msg

def make_record(name, row, col, count, records):
    has_name = False
    for station in records:
        if station.name == name:
            station.package_count = count
            has_name = True
            break
    if not has_name:
        new_station = StationRecord(name, row, col)
        new_station.package_count = count
        records.append(new_station)


class RobotManager(Node):
    def __init__(self):
        super().__init__('robot_manager')
        self.spots=[]
        self.create_subscription(Spots, '/amazon/spots', self.get_spots, 10)
        
        self.robots = []
        
        self.publisher_ = self.create_publisher(RobotLoc, '/amazon/robots', 10)
        self.timer_ =self.create_timer(1.0/30.0, self.publish_robot_loc)

        self._action_client_move = ActionClient(self, MovingGrid,'/amazon/grid')
        self._action_client_pick = ActionClient(self, PickUp,'/amazon/pickup')
        self._action_client_drop = ActionClient(self, DropOff,'/amazon/dropoff')
        self.robot_timer = self.create_timer(1.0/30.0, self.robot_timer_callback)
        
        self.spawn_srv = self.create_service(
            SpawnRobot, '/amazon/spawn_robot', self.handle_robot_spawn
        )

        self.delete_package_bot_cli = self.create_client(DeleteBotPackage, '/amazon/delete_package_bot')
        self.set_spot_cli = self.create_client(SetSpot, '/amazon/set_spot')

        self.stations = []
        self.station_sub_ = self.create_subscription(StationLoc, '/amazon/scan_stations', self.set_stations, 10)
        self.chuts= []
        self.chut_sub_ = self.create_subscription(StationLoc, '/amazon/chuts', self.set_chuts, 10)

        self.packages = []
        self.package_sub_ = self.create_subscription(PackageLoc, '/amazon/packages', self.set_packages, 10)


        self.thresh_timer_ =self.create_timer(5, self.accumulate)
        self.job_timer_ = self.create_timer(5, self.assign_job)

    def find_chut_id(self, id):
        for chut in self.chuts:
            if 'chut_' + str(id) == chut.name:
                self.get_logger().info(f'found chut with name chut_{id}')
                return chut
        return None

    def find_package(self, id):
        self.get_logger().info(f'finding package with id {id}')
        for package in self.packages:
            self.get_logger().info(f'looking at package with id {package[0]}')
            if id == package[0]:
                self.get_logger().info(f'found package')
                return package
        return None

    def set_packages(self, msg):
        self.packages = []
        for id, _ in enumerate(msg.p_num):
            self.packages.append((msg.p_num[id], msg.chut[id]))

    def assign_bot_chut(self, bot, chut):
        priority = -1
        max_col = self.find_max_spotval(1)
        max_row = self.find_max_spotval(0)
        if bot.row == max_row:
            priority = ROW_FIRST
        elif bot.column ==max_col:
            priority = COL_FIRST
        bot.set_job(chut.row, chut.column, DROP_OFF, priority,chut.row, chut.column)

    def assign_bot_station(self, bot, station):
        bot.assigned_job = True
        station.assign_robot(bot)
        self.get_logger().info(f'robot assigned bot: {bot.name} to station: {station.name}')
        row = station.row
        col =station.column
        max_col = self.find_max_spotval(1)
        max_row = self.find_max_spotval(0)
        dest = (0, 0)
        priority = -1
        if row == max_row: #bottom station
            priority= COL_FIRST
            dest = (max_row, 0)
            if bot.row == max_row:
                dest = (row, col)
        else:            
            priority= ROW_FIRST
            dest = (0, max_col)
            if bot.column == max_col:
                dest = (row, col)
        bot.set_job(dest[0], dest[1], PICK_UP, priority,row, col)

    def assign_job(self):
        stations = [station for station in self.stations if len(station.assigned_robots) < station.package_count]
        if len(stations) > 0:
            weights = [station.thresh_hold for station in stations]
            selected_station = random.choices(stations, weights= weights, k=1)[0]
            free_bot = self.find_free_robot()
            if free_bot:
                self.assign_bot_station(free_bot, selected_station)


    def find_free_robot(self):
        free_bots = [bot for bot in self.robots if bot.job == NO_JOB]
        if free_bots:
            return random.choice(free_bots)
        return None

    def accumulate(self):
        for station in self.stations:
            station.accumulate_threshold()
    
    def set_stations(self, msg):
        for id, name in enumerate(msg.names):
            make_record(name, msg.row[id], msg.col[id], msg.count[id], self.stations)

    def set_chuts(self, msg):
        for id, name in enumerate(msg.names):
            make_record(name, msg.row[id], msg.col[id], msg.count[id], self.chuts)

    def handle_robot_spawn(self, request, response):
        spawn = request.spawn
        #self.get_logger().info(f'spawn request!')
        if spawn:
            for (this_row, this_col, x, y, avail, pick_drop) in self.spots:
                if avail:
                    #self.get_logger().info(f'spawning robot! {spawn}')
                    self.spawn_robot(this_row, this_col)
                    return response
        else:
            if len(self.robots) > 1:
                robot =self.robots[-1]
                #make the spot available
                self.delete_package_bot_request(robot.name)
                self.set_spot_request(robot.future_row, robot.future_column, True)
                self.robots.pop()

        return response
    
    def delete_package_bot_request(self, robot_name):
        request = DeleteBotPackage.Request()
        request.robot_name = robot_name
        future = self.delete_package_bot_cli.call_async(request)
        return future.result()

    def set_spot_request(self, row, col, available):
        request = SetSpot.Request()
        request.row = row
        request.col = col
        request.available = available
        future = self.set_spot_cli.call_async(request)
        #rclpy.spin_until_future_complete(self, future)
        return future.result()
    
    #making this a constraint satisfactions
    def robot_detect_others(self, robot):
        decisions = [0,1,2,3,4]
        count = 0
        for other_robot in self.robots:
            if other_robot.name != robot.name:
                dist = np.linalg.norm(np.array([robot.x-other_robot.x, robot.y-other_robot.y]))
                if dist <= robot.radius:
                    robot.detected = True
                    count = count + 1
                    row_offset = other_robot.row - robot.row
                    if  row_offset > 0: #row below is occupied
                        if 3 in decisions:
                            decisions.remove(3)
                    elif row_offset < 0: #row above is occupied
                        if 4 in decisions:
                            decisions.remove(4)
                    else:
                        column_offset = other_robot.column - robot.column
                        if column_offset > 0: #right column is occupied
                            if 1 in decisions:
                                decisions.remove(1)
                        elif column_offset < 0:
                             if 2 in decisions:
                                decisions.remove(2)

        if count == 0:
            robot.detected = False
        
        return decisions
    
    def is_chut(self, spot):
        is_chut = False
        for chut in self.chuts:
            if spot[0] == chut.row and spot[1] == chut.column:
                return True
        return is_chut

    def direction_offlimits(self, robot, decisions):
        final_dec = decisions
        row = robot.row
        col = robot.column
        
        current_spot = self.find_spot(row, col)
        if self.is_chut(current_spot): #never move through chut
            if 3 in final_dec:
                final_dec.remove(3)
        
        above_spot = self.find_spot(row-1, col)
       
        if above_spot and self.is_chut(above_spot):
            if 4 in final_dec:
                final_dec.remove(4)

        if above_spot and above_spot[5] and not (above_spot[0] == robot.destination[0] and above_spot[1] == robot.destination[1]):
            if 4 in final_dec:
                final_dec.remove(4)
        
        right_spot = self.find_spot(row, col+1)
        if right_spot and right_spot[5] and not(right_spot[0] == robot.destination[0] and right_spot[1] == robot.destination[1]):
            if 1 in final_dec:
                final_dec.remove(1)
        
        left_spot = self.find_spot(row, col-1)
        if left_spot and left_spot[5] and not (left_spot[0] == robot.destination[0] and left_spot[1] == robot.destination[1]):
            if 2 in final_dec:
                final_dec.remove(2)
        
        below_spot = self.find_spot(row+1, col)
        if below_spot and below_spot[5] and not (below_spot[0] == robot.destination[0] and below_spot[1] == robot.destination[1]):
            if 3 in final_dec:
                final_dec.remove(3)

        
        return final_dec
    
    def find_max_spotval(self, ind):
        max_val = -1
        
        for spot in self.spots:
            if spot[ind] > max_val:
                max_val = spot[ind]
        
        return max_val

    def find_spot(self, row, col):
        for spot in self.spots:
            if row == spot[0] and col == spot[1]:
                return spot
        
        return None

    def filter_decision(self, robot, decision):
        final_dec = decision
        if robot.job == NO_JOB:
            return final_dec
        else:
            dest = robot.destination
            if dest[0] == robot.row and dest[1] == robot.column:
                robot.destination = robot.final_dest
                dest = robot.destination
            elif robot.row == 9 and robot.final_dest[0] == 9 and robot.job==PICK_UP:
                robot.priority = COL_FIRST
                robot.destination = robot.final_dest
                dest = robot.destination
            elif robot.column == 9 and robot.final_dest[1] == 9 and robot.job==PICK_UP:
                robot.priority = ROW_FIRST
                robot.destination = robot.final_dest
                dest = robot.destination
            if robot.priority == ROW_FIRST:
                diff = int(dest[0] - robot.row)

                if diff < 0:
                    if 4 in final_dec:
                        return [4] 
                    elif robot.job == PICK_UP and robot.column == robot.final_dest[1]:
                        return [0]
                    else:
                        if 3 in final_dec:
                            final_dec.remove(3)
                elif diff > 0:
                    if 3 in final_dec:
                        return [3] 
                    elif robot.job == PICK_UP and robot.column == robot.final_dest[1]:
                        return [0]
                    else:
                        if 4 in final_dec:
                            final_dec.remove(4)
                else:
                    robot.priority = COL_FIRST
                    return [0]
            elif robot.priority ==COL_FIRST:
                diff = int(dest[1] - robot.column)
                if diff < 0:
                    if 2 in final_dec:
                        return [2] 
                    elif robot.job == PICK_UP and robot.row == robot.final_dest[0]:
                        return [0]
                    else:
                        if 1 in final_dec:
                            final_dec.remove(1)
                elif diff > 0:
                    if 1 in final_dec:
                        return [1] 
                    elif robot.job == PICK_UP and robot.row == robot.final_dest[0]:
                        return [0]
                    else:
                        if 2 in final_dec:
                            final_dec.remove(2)
                else:
                    robot.priority = ROW_FIRST
                    return [0]

        return final_dec

    def find_station(self, row, col):
        for station in self.stations:
            if station.row == row and station.column == col:
                return station
        return None

    def robot_timer_callback(self):
        for robot in self.robots:
            arrived = robot.row == robot.final_dest[0] and robot.column == robot.final_dest[1]
            #self.get_logger().info(f'{robot.final_dest}')
            #self.get_logger().info(f'{robot.destination}')
            if robot.can_order and not arrived:
                robot.can_order = False
                
                #filter available decisions
                decisions = self.robot_detect_others(robot)
            
                decisions = self.direction_offlimits(robot, decisions)
                
                decisions = self.filter_decision(robot, decisions)
                

                goal_msg = make_goal(robot, random.choice(decisions))
                #self.get_logger().info(f'{robot.name} movement:{goal_msg.movement}')
                self._action_client_move.wait_for_server()
                robot._send_goal_future = self._action_client_move.send_goal_async(
                    goal_msg, feedback_callback=robot.feedback_callback)
                robot._send_goal_future.add_done_callback(robot.goal_response_callback)
            
            elif arrived:
                if robot.job == PICK_UP:
                    self.get_logger().info(f'{robot.name} picking up package')
                    robot.can_order = False
                    robot.job = NO_JOB
                    msg = PickUp.Goal()
                    msg.robot_name = robot.name
                    msg.station_name = self.find_station(robot.row, robot.column).name
                    self._action_client_pick.wait_for_server()
                    robot._send_pickup_future = self._action_client_pick.send_goal_async(msg)
                    robot._send_pickup_future.add_done_callback(robot.pick_response_callback)
                elif robot.job == DROP_OFF:
                    self.get_logger().info(f'{robot.name} dropping off package at {robot.chut.name}')
                    robot.can_order = False
                    robot.job = NO_JOB
                    msg = DropOff.Goal()
                    msg.robot_name = robot.name
                    msg.chut_name = robot.chut.name
                    self._action_client_drop.wait_for_server()
                    robot._send_dropoff_future = self._action_client_drop.send_goal_async(msg)
                    robot._send_dropoff_future.add_done_callback(robot.drop_response_callback)


    def publish_robot_loc(self):
        msg = RobotLoc()
        for robot in self.robots:
            msg.row.append(int(robot.row))
            msg.col.append(int(robot.column))
            pose = Pose2D()
            pose.x = float(robot.x)
            pose.y = float(robot.y)
            msg.pose.append(pose)
            msg.names.append(robot.name)
            msg.radius.append(robot.radius)
            msg.detected.append(robot.detected)
        self.publisher_.publish(msg)
        

    def spawn_robot(self, row, col):
        for (this_row, this_col, x, y, avail, pick_drop) in self.spots:
            if this_row == row and this_col==col and avail:
                temp_bot = Robot(self, row, col, x, y)
                self.robots.append(temp_bot)
                return True
        return False

    def get_spots(self, msg):
        self.spots=[]
        for id, _ in enumerate(msg.x):
            self.spots.append((msg.row[id],msg.col[id],msg.x[id], msg.y[id], msg.avail[id], msg.pick_drop[id]))
        
        if(len(self.robots) == 0 ):
            self.spawn_robot(0,0)
            self.spawn_robot(2,0)
            self.spawn_robot(4,0)
            self.spawn_robot(9,9)
            self.spawn_robot(7,9)


def main(args=None):
    rclpy.init(args=args)
    node = RobotManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()