import rclpy
from rclpy.node import Node

from amazon_drop_interfaces.msg import Spots
from amazon_drop_interfaces.msg import StationLoc
from amazon_drop_interfaces.msg import PackageLoc
from amazon_drop_interfaces.msg import RobotLoc
from amazon_drop_interfaces.action import PickUp
from amazon_drop_interfaces.action import DropOff
from amazon_drop_interfaces.srv import DeleteBotPackage 

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionServer

from amazon_drop_sim.field_entity import *
import random
import time
StationID = 0
ChutID = 0
PackageID = 0 
MaxPackage = 20

class Package(FieldEntity):
    def __init__(self, x, y, chut, station):
        super().__init__(0, 0, x, y)
        global PackageID
        self.id = PackageID
        PackageID = PackageID + 1
        self.station = station
        self.chut = chut
        self.robot_name = None

class Chut(FieldEntity):
    def __init__(self, row, col, x, y):
        super().__init__(row, col, x, y)
        global ChutID
        self.name = 'chut_' + str(ChutID)
        self.id = ChutID
        ChutID = ChutID + 1
        self.count = 0

class ScanStation(FieldEntity):
    def __init__(self, row, col, x, y):
        super().__init__(row, col, x, y)
        global StationID
        self.name = 'station_' + str(StationID)
        self.id = StationID
        StationID = StationID + 1
        self.count = 0
        self.packages = []

        
class PackageManager(Node):
    def __init__(self):
        super().__init__('package_manager')
        
        self.scanning_stations = None
        self.chuts = None
        self.spots = None
        self.spot_sub_ = self.create_subscription(Spots, '/amazon/spots', self.set_spots, 10)

        self.station_publisher_ = self.create_publisher(StationLoc, '/amazon/scan_stations', 10)
        self.chuts_publisher_ = self.create_publisher(StationLoc, '/amazon/chuts', 10)
        self.station_pub_timer = self.create_timer(1.0/30.0, self.publish_stations)
        self.chuts_pub_timer = self.create_timer(1.0/30.0, self.publish_chuts)

        self.package_publisher_ = self.create_publisher(PackageLoc, '/amazon/packages', 10)
        self.package_pub_timer = self.create_timer(1.0/30.0, self.publish_packages)

        self.package_gen_timer = self.create_timer(15.0, self.spawn_package)

        self.delete_package_bot_srv = self.create_service(DeleteBotPackage, '/amazon/delete_package_bot', self.delete_package_bot)

        self.robots = []
        self.on_bots = []
        self.robot_sub_ = self.create_subscription(RobotLoc, '/amazon/robots', self.set_robots, 10)
        self.callback_group = ReentrantCallbackGroup()
        self.pickup_action_svr = ActionServer(self, PickUp, '/amazon/pickup', self.execute_pickup_callback, callback_group=self.callback_group)
        self.dropoff_action_svr = ActionServer(self, DropOff, '/amazon/dropoff', self.execute_dropoff_callback, callback_group=self.callback_group)

    def delete_package_bot(self, request, response):
        robot_name = request.robot_name
        selected_package = None
        for package in self.on_bots:
            if robot_name == package.robot_name:
                selected_package = package
                self.on_bots.remove(selected_package)
                response.success = True
                return response
        response.success = False
        return response

    def find_station(self, name):
        for station in self.scanning_stations:
            if station.name == name:
                return station
        return None
    
    def find_chut(self, name):
        for chut in self.chuts:
            if chut.name == name:
                return chut
        return None

    async def execute_dropoff_callback(self, goal_handle):
        request_msg = goal_handle.request
        robot_name = request_msg.robot_name
        chut_name = request_msg.chut_name
        chut = self.find_chut(chut_name)
        result = DropOff.Result()
        if chut:
            this_package = None
            for package in self.on_bots:
                if package.robot_name ==robot_name:
                    this_package = package
                    break
            if this_package:
                self.on_bots.remove(this_package)
                chut.count = chut.count + 1
                time.sleep(2.0)
                goal_handle.succeed()
                result.success = True
                return result
        
        goal_handle.abort()
        result.success = False
        return result

    async def execute_pickup_callback(self, goal_handle):
        request_msg = goal_handle.request
        robot_name = request_msg.robot_name
        station_name = request_msg.station_name
        station = self.find_station(station_name)
        result = PickUp.Result()
        if station:
            station.count = station.count -1
            if len(station.packages) > 0:
                package = station.packages[0]
                station.packages.remove(package)
                package.robot_name = robot_name
                self.on_bots.append(package)
                self.get_logger().info(f'package {package.id} moving to robot {package.robot_name}')
                time.sleep(2.0)

                goal_handle.succeed()
                result.success = True
                result.id = package.id
                
                return result

        goal_handle.abort()
        result.success = False
        return result

    def find_robot(self, name):
        for robot in self.robots:
            if robot[0] == name:
                return robot

    def set_robots(self, msg):
        self.robots = []
        for id, _ in enumerate(msg.names):
            self.robots.append((msg.names[id], msg.pose[id].x, msg.pose[id].y))


    def spawn_package(self):
        chut = random.choice(self.chuts)
        station = random.choice(self.scanning_stations)
        if len(station.packages) < MaxPackage: 
            station.packages.append(Package(station.x, station.y, chut.id, station.id))
            station.count = station.count+1
    
    def publish_packages(self):
        packages = []
        if self.scanning_stations:
            for station in self.scanning_stations:
                packages = packages +station.packages
        
        packages = packages + self.on_bots
        if packages:
            msg = PackageLoc()
            for package in packages:
                #self.get_logger().info(f'packing {package.id}')
                msg.p_num.append(int(package.id))
                msg.chut.append(int(package.chut))
                if package.robot_name is not None:
                    robot = self.find_robot(package.robot_name)
                    msg.x.append(int(robot[1]))
                    msg.y.append(int(robot[2]))
                else:
                    msg.x.append(int(package.x))
                    msg.y.append(int(package.y))
            self.package_publisher_.publish(msg)

    def publish_chuts(self):
        if self.chuts:
            msg = StationLoc()
            for chut in self.chuts:
                msg.row.append(int(chut.row))
                msg.col.append(int(chut.column))
                msg.x.append(int(chut.x))
                msg.y.append(int(chut.y))
                msg.count.append(int(chut.count))
                msg.names.append(chut.name)
            
            self.chuts_publisher_.publish(msg)

    def find_spot(self, row, col):
        for spot in self.spots:
            if row == spot[0] and col == spot[1]:
                return spot
        
        return None

    def find_max_spotval(self, ind):
        max_val = -1
        
        for spot in self.spots:
            if spot[ind] > max_val:
                max_val = spot[ind]
        
        return max_val

    def set_spots(self, msg):
        if self.spots is None:
            self.spots = []
            for id, _ in enumerate(msg.x):
                self.spots.append((msg.row[id],msg.col[id], msg.x[id], msg.y[id]))
            
            self.set_stations()
            self.set_chuts()
    
    def set_chuts(self):
        max_row = self.find_max_spotval(0)
        max_col = self.find_max_spotval(1)
        self.chuts = []
        row_offset = int(max_row/4)
        col_offset = int(max_col/4)
        
        for i in range(1,4):
            for j in range(1,4):
                this_spot = self.find_spot(i*row_offset, j*col_offset)
                self.chuts.append(Chut(this_spot[0], this_spot[1], this_spot[2], this_spot[3]+30))


    def set_stations(self):
        max_row = self.find_max_spotval(0)
        max_col = self.find_max_spotval(1)
        
        self.scanning_stations = []
        spot_low = self.find_spot(max_row, int(max_col/2))
        spot_right = self.find_spot(int(max_row/2), max_col)

        self.scanning_stations.append(ScanStation(spot_low[0], spot_low[1], spot_low[2], spot_low[3]+ 30))
        self.scanning_stations.append(ScanStation(spot_right[0], spot_right[1], spot_right[2]+30, spot_right[3]))


    def publish_stations(self):
        if self.scanning_stations:
            msg = StationLoc()
            for station in self.scanning_stations:
                msg.row.append(int(station.row))
                msg.col.append(int(station.column))
                msg.x.append(int(station.x))
                msg.y.append(int(station.y))
                msg.names.append(station.name)
                msg.count.append(int(station.count))
            self.station_publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = PackageManager()
    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)
    #rclpy.spin(node)
    #node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()