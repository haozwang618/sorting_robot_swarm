PADDING = 50
PER_ROW= 10
PER_COL = 10

import rclpy
import time
from rclpy.node import Node
from amazon_drop_interfaces.msg import Spots
from amazon_drop_interfaces.msg import StationLoc
from amazon_drop_interfaces.action import MovingGrid
from amazon_drop_interfaces.srv import SetSpot

import amazon_drop_sim.gui_node 
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from amazon_drop_sim.field_entity import *

class Spot(FieldEntity):
    def __init__(self, row, column, y, x):
        super().__init__(row, column, x, y)
        self.available = True
        self.pick_drop = False
        

def make_spots(num_row: int, num_col: int, width, height):
    final_list = []
    dist_width = (width- PADDING)/num_col
    dist_height = (height-PADDING)/num_row
    start_row = 0
    for i in range(num_row):
        start_col = 0
        for j in range(num_col):
            final_list.append(Spot(i, j, PADDING +start_row, PADDING + start_col))
            start_col = start_col + dist_width
        
        start_row = start_row + dist_height

    return final_list

class SpotManager(Node):
    def __init__(self):
        super().__init__('spot_manager')
        self.spots = make_spots(PER_ROW, PER_COL, amazon_drop_sim.gui_node.WIDTH, amazon_drop_sim.gui_node.HEIGHT)
        self.get_logger().info('Making the spots!')
        self.publisher_ = self.create_publisher(Spots,'/amazon/spots',10)
        self.timer_ =self.create_timer(1.0/30.0, self.publish_spots)


        self.callback_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(self, MovingGrid, '/amazon/grid', self.execute_callback, callback_group=self.callback_group)
        
        self.set_spot_srv = self.create_service(
            SetSpot, '/amazon/set_spot', self.handle_set_spot
        )

        self.scanning_stations = []
        self.station_sub_ = self.create_subscription(StationLoc, '/amazon/scan_stations', self.set_stations, 10)
        self.chuts= []
        self.chut_sub_ = self.create_subscription(StationLoc, '/amazon/chuts', self.set_chuts, 10)

        self.special_spots_timer_ = self.create_timer(1.0/30.0, self.make_special_spots)

    def make_special_spots(self):
        all_specials = self.chuts + self.scanning_stations
        for special in all_specials:
            spot = self.find_spot(special[0], special[1])
            spot.pick_drop= True

    def set_chuts(self, msg):
        self.chuts = []
        for id, _ in enumerate(msg.row):
            self.chuts.append((msg.row[id],msg.col[id]))

    def set_stations(self, msg):
        self.scanning_stations = []
        for id, _ in enumerate(msg.row):
            self.scanning_stations.append((msg.row[id],msg.col[id]))

    def handle_set_spot(self, request, response):
        row = request.row
        col = request.col
        availble = request.available
        spot = self.find_spot(row, col)
        response.success = False
        if spot :
            spot.available = availble
            response.success = True
        
        return response

    def find_spot(self, row, col):
        for spot in self.spots:
            if row == spot.row and col == spot.column:
                return spot
        
        return None

    async def execute_callback(self, goal_handle):
        request_msg = goal_handle.request
        movement = request_msg.movement
        current_row = request_msg.row
        current_col = request_msg.col
        result = MovingGrid.Result()
        
        current_spot = self.find_spot(current_row, current_col)
        next_spot = None
        feedback_msg = MovingGrid.Feedback()
        if movement ==0:
            next_spot = self.find_spot(current_row, current_col)
            for _ in range(10):
                time.sleep(0.1)
                goal_handle.publish_feedback(feedback_msg)
                
            goal_handle.succeed()
    
            result.success = True
            result.new_row = next_spot.row
            result.new_col = next_spot.column
            result.x = int(next_spot.x)
            result.y = int(next_spot.y)
            return result

        if movement == 1:
            next_spot = self.find_spot(current_row, current_col+1)
            
        if movement == 2:
            next_spot = self.find_spot(current_row, current_col-1)
        
        if movement == 3:
            next_spot = self.find_spot(current_row+1, current_col)
        
        if movement == 4:
            next_spot = self.find_spot(current_row-1, current_col)
            
        if next_spot is not None and next_spot.available: 
            current_spot.available = True
            next_spot.available = False
            
            feedback_msg.x_inc = float(next_spot.x - current_spot.x)/10.0
            feedback_msg.y_inc = float(next_spot.y - current_spot.y)/10.0
            feedback_msg.future_row = int(next_spot.row)
            feedback_msg.future_col = int(next_spot.column)

            for _ in range(10):
                time.sleep(0.1)
                goal_handle.publish_feedback(feedback_msg)
                
            goal_handle.succeed()
    
            result.success = True
            result.new_row = next_spot.row
            result.new_col = next_spot.column
            result.x = int(next_spot.x)
            result.y = int(next_spot.y)
            return result
        
        goal_handle.abort()
        result.success = False
        return result    


    def publish_spots(self):
        msg = Spots()
        for spot in self.spots:
            msg.row.append(int(spot.row))
            msg.col.append(int(spot.column))
            msg.x.append(int(spot.x))
            msg.y.append(int(spot.y))
            msg.avail.append(spot.available)
            msg.pick_drop.append(spot.pick_drop)
        self.publisher_.publish(msg)



def main(args=None):
    rclpy.init(args=args)
    node = SpotManager()
    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)
    #rclpy.spin(node)
    #node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()