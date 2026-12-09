import pygame
import numpy as np
from amazon_drop_interfaces.msg import Spots
from amazon_drop_interfaces.msg import RobotLoc
from amazon_drop_interfaces.msg import StationLoc
from amazon_drop_interfaces.msg import PackageLoc
from amazon_drop_interfaces.srv import SpawnRobot
#from spot import *
import colorsys
import random

#ARENA
WIDTH, HEIGHT = 800, 800
# Layout
PANEL_WIDTH = 320
WINDOW_WIDTH = PANEL_WIDTH + WIDTH   # 1120
WINDOW_HEIGHT = HEIGHT               # 800

BG_COLOR = (10, 10, 30)
PANEL_BG = (20, 20, 45)
FPS = 60

SPOT_AVAIL = (70, 200, 70)
SPOT_UNAVAIL = (200, 70, 70)
SPOT_SPECIAL = (200, 200, 70)

ROBOT_COLOR = (0, 100, 255)
LABEL_COLOR = (200, 200, 0)
LABEL_COLOR2 = (200, 0, 0)
INFO_COLOR = (200, 200, 200)

STATION_COLOR_NORM = (0, 255, 0)
STATION_COLOR_WARN = (100, 200, 0)
STATION_COLOR_CRITICAL = (255, 0, 0)

CHUT_COLOR = (255,255,255)
PACKAGE_COLOR = (188, 158, 130)

import rclpy
from rclpy.node import Node
import sys


def draw_hud(surface, font, num_robots, sensing_radius, stations, chuts):
    panel_x = 10
    panel_y = 10
    lines = [
        f"Robots: {num_robots}",
        f"Sensing Radius: {sensing_radius}",
        'Press A to add Robot',
        'Press D to remove Robot',
        "Press Esc to Exit"
    ]


    for line in lines:
        text = font.render(line, True, INFO_COLOR)
        surface.blit(text, (panel_x, panel_y))
        panel_y += 18
    
    for station in stations:
        text = font.render(f'{station[5]}: {station[4]} packages',True, INFO_COLOR)
        surface.blit(text, (panel_x, panel_y))
        panel_y += 18
    
    for chut in chuts:
        text = font.render(f'{chut[4]}: {chut[5]} packages',True, INFO_COLOR)
        surface.blit(text, (panel_x, panel_y))
        panel_y += 18

def draw_chut(surface, font, x,y, name):
    rad = 15
    pygame.draw.rect(surface, CHUT_COLOR, (x-rad, y-rad, 2*rad, 2*rad))
    text = font.render(f'{name}', True, LABEL_COLOR2)
    surface.blit(text, (x-rad, y))

def draw_package(surface, x,y):
    rad = 7
    pygame.draw.rect(surface, PACKAGE_COLOR, (x-rad, y-rad, 2*rad, 2*rad))


def draw_station(surface, font,  x,y, count, name):
    rad = 15
    color = None
    if count < 10:
        color = STATION_COLOR_NORM
    elif count < 15:
        color = STATION_COLOR_WARN
    else:
        color = STATION_COLOR_CRITICAL
    pygame.draw.rect(surface, color, (x-rad, y-rad, 2*rad, 2*rad))
    text = font.render(f'{name}', True, LABEL_COLOR2)
    surface.blit(text, (x-rad, y))


def draw_robot(surface, font, name, x,y, radius, detected):
    rad=15
    pygame.draw.rect(surface, ROBOT_COLOR, (x-rad, y-rad, 2*rad, 2*rad))
    text = font.render(f'{name}', True, LABEL_COLOR)
    surface.blit(text, (x-rad, y))

    r = int(radius)
    perc_surf = pygame.Surface((r * 2, r * 2), pygame.SRCALPHA)
    if detected:
        pygame.draw.circle(perc_surf, (255, 255, 100, 20), (r, r), r)
        pygame.draw.circle(perc_surf, (255, 255, 100, 50), (r, r), r, 1)
    else:
        pygame.draw.circle(perc_surf, (100, 200, 255, 20), (r, r), r)
        pygame.draw.circle(perc_surf, (100, 200, 255, 50), (r, r), r, 1)
    surface.blit(perc_surf, (x-r, y -r))

def draw_spot(surface, x, y, avail, pickdrop):
     # Glow
    rad = 15
    glow_s = pygame.Surface((2*rad, 2*rad), pygame.SRCALPHA)
    pygame.draw.circle(glow_s, (200, 70, 70, 25), (rad, rad), rad)
    surface.blit(glow_s, (x - rad, y - rad))
    # Core
    if avail and not pickdrop:
        pygame.draw.circle(surface, SPOT_AVAIL, (x,y), rad-3)
        pygame.draw.circle(surface, (100, 255, 100), (x,y), rad-3, 2)
    elif avail and pickdrop:
        pygame.draw.circle(surface, SPOT_SPECIAL, (x,y), rad-3)
        pygame.draw.circle(surface, (255, 255, 100), (x,y), rad-3, 2)
    else:
        pygame.draw.circle(surface, SPOT_UNAVAIL, (x,y), rad-3)
        pygame.draw.circle(surface, (255, 100, 100), (x,y), rad-3, 2)

class SimGui(Node):
    def __init__(self):
        super().__init__('gui_node')
        pygame.init()
        self.screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("monospace", 14)
        self.label_font = pygame.font.SysFont("monospace", 10)
        self.sim_surface = pygame.Surface((WIDTH, HEIGHT))
        self.hud_surface = pygame.Surface((PANEL_WIDTH, HEIGHT))
        self.create_timer(1.0/30.0, self.draw)

        #get spots
        self.spots=[]
        self.create_subscription(Spots, '/amazon/spots', self.set_spots, 10)
    
        #get robots
        self.robots = []
        self.create_subscription(RobotLoc, '/amazon/robots', self.set_robots, 10)

        self.spawn_client = self.create_client(SpawnRobot, '/amazon/spawn_robot')

        self.scan_stations = []
        self.create_subscription(StationLoc, '/amazon/scan_stations', self.set_stations, 10)

        self.chuts = []
        self.create_subscription(StationLoc, '/amazon/chuts', self.set_chuts, 10)

        self.packages = []
        self.create_subscription(PackageLoc, '/amazon/packages', self.set_packages, 10)
    
    def draw_packages(self):
        for package in self.packages:
            draw_package(self.sim_surface, package[0], package[1])

    def set_packages(self, msg):
        self.packages = []
        for id, _ in enumerate(msg.p_num):
            self.packages.append((msg.x[id], msg.y[id]))

    def draw_chuts(self):
        for chut in self.chuts:
            draw_chut(self.sim_surface, self.label_font, chut[2], chut[3], chut[4])

    def set_chuts(self,msg):
        self.chuts = []
        for id, _ in enumerate(msg.x):
            self.chuts.append((msg.row[id], msg.col[id], msg.x[id], msg.y[id], msg.names[id], msg.count[id]))
    
    def draw_stations(self):
        for station in self.scan_stations:
            draw_station(self.sim_surface, self.label_font, station[2], station[3], station[4], station[5])

    def set_stations(self, msg):
        self.scan_stations = []
        for id, _ in enumerate(msg.x):
            self.scan_stations.append((msg.row[id], msg.col[id], msg.x[id], msg.y[id], msg.count[id], msg.names[id]))


    def send_spawn_request(self, spawn):
        request = SpawnRobot.Request()
        request.spawn = spawn
        future = self.spawn_client.call_async(request)
        #rclpy.spin_until_future_complete(self, future)
        return future.result()

    def set_robots(self, msg):
        self.robots = []
        for id, _ in enumerate(msg.pose):
            self.robots.append((msg.pose[id].x, msg.pose[id].y, msg.names[id], msg.radius[id], msg.detected[id]))
    
    def draw_robots(self):
        for robot in self.robots:
            draw_robot(self.sim_surface, self.label_font, robot[2], robot[0], robot[1], robot[3], robot[4])

    def set_spots(self, msg):
        self.spots=[]
        for id, _ in enumerate(msg.x):
            self.spots.append((msg.x[id], msg.y[id], msg.avail[id], msg.pick_drop[id]))
            #self.get_logger().info(f' x:{msg.x[id]} y:{msg.y[id]} avail:{msg.avail[id]}')

    def draw_spots(self):
        for spot in self.spots:
            draw_spot(self.sim_surface, spot[0], spot[1], spot[2], spot[3])

    def draw(self):
        #try:
            
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    pygame.quit()
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        pygame.quit()   
                        sys.exit()
                    elif event.key == pygame.K_a:
                        self.send_spawn_request(True)
                    elif event.key == pygame.K_d:
                        self.send_spawn_request(False)

            self.hud_surface.fill(PANEL_BG)
            self.sim_surface.fill(BG_COLOR)
            self.draw_spots()
            self.draw_robots()
            self.draw_stations()
            self.draw_chuts()
            self.draw_packages()

            if len(self.robots) > 0:
                draw_hud(self.hud_surface, self.font, len(self.robots), self.robots[0][3], self.scan_stations, self.chuts)

            self.screen.blit(self.sim_surface, (PANEL_WIDTH, 0))
            self.screen.blit(self.hud_surface,(0,0))
            pygame.display.flip()
            self.clock.tick(FPS)
        #except KeyboardInterrupt:
        #    pass
        #finally:
        #    pygame.quit()

def main(args=None):
    rclpy.init(args = args)
    node = SimGui()
    rclpy.spin(node)
    pygame.quit()
    rclpy.shutdown()
    

if __name__ == "__main__":
    main()