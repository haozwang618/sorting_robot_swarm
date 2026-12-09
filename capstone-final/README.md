**Course:** EN.665.723 - Multi Robot Systems and Swarm Intelligence  
**Author:** Haozhu Wang  

# Overview  
This is the first iteration of simulating Amazon package sorter  
I decided to structure this after HW03 which include complete  
ROS2 integration.  
Currently, it shows robots moving in a field of dots  
green dots indicate available space. the spot will turn red  
after a robot decides to move there so no other robot can take  
the same spot  

# Structure
src - amazon_drop_interfaces  
        - action  
          - MovingGrid.action  
          - PickUp.action  
          - DropOff.action   
        - msg  
          - PackageLoc.msg  
          - StationLoc.msg  
          - RobotLoc.msg  
          - Sports.msg  
        - srv  
            - SpawnRobot.srv  
            - SetSpot.srv  
            - DeleteBotPackage.srv   
    - amazon_drop_sim  
      - amazon_drop_sim  
        -  gui_node.py  
        -  robot_manager.py  
        -  spot_manager.py  
       - launch
         - amazon_drop_sim.launch.py  

# ROS2 Topics  
'/amazon/spots' contains the information for spots on the map for robots to go to  
thats how the gui node draws them in pygame. Robot manager spawns robots using this  
information    
  
'/amazon/robots' contains all the information for the robots on the map, how the gui  
draws the robots in pygame with this info.
  
'/amazon/chuts' contains information on the drop off chuts  
  
'/amazon/scan_stations' contains information on the scan stations  
  
'/amazon/packages' contains information on the packages generated  

# Compile and run  
```bash  
colcon build  
source install/setup.bash  
ros2 launch amazon_drop_sim amazon_drop_sim.launch.py  
```   

## Progress Reflection
Completed Tasks:  
    Have a Gui up and running  
    able to add robot from key stroke
    have the robot movement mechanism down (random right now)
    the robots can avoid collision  
    have a package generator/manager  
    develope the pick up and drop off system (actual swarm mechanics!)
Remaining TODOs:  
     ALL DONE!   
Approximate Percent Complete: 100%  
Deviation from Original Proposal: 
    Idea remain very much simular but I decided that implementation would be ROS2  
    intensive. For the movement path finding for individual robots, I used  
    "constraint satisfaction" approach to filter the limited actions of the robots  
    on which direction they are supposed to move or stay still
Challenges: 
    Understanding the details of ROS2 and putting them together  
    technical details of node to node communication  