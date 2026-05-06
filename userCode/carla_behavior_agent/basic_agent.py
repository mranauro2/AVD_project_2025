# Copyright (c) # Copyright (c) 2018-2020 CVC.
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.

"""
This module implements an agent that roams around a track following random
waypoints and avoiding other vehicles. The agent also responds to traffic lights.
It can also make use of the global route planner to follow a specifed route
"""

import carla
from shapely.geometry import Polygon

from local_planner import LocalPlanner, RoadOption
from global_route_planner import GlobalRoutePlanner
from misc import (get_speed, get_trigger_location, is_within_distance,
                               compute_distance)
# from perception.perfectTracker.gt_tracker import PerfectTracker

class BasicAgent(object):
    """
    BasicAgent implements an agent that navigates the scene.
    This agent respects traffic lights and other vehicles, but ignores stop signs.
    It has several functions available to specify the route that the agent must follow,
    as well as to change its parameters in case a different driving mode is desired.
    """

    def __init__(self, vehicle, opt_dict={}, map_inst=None, grp_inst=None):
        """
        Initialization the agent paramters, the local and the global planner.

            :param vehicle: actor to apply to agent logic onto
            :param opt_dict: dictionary in case some of its parameters want to be changed.
                This also applies to parameters related to the LocalPlanner.
            :param map_inst: carla.Map instance to avoid the expensive call of getting it.
            :param grp_inst: GlobalRoutePlanner instance to avoid the expensive call of getting it.

        """
        self._vehicle = vehicle
        self._world = self._vehicle.get_world()
        if map_inst:
            if isinstance(map_inst, carla.Map):
                self._map = map_inst
            else:
                print("Warning: Ignoring the given map as it is not a 'carla.Map'")
                self._map = self._world.get_map()
        else:
            self._map = self._world.get_map()
        self._last_traffic_light = None

        # Base parameters
        self._ignore_traffic_lights = False
        self._ignore_stop_signs = False
        self._last_stop_sign = None
        self._has_stopped = False
        self._ignore_vehicles = False
        self._use_bbs_detection = False
        self._target_speed = 5.0
        self._sampling_resolution = 2.0
        self._base_tlight_threshold = 5.0  # meters
        self._base_vehicle_threshold = 5.0  # meters
        self._speed_ratio = 1
        self._max_brake = 0.5
        self._offset = 0

        # Change parameters according to the dictionary
        if 'target_speed' in opt_dict:
            self._target_speed = opt_dict['target_speed']
        if 'ignore_traffic_lights' in opt_dict:
            self._ignore_traffic_lights = opt_dict['ignore_traffic_lights']
        if 'ignore_stop_signs' in opt_dict:
            self._ignore_stop_signs = opt_dict['ignore_stop_signs']
        if 'ignore_vehicles' in opt_dict:
            self._ignore_vehicles = opt_dict['ignore_vehicles']
        if 'use_bbs_detection' in opt_dict:
            self._use_bbs_detection = opt_dict['use_bbs_detection']
        if 'sampling_resolution' in opt_dict:
            self._sampling_resolution = opt_dict['sampling_resolution']
        if 'base_tlight_threshold' in opt_dict:
            self._base_tlight_threshold = opt_dict['base_tlight_threshold']
        if 'base_vehicle_threshold' in opt_dict:
            self._base_vehicle_threshold = opt_dict['base_vehicle_threshold']
        if 'detection_speed_ratio' in opt_dict:
            self._speed_ratio = opt_dict['detection_speed_ratio']
        if 'max_brake' in opt_dict:
            self._max_brake = opt_dict['max_brake']
        if 'offset' in opt_dict:
            self._offset = opt_dict['offset']
        
        # Initialize the planners
        self._local_planner = LocalPlanner(self._vehicle, opt_dict=opt_dict, map_inst=self._map)
        if grp_inst:
            if isinstance(grp_inst, GlobalRoutePlanner):
                self._global_planner = grp_inst
            else:
                print("Warning: Ignoring the given map as it is not a 'carla.Map'")
                self._global_planner = GlobalRoutePlanner(self._map, self._sampling_resolution)
        else:
            self._global_planner = GlobalRoutePlanner(self._map, self._sampling_resolution)

        # Get the static elements of the scene
        self._lights_list = self._world.get_actors().filter("*traffic_light*")
        self._lights_map = {}  # Dictionary mapping a traffic light to a wp corresponding to its trigger volume location

        self._stops_list = self._world.get_actors().filter("traffic.stop")
        self._stops_map = {}  # Dictionary mapping a stop sign to a wp corresponding to its trigger volume location

    def add_emergency_stop(self, control):
        """
        Overwrites the throttle a brake values of a control to perform an emergency stop.
        The steering is kept the same to avoid going out of the lane when stopping during turns

            :param speed (carl.VehicleControl): control to be modified
        """
        control.throttle = 0.0
        control.brake = self._max_brake
        control.hand_brake = False
        return control

    def set_target_speed(self, speed):
        """
        Changes the target speed of the agent
            :param speed (float): target speed in Km/h
        """
        self._target_speed = speed
        self._local_planner.set_speed(speed)

    def follow_speed_limits(self, value=True):
        """
        If active, the agent will dynamically change the target speed according to the speed limits

            :param value (bool): whether or not to activate this behavior
        """
        self._local_planner.follow_speed_limits(value)

    def get_local_planner(self):
        """Get method for protected member local planner"""
        return self._local_planner

    def get_global_planner(self):
        """Get method for protected member local planner"""
        return self._global_planner

    def set_destination(self, end_location, start_location=None):
        """
        This method creates a list of waypoints between a starting and ending location,
        based on the route returned by the global router, and adds it to the local planner.
        If no starting location is passed, the vehicle local planner's target location is chosen,
        which corresponds (by default), to a location about 5 meters in front of the vehicle.

            :param end_location (carla.Location): final location of the route
            :param start_location (carla.Location): starting location of the route
        """
        if not start_location:
            start_location = self._local_planner.target_waypoint.transform.location
            clean_queue = True
        else:
            start_location = self._vehicle.get_location()
            clean_queue = False

        start_waypoint = self._map.get_waypoint(start_location)
        end_waypoint = self._map.get_waypoint(end_location)

        route_trace = self.trace_route(start_waypoint, end_waypoint)
        self._local_planner.set_global_plan(route_trace, clean_queue=clean_queue)

    def set_global_plan(self, plan, stop_waypoint_creation=True, clean_queue=True):
        """
        Adds a specific plan to the agent.

            :param plan: list of [carla.Waypoint, RoadOption] representing the route to be followed
            :param stop_waypoint_creation: stops the automatic random creation of waypoints
            :param clean_queue: resets the current agent's plan
        """
        self._local_planner.set_global_plan(
            plan,
            stop_waypoint_creation=stop_waypoint_creation,
            clean_queue=clean_queue
        )

    def trace_route(self, start_waypoint, end_waypoint):
        """
        Calculates the shortest route between a starting and ending waypoint.

            :param start_waypoint (carla.Waypoint): initial waypoint
            :param end_waypoint (carla.Waypoint): final waypoint
        """
        start_location = start_waypoint.transform.location
        end_location = end_waypoint.transform.location
        return self._global_planner.trace_route(start_location, end_location)

    def run_step(self):
        """Execute one step of navigation."""
        hazard_detected = False

        #####
        #  Retrieve all relevant actors
        #####
        # Basic Agent :
        vehicle_list = self._world.get_actors().filter("*vehicle*")
        ### 

        vehicle_speed = get_speed(self._vehicle) / 3.6

        # Check for possible vehicle obstacles
        max_vehicle_distance = self._base_vehicle_threshold + self._speed_ratio * vehicle_speed
        affected_by_vehicle, _, _ = self._vehicle_obstacle_detected(vehicle_list, max_vehicle_distance)
        if affected_by_vehicle:
            hazard_detected = True

        # Check if the vehicle is affected by a red traffic light
        max_tlight_distance = self._base_tlight_threshold + self._speed_ratio * vehicle_speed
        affected_by_tlight, _ = self._affected_by_traffic_light(self._lights_list, max_tlight_distance)
        if affected_by_tlight:
            hazard_detected = True

        control = self._local_planner.run_step()
        if hazard_detected:
            control = self.add_emergency_stop(control)

        return control
    
    def reset(self):
        pass

    def done(self):
        """Check whether the agent has reached its destination."""
        return self._local_planner.done()

    def ignore_traffic_lights(self, active=True):
        """(De)activates the checks for traffic lights"""
        self._ignore_traffic_lights = active

    def ignore_stop_signs(self, active=True):
        """(De)activates the checks for stop signs"""
        self._ignore_stop_signs = active

    def ignore_vehicles(self, active=True):
        """(De)activates the checks for stop signs"""
        self._ignore_vehicles = active

    def lane_change(self, direction, same_lane_time=0, other_lane_time=0, lane_change_time=2):
        """
        Changes the path so that the vehicle performs a lane change.
        Use 'direction' to specify either a 'left' or 'right' lane change,
        and the other 3 fine tune the maneuver
        """
        speed = self._vehicle.get_velocity().length()
        path = self._generate_lane_change_path(
            self._map.get_waypoint(self._vehicle.get_location()),
            direction,
            same_lane_time * speed,
            other_lane_time * speed,
            lane_change_time * speed,
            False,
            1,
            self._sampling_resolution
        )
        if not path:
            print("WARNING: Ignoring the lane change as no path was found")

        self.set_global_plan(path)

    def _affected_by_traffic_light(self, lights_list=None, max_distance=None):
        """
        Method to check if there is a red light affecting the vehicle.

            :param lights_list (list of carla.TrafficLight): list containing TrafficLight objects.
                If None, all traffic lights in the scene are used
            :param max_distance (float): max distance for traffic lights to be considered relevant.
                If None, the base threshold value is used
        Returns:
            tuple: (True/False, traffic_light) se c'è un semaforo rosso rilevante
        """
        if self._ignore_traffic_lights:
            return (False, None)

        if not lights_list:
            lights_list = self._world.get_actors().filter("*traffic_light*")

        if not max_distance:
            max_distance = self._base_tlight_threshold

        if self._last_traffic_light:
            if self._last_traffic_light.state != carla.TrafficLightState.Red:
                self._last_traffic_light = None
            else:
                return (True, self._last_traffic_light)

        ego_vehicle_location = self._vehicle.get_location()
        ego_vehicle_waypoint = self._map.get_waypoint(ego_vehicle_location)

        for traffic_light in lights_list:
            if traffic_light.id in self._lights_map:
                trigger_wp = self._lights_map[traffic_light.id]
            else:
                trigger_location = get_trigger_location(traffic_light)
                trigger_wp = self._map.get_waypoint(trigger_location)
                self._lights_map[traffic_light.id] = trigger_wp

            if trigger_wp.transform.location.distance(ego_vehicle_location) > max_distance:
                continue

            if trigger_wp.road_id != ego_vehicle_waypoint.road_id:
                continue

            ve_dir = ego_vehicle_waypoint.transform.get_forward_vector()
            wp_dir = trigger_wp.transform.get_forward_vector()
            dot_ve_wp = ve_dir.x * wp_dir.x + ve_dir.y * wp_dir.y + ve_dir.z * wp_dir.z

            if dot_ve_wp > 0:
                continue

            if traffic_light.state != carla.TrafficLightState.Red:
                continue

            if is_within_distance(trigger_wp.transform, self._vehicle.get_transform(), max_distance, [0, 90]):
                self._last_traffic_light = traffic_light
                return (True, traffic_light)

        return (False, None)

    def _affected_by_stop_sign(self, stop_list=None, max_distance=6.0):
        """
        Method to check if there is a stop sign affecting the vehicle.

            :param stop_list (list of carla.TrafficLight): list containing TrafficLight objects.
                If None, all stop signs in the scene are used
            :param max_distance (float): max distance for stop signs to be considered relevant.
                If None, the base threshold value is used
        """
        if self._ignore_stop_signs:
            return (False, None)

        if not stop_list:
            stop_list = self._world.get_actors().filter("traffic.stop")

        if not max_distance:
            max_distance = self._base_tlight_threshold

        if self._last_stop_sign:
            if not self._has_stopped:
                return (True, self._last_stop_sign)

        ego_vehicle_location = self._vehicle.get_location()
        ego_vehicle_waypoint = self._map.get_waypoint(ego_vehicle_location)

        for stop_sign in stop_list:
            if stop_sign.id in self._stops_map:
                trigger_wp = self._stops_map[stop_sign.id]
            else:
                trigger_location = get_trigger_location(stop_sign)
                trigger_wp = self._map.get_waypoint(trigger_location)
                self._stops_map[stop_sign.id] = trigger_wp

            if trigger_wp.transform.location.distance(ego_vehicle_location) > max_distance:
                continue

            if trigger_wp.road_id != ego_vehicle_waypoint.road_id:
                continue

            ve_dir = ego_vehicle_waypoint.transform.get_forward_vector()
            wp_dir = trigger_wp.transform.get_forward_vector()
            dot_ve_wp = ve_dir.x * wp_dir.x + ve_dir.y * wp_dir.y + ve_dir.z * wp_dir.z

            if dot_ve_wp < 0:
                continue

            if is_within_distance(trigger_wp.transform, self._vehicle.get_transform(), max_distance, [0, 90]):
                if self._last_stop_sign is None: 
                    print("Salvando il primo stop")
                    self._last_stop_sign = stop_sign
                    self._has_stopped = False
                    return (True, stop_sign)
                
                elif stop_sign.id != self._last_stop_sign.id:
                    print("Aggiornando lo stop salvato")
                    self._last_stop_sign = stop_sign
                    self._has_stopped = False
                    return (True, stop_sign)

        return (False, None)
    
    def _vehicle_obstacle_detected(self, vehicle_list=None, max_distance=None, up_angle_th=90, low_angle_th=0, lane_offset=0):
        """
        Method to check if there is a vehicle in front of the agent blocking its path.

            :param vehicle_list (list of carla.Vehicle): list contatining vehicle objects.
                If None, all vehicle in the scene are used
            :param max_distance: max freespace to check for obstacles.
                If None, the base threshold value is used
        """
        if self._ignore_vehicles:
            return (False, None, -1)

        if not vehicle_list:
            vehicle_list = self._world.get_actors().filter("*vehicle*")

        if not max_distance:
            max_distance = self._base_vehicle_threshold

        ego_transform = self._vehicle.get_transform()
        ego_wpt = self._map.get_waypoint(self._vehicle.get_location())

        # Get the right offset
        if ego_wpt.lane_id < 0 and lane_offset != 0:
            lane_offset *= -1

        # Get the transform of the front of the ego
        ego_forward_vector = ego_transform.get_forward_vector()
        ego_extent = self._vehicle.bounding_box.extent.x
        ego_front_transform = ego_transform
        ego_front_transform.location += carla.Location(
            x=ego_extent * ego_forward_vector.x,
            y=ego_extent * ego_forward_vector.y,
        )

        for target_vehicle in vehicle_list:
            target_transform = target_vehicle.get_transform()
            target_wpt = self._map.get_waypoint(target_transform.location, lane_type=carla.LaneType.Any)

            # Simplified version for outside junctions
            if not ego_wpt.is_junction or not target_wpt.is_junction:

                if target_wpt.road_id != ego_wpt.road_id or target_wpt.lane_id != ego_wpt.lane_id  + lane_offset:
                    next_wpt = self._local_planner.get_incoming_waypoint_and_direction(steps=3)[0]
                    if not next_wpt:
                        continue
                    if target_wpt.road_id != next_wpt.road_id or target_wpt.lane_id != next_wpt.lane_id  + lane_offset:
                        continue

                target_forward_vector = target_transform.get_forward_vector()
                target_extent = target_vehicle.bounding_box.extent.x
                target_rear_transform = target_transform
                target_rear_transform.location -= carla.Location(
                    x=target_extent * target_forward_vector.x,
                    y=target_extent * target_forward_vector.y,
                )

                if is_within_distance(target_rear_transform, ego_front_transform, max_distance, [low_angle_th, up_angle_th]):
                    return (True, target_vehicle, compute_distance(target_transform.location, ego_transform.location))

            # Waypoints aren't reliable, check the proximity of the vehicle to the route
            else:
                route_bb = []
                ego_location = ego_transform.location
                extent_y = self._vehicle.bounding_box.extent.y
                r_vec = ego_transform.get_right_vector()
                p1 = ego_location + carla.Location(extent_y * r_vec.x, extent_y * r_vec.y)
                p2 = ego_location + carla.Location(-extent_y * r_vec.x, -extent_y * r_vec.y)
                route_bb.append([p1.x, p1.y, p1.z])
                route_bb.append([p2.x, p2.y, p2.z])

                for wp, _ in self._local_planner.get_plan():
                    if ego_location.distance(wp.transform.location) > max_distance:
                        break

                    r_vec = wp.transform.get_right_vector()
                    p1 = wp.transform.location + carla.Location(extent_y * r_vec.x, extent_y * r_vec.y)
                    p2 = wp.transform.location + carla.Location(-extent_y * r_vec.x, -extent_y * r_vec.y)
                    route_bb.append([p1.x, p1.y, p1.z])
                    route_bb.append([p2.x, p2.y, p2.z])

                if len(route_bb) < 3:
                    # 2 points don't create a polygon, nothing to check
                    return (False, None, -1)
                ego_polygon = Polygon(route_bb)

                # Compare the two polygons
                for target_vehicle in vehicle_list:
                    target_extent = target_vehicle.bounding_box.extent.x
                    if target_vehicle.id == self._vehicle.id:
                        continue
                    if ego_location.distance(target_vehicle.get_location()) > max_distance:
                        continue

                    target_bb = target_vehicle.bounding_box
                    target_vertices = target_bb.get_world_vertices(target_vehicle.get_transform())
                    target_list = [[v.x, v.y, v.z] for v in target_vertices]
                    target_polygon = Polygon(target_list)

                    if ego_polygon.intersects(target_polygon):
                        return (True, target_vehicle, compute_distance(target_vehicle.get_location(), ego_location))

                return (False, None, -1)

        return (False, None, -1)

    def _generate_lane_change_path_old(self, waypoint, direction='left', distance_same_lane=10, 
                             distance_other_lane=25, lane_change_distance=10, check=True, 
                             step_distance=2.0, opposite_direction=False):
        """
        Generate a path for a lane change maneuver
    
        Args:
            waypoint: Current waypoint
            direction: Direction of lane change ('left' or 'right')
            distance_same_lane: Distance to drive in the current lane before changing
            distance_other_lane: Distance to drive in the target lane
            lane_change_distance: Distance over which to change lanes
            check: Whether to check if the lane change is possible
            step_distance: Distance between waypoints in the generated path
            opposite_direction: Whether the lane change is into an opposite direction lane
    
        Returns:
            A list of (waypoint, RoadOption) pairs representing the lane change path
        """
        path = []
    
        # First, drive in the same lane for a bit
        current_wp = waypoint
        distance = 0
        while distance < distance_same_lane:
            path.append((current_wp, RoadOption.LANEFOLLOW))
            next_wp_list = current_wp.next(step_distance)
            if not next_wp_list:
                break
            current_wp = next_wp_list[0]
            distance += step_distance
    
        # Remember the point where we start lane change
        start_lane_change_wp = current_wp
    
        # Now do a gradual lane change
        target_lane_wp = None
        if direction == 'left':
            if opposite_direction:
                # Get the left lane (which might be going in opposite direction)
                left_wp = start_lane_change_wp.get_left_lane()
                if left_wp and left_wp.lane_type == carla.LaneType.Driving:
                    target_lane_wp = left_wp
            else:
                # Try to do a normal left lane change
                if start_lane_change_wp.lane_change & carla.LaneChange.Left:
                    target_lane_wp = start_lane_change_wp.get_left_lane()
        elif direction == 'right':
            if start_lane_change_wp.lane_change & carla.LaneChange.Right:
                target_lane_wp = start_lane_change_wp.get_right_lane()
    
        # If we can't change lanes, return the current path
        if not target_lane_wp:
            return path
        
        # Do a gradual lane change
        lane_change_points = int(lane_change_distance / step_distance)
        for i in range(lane_change_points):
            # Interpolate between current lane and target lane
            ratio = float(i+1) / lane_change_points
            
            # Get the next points in each lane
            if opposite_direction:
                # For opposite direction, use previous() instead of next()
                current_lane_wp = start_lane_change_wp.next(step_distance * (i+1))[0]
                target_lane_point = target_lane_wp.previous(step_distance * (i+1))[0]
            else:
                current_lane_wp = start_lane_change_wp.next(step_distance * (i+1))[0]
                target_lane_point = target_lane_wp.next(step_distance * (i+1))[0]
            
            # Interpolate the location
            x = current_lane_wp.transform.location.x * (1-ratio) + target_lane_point.transform.location.x * ratio
            y = current_lane_wp.transform.location.y * (1-ratio) + target_lane_point.transform.location.y * ratio
            z = current_lane_wp.transform.location.z * (1-ratio) + target_lane_point.transform.location.z * ratio
            
            # Create an intermediate point
            interpolated_loc = carla.Location(x, y, z)
            
            # Find the waypoint on the road at this location
            interpolated_wp = self._map.get_waypoint(interpolated_loc, project_to_road=True)
            
            # Add to path with appropriate RoadOption
            if direction == 'left':
                path.append((interpolated_wp, RoadOption.CHANGELANELEFT))
            else:
                path.append((interpolated_wp, RoadOption.CHANGELANERIGHT))
        
        # Now drive in the target lane
        current_wp = target_lane_point
        distance = 0
        while distance < distance_other_lane:
            path.append((current_wp, RoadOption.LANEFOLLOW))
            if opposite_direction:
                next_wp_list = current_wp.previous(step_distance)
            else:
                next_wp_list = current_wp.next(step_distance)
            if not next_wp_list:
                break
            current_wp = next_wp_list[0]
            distance += step_distance
            
        # Finally, change back to the original lane
        original_lane_wp = None
        if opposite_direction:
            if direction == 'left':
                original_lane_wp = current_wp.get_left_lane()
            elif direction == 'right':
                original_lane_wp = current_wp.get_right_lane()
        else:
            if direction == 'left':
                original_lane_wp = current_wp.get_right_lane()
            elif direction == 'right':
                original_lane_wp = current_wp.get_left_lane()

        # If we can't change back, return the current path
        if not original_lane_wp:
            return path
            
        # Do a gradual lane change back
        lane_change_points = int(lane_change_distance / step_distance)
        for i in range(lane_change_points):
            # Interpolate between current lane and original lane
            ratio = float(i+1) / lane_change_points
            
            # Get the next points in each lane
            if opposite_direction:
                next_target_lane_point = current_wp.previous(step_distance * (i+1))[0]
                next_original_lane_point = original_lane_wp.next(step_distance * (i+1))[0]
            else:
                next_target_lane_point = current_wp.next(step_distance * (i+1))[0]
                next_original_lane_point = original_lane_wp.next(step_distance * (i+1))[0]
            
            # Interpolate the location
            x = next_target_lane_point.transform.location.x * (1-ratio) + next_original_lane_point.transform.location.x * ratio
            y = next_target_lane_point.transform.location.y * (1-ratio) + next_original_lane_point.transform.location.y * ratio
            z = next_target_lane_point.transform.location.z * (1-ratio) + next_original_lane_point.transform.location.z * ratio
            
            # Create an intermediate point
            interpolated_loc = carla.Location(x, y, z)
            
            # Find the waypoint on the road at this location
            interpolated_wp = self._map.get_waypoint(interpolated_loc, project_to_road=True)
            
            # Add to path with appropriate RoadOption
            if direction == 'left':
                path.append((interpolated_wp, RoadOption.CHANGELANERIGHT if not opposite_direction else RoadOption.CHANGELANELEFT))
            else:
                path.append((interpolated_wp, RoadOption.CHANGELANELEFT if not opposite_direction else RoadOption.CHANGELANERIGHT))
    
        # Drive a bit in the original lane to complete the maneuver
        current_wp = next_original_lane_point
        distance = 0
        while distance < distance_same_lane / 2:  # Shorter distance to wrap up
            path.append((current_wp, RoadOption.LANEFOLLOW))
            next_wp_list = current_wp.next(step_distance)
            if not next_wp_list:
                break
            current_wp = next_wp_list[0]
            distance += step_distance
    
        return path


    # forse è fixata forse no
    def _generate_lane_change_path(self, waypoint, direction='left', distance_same_lane=10,
                                   distance_other_lane=25, lane_change_distance=10, check=True,
                                   step_distance=2.0, opposite_direction=False):
        """
        Generate a path for a lane change maneuver

        Args:
            waypoint: Current waypoint
            direction: Direction of lane change ('left' or 'right')
            distance_same_lane: Distance to drive in the current lane before changing
            distance_other_lane: Distance to drive in the target lane
            lane_change_distance: Distance over which to change lanes
            check: Whether to check if the lane change is possible
            step_distance: Distance between waypoints in the generated path
            opposite_direction: Whether the lane change is into an opposite direction lane

        Returns:
            A list of (waypoint, RoadOption) pairs representing the lane change path
        """
        path = []

        # First, drive in the same lane for a bit
        current_wp = waypoint
        distance = 0
        while distance < distance_same_lane:
            next_wp_list = current_wp.next(2.0)
            if not next_wp_list:
                print("NON E' STATO TROVATO UN WP")
                break
            path.append((next_wp_list[0], RoadOption.LANEFOLLOW))
            current_wp = next_wp_list[0]
            distance += step_distance


        s = 2.0
        if len(path) == 0:
            next_wp_list = []
            print("NON C'E' UN WAYPOINT NEL CORSIA INIZIALE, TENTIAMO DI FIXARE")
            while not next_wp_list or s <= 0:
                print(f"CERCA WAYPOINT A s = {s}")
                next_wp_list = current_wp.next(s)
                if next_wp_list:
                    print(f"WAYPOINT TROVATO A s = {s}")
                    path.append((next_wp_list[0], RoadOption.LANEFOLLOW))
                    current_wp = next_wp_list[0]
                    break
                s -= 0.1



        # Remember the point where we start lane change
        start_lane_change_wp = current_wp

        # Now do a gradual lane change
        target_lane_wp = None
        if direction == 'left':
            if opposite_direction:
                # Get the left lane (which might be going in opposite direction)
                left_wp = start_lane_change_wp.get_left_lane()
                if left_wp and left_wp.lane_type == carla.LaneType.Driving:
                    target_lane_wp = left_wp
            else:
                # Try to do a normal left lane change
                if start_lane_change_wp.lane_change & carla.LaneChange.Left:
                    target_lane_wp = start_lane_change_wp.get_left_lane()
        elif direction == 'right':
            if start_lane_change_wp.lane_change & carla.LaneChange.Right:
                target_lane_wp = start_lane_change_wp.get_right_lane()

        # If we can't change lanes, return the current path
        if not target_lane_wp:
            return path

        # Do a gradual lane change
        lane_change_points = int(lane_change_distance / step_distance)
        for i in range(lane_change_points):
            # Interpolate between current lane and target lane
            ratio = float(i + 1) / lane_change_points

            # Get the next points in each lane
            if opposite_direction:
                # For opposite direction, use previous() instead of next()
                current_lane_wp = start_lane_change_wp.next(step_distance * 2.5 * (i + 1))[0]
                target_lane_point = target_lane_wp.previous(step_distance * 2.5 *(i + 1))[0]
            else:
                current_lane_wp = start_lane_change_wp.next(step_distance * 2.5* (i + 1))[0]
                target_lane_point = target_lane_wp.next(step_distance * 2.5 * (i + 1))[0]

            # Interpolate the location
            x = current_lane_wp.transform.location.x * (1 - ratio) + target_lane_point.transform.location.x * ratio
            y = current_lane_wp.transform.location.y * (1 - ratio) + target_lane_point.transform.location.y * ratio
            z = current_lane_wp.transform.location.z * (1 - ratio) + target_lane_point.transform.location.z * ratio

            # Create an intermediate point
            interpolated_loc = carla.Location(x, y, z)

            # Find the waypoint on the road at this location
            interpolated_wp = self._map.get_waypoint(interpolated_loc, project_to_road=True)

            # Add to path with appropriate RoadOption
            if direction == 'left':
                path.append((interpolated_wp, RoadOption.CHANGELANELEFT))
            else:
                path.append((interpolated_wp, RoadOption.CHANGELANERIGHT))

        # Now drive in the target lane
        current_wp = target_lane_point
        distance = 0
        while distance < distance_other_lane:
            path.append((current_wp, RoadOption.LANEFOLLOW))
            if opposite_direction:
                next_wp_list = current_wp.previous(step_distance)
            else:
                next_wp_list = current_wp.next(step_distance)
            if not next_wp_list:
                break
            current_wp = next_wp_list[0]
            distance += step_distance

        # Finally, change back to the original lane
        original_lane_wp = None
        if opposite_direction:
            if direction == 'left':
                original_lane_wp = current_wp.get_left_lane()
            elif direction == 'right':
                original_lane_wp = current_wp.get_right_lane()
        else:
            if direction == 'left':
                original_lane_wp = current_wp.get_right_lane()
            elif direction == 'right':
                original_lane_wp = current_wp.get_left_lane()

        # If we can't change back, return the current path
        if not original_lane_wp:
            return path

        # Do a gradual lane change back
        lane_change_points = int(lane_change_distance / step_distance)
        lane_transition_step = step_distance * 2
        for i in range(lane_change_points):
            # Interpolate between current lane and original lane
            ratio = float(i + 1) / lane_change_points

            # Get the next points in each lane
            if opposite_direction:
                next_target_lane_point = current_wp.previous(lane_transition_step * (i + 1))[0]
                next_original_lane_point = original_lane_wp.next(lane_transition_step * (i + 1))[0]
            else:
                next_target_lane_point = current_wp.next(lane_transition_step * (i + 1))[0]
                next_original_lane_point = original_lane_wp.next(lane_transition_step * (i + 1))[0]

            # Interpolate the location
            x = next_target_lane_point.transform.location.x * (
                        1 - ratio) + next_original_lane_point.transform.location.x * ratio
            y = next_target_lane_point.transform.location.y * (
                        1 - ratio) + next_original_lane_point.transform.location.y * ratio
            z = next_target_lane_point.transform.location.z * (
                        1 - ratio) + next_original_lane_point.transform.location.z * ratio

            # Create an intermediate point
            interpolated_loc = carla.Location(x, y, z)

            # Find the waypoint on the road at this location
            interpolated_wp = self._map.get_waypoint(interpolated_loc, project_to_road=True)

            # Add to path with appropriate RoadOption
            if direction == 'left':
                path.append((interpolated_wp,
                             RoadOption.CHANGELANERIGHT if not opposite_direction else RoadOption.CHANGELANELEFT))
            else:
                path.append((interpolated_wp,
                             RoadOption.CHANGELANELEFT if not opposite_direction else RoadOption.CHANGELANERIGHT))

        # Drive a bit in the original lane to complete the maneuver
        current_wp = next_original_lane_point
        distance = 0
        while distance < distance_same_lane / 2:  # Shorter distance to wrap up
            path.append((current_wp, RoadOption.LANEFOLLOW))
            next_wp_list = current_wp.next(step_distance)
            if not next_wp_list:
                break
            current_wp = next_wp_list[0]
            distance += step_distance

        next_wp_list = current_wp.next(step_distance)
        if not next_wp_list:
            next_wp_list = current_wp.next(step_distance/2)

        current_wp = next_wp_list[0]
        path.append((current_wp, RoadOption.LANEFOLLOW))

        return path
