# Copyright (c) # Copyright (c) 2018-2020 CVC.
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.


""" This module implements an agent that roams around a track following random
waypoints and avoiding other vehicles. The agent also responds to traffic lights,
traffic signs, and has different possible configurations. """
import math
import random
import numpy as np
import carla
from basic_agent import BasicAgent
from local_planner import RoadOption
from behavior_types import Cautious, Aggressive, Normal

from misc import get_speed, positive, is_within_distance, compute_distance
from overtake_manager import OvertakeManager
from stop_manager import StopManager
from join_manager import JoinManager
from traffic_light_manager import TrafficLightManager



BICYCLE_LIST = ["vehicle.bh.crossbike", "vehicle.diamondback.century",
                                    "vehicle.gazelle.omafiets"]

class BehaviorAgent(BasicAgent):
    """
    BehaviorAgent implements an agent that navigates scenes to reach a given
    target destination, by computing the shortest possible path to it.
    This agent can correctly follow traffic signs, speed limitations,
    traffic lights, while also taking into account nearby vehicles. Lane changing
    decisions can be taken by analyzing the surrounding environment such as tailgating avoidance.
    Adding to these are possible behaviors, the agent can also keep safety distance
    from a car in front of it by tracking the instantaneous time to collision
    and keeping it in a certain range. Finally, different sets of behaviors
    are encoded in the agent, from cautious to a more aggressive ones.
    """

    def __init__(self, vehicle, behavior='normal', opt_dict={}, map_inst=None, grp_inst=None):
        """
        Constructor method.

            :param vehicle: actor to apply to local planner logic onto
            :param behavior: type of agent to apply
        """

        super().__init__(vehicle, opt_dict=opt_dict, map_inst=map_inst, grp_inst=grp_inst)
        self._look_ahead_steps = 0

        # Vehicle information
        self._speed = 0
        self._speed_limit = 0
        self._direction = None
        self._incoming_direction = None
        self._incoming_waypoint = None
        self._min_speed = 5
        self._behavior = None
        self._sampling_resolution = 4.5
        self._overtaking_bicycle = False
        # Parameters for agent behavior
        if behavior == 'cautious':
            self._behavior = Cautious()

        elif behavior == 'normal':
            self._behavior = Normal()

        elif behavior == 'aggressive':
            self._behavior = Aggressive()

        # Initialize the OvertakeManager after the local planner has been set up in the parent class
        self._overtake_manager = OvertakeManager(self._vehicle, self._world, self._map, self._local_planner)
        self._original_route = None  # Salva la route originale
        self._is_overtaking = False  # Flag per sapere se siamo in sorpasso
        
        self._stop_manager = StopManager(self._vehicle, self._world, self._map, self._local_planner)
        self._traffic_light_manager = TrafficLightManager(self._vehicle, self._world, self._map, self._local_planner)
        self._join_manager = JoinManager(self._vehicle, self._world, self._map, self._local_planner)

    def _update_information(self):
        """
        This method updates the information regarding the ego
        vehicle based on the surrounding world.
        """
        self._speed = get_speed(self._vehicle)
        self._speed_limit = self._vehicle.get_speed_limit()
        self._local_planner.set_speed(self._speed_limit)
        self._direction = self._local_planner.target_road_option
        if self._direction is None:
            self._direction = RoadOption.LANEFOLLOW

        self._look_ahead_steps = int((self._speed_limit) / 10)

        self._incoming_waypoint, self._incoming_direction = self._local_planner.get_incoming_waypoint_and_direction(
            steps=self._look_ahead_steps)
        if self._incoming_direction is None:
            self._incoming_direction = RoadOption.LANEFOLLOW

    def _log_event(self, event, message, debug=False):
        """Log an event with timestamp to the log file"""
        if debug:
            print(f"[{event}] {message}")

    def _tailgating(self, waypoint, vehicle_list):
        """
        This method is in charge of tailgating behaviors.

            :param location: current location of the agent
            :param waypoint: current waypoint of the agent
            :param vehicle_list: list of all the nearby vehicles
        """

        left_turn = waypoint.left_lane_marking.lane_change
        right_turn = waypoint.right_lane_marking.lane_change

        left_wpt = waypoint.get_left_lane()
        right_wpt = waypoint.get_right_lane()

        behind_vehicle_state, behind_vehicle, _ = self._vehicle_obstacle_detected(vehicle_list, max(
            self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=180, low_angle_th=160)
        if behind_vehicle_state and self._speed < get_speed(behind_vehicle):
            if (right_turn == carla.LaneChange.Right or right_turn ==
                    carla.LaneChange.Both) and waypoint.lane_id * right_wpt.lane_id > 0 and right_wpt.lane_type == carla.LaneType.Driving:
                new_vehicle_state, _, _ = self._vehicle_obstacle_detected(vehicle_list, max(
                    self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=180, lane_offset=1)
                if not new_vehicle_state:
                    print("Tailgating, moving to the right!")
                    end_waypoint = self._local_planner.target_waypoint
                    self._behavior.tailgate_counter = 200
                    self.set_destination(end_waypoint.transform.location,
                                         right_wpt.transform.location)
            elif left_turn == carla.LaneChange.Left and waypoint.lane_id * left_wpt.lane_id > 0 and left_wpt.lane_type == carla.LaneType.Driving:
                new_vehicle_state, _, _ = self._vehicle_obstacle_detected(vehicle_list, max(
                    self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=180, lane_offset=-1)
                if not new_vehicle_state:
                    print("Tailgating, moving to the left!")
                    end_waypoint = self._local_planner.target_waypoint
                    self._behavior.tailgate_counter = 200
                    self.set_destination(end_waypoint.transform.location,
                                         left_wpt.transform.location)

    def collision_and_car_avoid_manager(self, waypoint):
        """
        This module is in charge of warning in case of a collision
        and managing possible tailgating chances.

            :param location: current location of the agent
            :param waypoint: current waypoint of the agent
            :return vehicle_state: True if there is a vehicle nearby, False if not
            :return vehicle: nearby vehicle
            :return distance: distance to nearby vehicle
        """

        vehicle_list = self._world.get_actors().filter("*vehicle*")
        def dist(v): return v.get_location().distance(waypoint.transform.location)
        vehicle_list = [v for v in vehicle_list if dist(v) < 45 and v.id != self._vehicle.id]

        if self._direction == RoadOption.CHANGELANELEFT:
            vehicle_state, vehicle, distance = self._vehicle_obstacle_detected(
                vehicle_list, max(
                    self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=180, lane_offset=-1)
        elif self._direction == RoadOption.CHANGELANERIGHT:
            vehicle_state, vehicle, distance = self._vehicle_obstacle_detected(
                vehicle_list, max(
                    self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=180, lane_offset=1)
        else:
            vehicle_state, vehicle, distance = self._vehicle_obstacle_detected(
                vehicle_list, max(
                    self._behavior.min_proximity_threshold, self._speed_limit / 3), up_angle_th=30)

            # Check for tailgating
            if not vehicle_state and self._direction == RoadOption.LANEFOLLOW \
                    and not waypoint.is_junction and self._speed > 10 \
                    and self._behavior.tailgate_counter == 0:
                self._tailgating(waypoint, vehicle_list)

        return vehicle_state, vehicle, distance

    def pedestrian_avoid_manager(self, waypoint):
        """
        This module is in charge of warning in case of a collision
        with any pedestrian.

            :param location: current location of the agent
            :param waypoint: current waypoint of the agent
            :return vehicle_state: True if there is a walker nearby, False if not
            :return vehicle: nearby walker
            :return distance: distance to nearby walker
        """

        walker_list = self._world.get_actors().filter("*walker.pedestrian*")
        def dist(w): return w.get_location().distance(waypoint.transform.location)
        walker_list = [w for w in walker_list if dist(w) < 15]
        if not walker_list:
          return False, None, 991048
        if self._direction == RoadOption.CHANGELANELEFT:
            walker_state, walker, distance = self._vehicle_obstacle_detected(walker_list, max(
                self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=120, lane_offset=-1)
        elif self._direction == RoadOption.CHANGELANERIGHT:
            walker_state, walker, distance = self._vehicle_obstacle_detected(walker_list, max(
                self._behavior.min_proximity_threshold, self._speed_limit / 2), up_angle_th=120, lane_offset=1)
        else:
            walker_state, walker, distance = self._vehicle_obstacle_detected([w for w in walker_list if dist(w) < 10], max(
                self._behavior.min_proximity_threshold, self._speed_limit / 3), up_angle_th=60)

        return walker_state, walker, distance

    def car_following_manager(self, vehicle, distance, debug=False):
        """
        Module in charge of car-following behaviors when there's
        someone in front of us.

            :param vehicle: car to follow
            :param distance: distance from vehicle
            :param debug: boolean for debugging
            :return control: carla.VehicleControl
        """

        vehicle_speed = get_speed(vehicle)
        delta_v = max(1, (self._speed - vehicle_speed) / 3.6)
        ttc = distance / delta_v if delta_v != 0 else distance / np.nextafter(0., 1.)

        # Under safety time distance, slow down.
        if self._behavior.safety_time > ttc > 0.0:
            target_speed = min([
                positive(vehicle_speed - self._behavior.speed_decrease),
                self._behavior.max_speed,
                self._speed_limit - self._behavior.speed_lim_dist])
            self._local_planner.set_speed(target_speed)
            control = self._local_planner.run_step(debug=debug)

        # Actual safety distance area, try to follow the speed of the vehicle in front.
        elif 2 * self._behavior.safety_time > ttc >= self._behavior.safety_time:
            target_speed = min([
                max(self._min_speed, vehicle_speed),
                self._behavior.max_speed,
                self._speed_limit - self._behavior.speed_lim_dist])
            self._local_planner.set_speed(target_speed)
            control = self._local_planner.run_step(debug=debug)

        # Normal behavior.
        else:
            target_speed = min([
                self._behavior.max_speed,
                self._speed_limit - self._behavior.speed_lim_dist])
            self._local_planner.set_speed(target_speed)
            control = self._local_planner.run_step(debug=debug)

        return control
    
    def _check_ahead_car_velocity(self, waypoint, distance=50.0):
        """
        Check the velocity of the vehicle ahead of us
            :param waypoint (carla.Waypoint): current waypoint of the agent
            :param distance (float): min distance to check the ahead car
            :return car_ahead (carla.Actor): ahead vehicle; if None no car is ahead at the chosen distance
            :return stop (bool): if the vehicle is stopped
            :return distance (float): distance from the vehicle
            :return car_velocity (float): velocity of the vehicle
        """
        vehicle_list = self._world.get_actors().filter("*vehicle*")
        
        # Get ego vehicle transform and forward vector
        ego_transform = self._vehicle.get_transform()
        ego_loc = self._vehicle.get_location()
        ego_forward_vec = ego_transform.get_forward_vector()
        
        # Filter vehicles by distance
        nearby_vehicles = []
        for v in vehicle_list:
            if v.id != self._vehicle.id:  # Exclude ego vehicle
                v_loc = v.get_location()
                dist_to_v = ego_loc.distance(v_loc)
                
                if dist_to_v < distance:
                    # Check if vehicle is in same lane
                    v_waypoint = self._map.get_waypoint(v_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
                    ego_waypoint = waypoint
                    
                    # Check same road and lane
                    if (v_waypoint and ego_waypoint) and ((v_waypoint.road_id == ego_waypoint.road_id) and v_waypoint.lane_id == ego_waypoint.lane_id):
                        # Check if vehicle is ahead (using dot product)
                        to_vehicle_vec = v_loc - ego_loc
                        
                        # Normalize the vector
                        if to_vehicle_vec.length() > 0:  # Avoid division by zero
                            to_vehicle_vec = to_vehicle_vec / to_vehicle_vec.length()
                        
                        # Dot product to determine if vehicle is ahead
                        dot_product = ego_forward_vec.x * to_vehicle_vec.x + ego_forward_vec.y * to_vehicle_vec.y + ego_forward_vec.z * to_vehicle_vec.z
                        
                        if dot_product > 0:  # Vehicle is ahead
                            nearby_vehicles.append((v, dist_to_v))

        
        if len(nearby_vehicles)==0:
            return None, False, 0.0, 0.0
        
        # Find the closest vehicle that passed our lane check
        nearby_vehicles.sort(key=lambda x: x[1])  # Sort by distance
        ahead_vehicle, ahead_distance = nearby_vehicles[0]
        
        # Calculate velocity
        vehicle_velocity_3D = ahead_vehicle.get_velocity()
        vehicle_velocity = 3.6 * math.sqrt(vehicle_velocity_3D.x ** 2 + vehicle_velocity_3D.y ** 2 + vehicle_velocity_3D.z ** 2)
        
        return ahead_vehicle, (vehicle_velocity < 1), ahead_distance, vehicle_velocity

    def _check_static_obstacle(self, waypoint, distance=20):
        """
        This method checks if there is a static obstacle (traffic warning) in the way of the vehicle.

            :param waypoint: current waypoint of the agent
            :param distance: max distance to consider for obstacles (default 100m)
            :return: (True, distanza) se c'è un ostacolo statico, (False, 0.0) altrimenti
        """
        world = self._world
        static_types = [
            "*static.prop.trafficwarning"
        ]
        actors = []
        for t in static_types:
            actors.extend(world.get_actors().filter(t))

        ego_loc = self._vehicle.get_location()
        ego_wp = waypoint
        ego_transform = self._vehicle.get_transform()
        ego_forward_vec = ego_transform.get_forward_vector()

        for actor in actors:
            # Escludi il veicolo ego
            if hasattr(actor, 'id') and actor.id == self._vehicle.id:
                continue

            actor_loc = actor.get_location()
            # Controlla la distanza
            dist = ego_loc.distance(actor_loc)
            if dist > distance:
                continue

            # Controlla se l'attore è sulla stessa corsia
            actor_wp = self._map.get_waypoint(actor_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if actor_wp and actor_wp.road_id == ego_wp.road_id and actor_wp.lane_id == ego_wp.lane_id:
                to_actor = actor_loc - ego_loc
                if to_actor.length() > 0:
                    to_actor = to_actor / to_actor.length()
                    
                # Calcola il prodotto scalare per determinare se l'ostacolo è di fronte
                dot_product = ego_forward_vec.x * to_actor.x + ego_forward_vec.y * to_actor.y + ego_forward_vec.z * to_actor.z
                # Prodotto scalare positivo significa che l'ostacolo è di fronte
                if dot_product > 0:
                    return True, dist, actor

        return False, 0.0, None
    
    def _apply_overtake_logic(self, ego_vehicle_wp, debug=False, obstacle = None):
        """
        Handles the overtake logic, including route switching and restoration.
        Questo metodo si occupa solo di:
        1. Iniziare il sorpasso se non è ancora in corso
        2. Aggiornare lo stato del sorpasso se è già in corso
        3. Ripristinare la route originale al termine del sorpasso

            :param ego_vehicle_wp: current waypoint of the ego vehicle
            :param debug: boolean for debugging
            :return: control if overtake is active, else None
        """
        # Se non è iniziato alcun sorpasso, proviamo ad avviarlo
        if not self._is_overtaking:       
            # Controlla che non ho evvettuato un cambio di strada
            if self._direction == RoadOption.CHANGELANELEFT or self._direction == RoadOption.CHANGELANERIGHT:     
                self._log_event("ABORT OVERTAKE", "Direction change detected, aborting overtake")
                return None
            if ego_vehicle_wp.next(4.0)[0].road_id != ego_vehicle_wp.previous(4.0)[0].road_id:
                self._log_event("ABORT OVERTAKE", "Road change detected, aborting overtake")
                return None
            
            # Prima di avviare il sorpasso, salviamo la route originale
            self._original_route = list(self._local_planner.get_plan())
            
            # Avvia la procedura di sorpasso nel manager
            self._overtake_manager.start_overtake(obstacle=obstacle, is_static=True)
            self._is_overtaking = True
            self._log_event("START", "Initiating overtake for static obstacle")
            
            # Imposta la velocità appropriata per il sorpasso
            self._local_planner.set_speed(30.0)
            
            # Fai disegnare i waypoint se siamo in debug mode
            if debug:
                self._overtake_manager.draw_overtake_path(lifetime=1.0)
                
            return self._local_planner.run_step(debug=debug)

        # Se siamo già in fase di sorpasso, monitoriamo lo stato
        # Aggiorna lo stato del manager senza generare una nuova route
        overtake_state = self._overtake_manager.step(ego_vehicle_wp)
        
        # Visualizza la route ad ogni passo in debug mode
        if debug:
            self._overtake_manager.draw_overtake_path(lifetime=0.1)                                
        
        # Controllo se l'ostacolo davanti a me è un veicolo e se nel frattempo è ripartito; in questo caso abortisco il sorpasso
        obstacle = self._overtake_manager._obstacle_to_overtake
        if obstacle.type_id.find("vehicle") != -1:
            _, is_stopped, _, _ = self._check_ahead_car_velocity(ego_vehicle_wp)
            if not is_stopped:
                if self._overtake_manager.abort():
                    self._is_overtaking = False
                    return None
                
        if overtake_state == OvertakeManager.OVERTAKE:
            last_wp = None
            plan = self._local_planner.get_plan()
            if plan and len(plan) > 0:
                last_wp = plan[-1][0]  # L'ultimo waypoint della route attuale
            if last_wp:
                distance_to_last_wp = ego_vehicle_wp.transform.location.distance(last_wp.transform.location)
                if distance_to_last_wp < 15.0:
                    self._local_planner.set_speed(20.0)
                    print("Distance to last waypoint is less than 10m, slowing down to 10 km/h")
                    return self._local_planner.run_step(debug=debug)          
            
        # Se il sorpasso è completato, ripristina la route originale
        if overtake_state == OvertakeManager.COMPLETE:
            self._overtake_manager.step(ego_vehicle_wp)
            self._log_event("COMPLETE", "Overtake completed, restoring original route")
            # Ripristina la route originale
            if self._original_route:
                self._local_planner.set_global_plan(self._original_route)
            self._is_overtaking = False            
            return None
        if overtake_state == OvertakeManager.PREPARE:
            return None
        if overtake_state == OvertakeManager.RETURN_LANE:
            self._local_planner.set_speed(20.0)
            return self._local_planner.run_step(debug=debug)
        # Se siamo in fase di sorpasso, mantieni la velocità
        self._local_planner.set_speed(30.0)
        return self._local_planner.run_step(debug=debug)

    def bicycle_overtake(self, vehicle, ego_vehicle_wp):
        bicycle_loc = vehicle.get_location()
        ego_loc = self._vehicle.get_location()
        self._log_event('bicycle_detection', f'Bicycle location: {bicycle_loc} | Ego: {ego_loc}')

        ego_width = self._vehicle.bounding_box.extent.y
        offset = self._compute_offset(vehicle)
        lane_width = ego_vehicle_wp.lane_width
        has_opposite_vehicle, opposite_vehicle = self.check_lane(lane_offset=-1,
                                                                max_distance=2 * bicycle_loc.distance(
                                                                    ego_loc) + self._speed_limit)

        # Calcola spazio massimo disponibile per il sorpasso
        if has_opposite_vehicle:
            opposite_width = opposite_vehicle.bounding_box.extent.y
            space_to_opposite  = (lane_width - opposite_width) / 2
            space_for_ego  = (lane_width + ego_width) / 2
            delta = (space_to_opposite + space_for_ego) * 0.5  # margine di sicurezza
        else:
            delta = lane_width

        secure_offset = max(abs(offset), lane_width / 4 + .1)

        self._log_event('bicycle_metrics', f'lane width/4: {lane_width / 4}')
        self._log_event('bicycle_metrics', f'Offset: {offset}')
        self._log_event('bicycle_metrics', f"Secure offset: {secure_offset}")
        self._log_event('bicycle_metrics', f"Bicycle Width: {vehicle.bounding_box.extent.y}")
        self._log_event('bicycle_metrics',
                        f"Opposite vehicle: {opposite_vehicle} | There is an opposite: {has_opposite_vehicle}")
        self._log_event('bicycle_metrics', f"Maximum offset -> Delta: {delta}")

        # se siamo vicino a un incrocio lasciamo perdere il sorpasso
        if not self._join_manager.is_in_junction(self._vehicle, 20) and not self._overtaking_bicycle:
            if secure_offset < delta:
                self._log_event('action', "The requested offset is ok, I can overtake the bicycle")
                self._local_planner._vehicle_controller._lat_controller._offset = -abs(secure_offset)
                self._overtaking_bicycle = True
                return None
            else:
                self._log_event('action',
                                "The requested offset is too high, I have to stay in my lane and follow the bicycle")
                self._local_planner._vehicle_controller._lat_controller._offset = 0
                self._log_event('action', "-- FOLLOWING BICYCLE")
                return self.car_following_manager(vehicle, 10)
        return None
    
    def _check_cone(self, ego_vehicle_wp, distance=20):

        cone_list = self._world.get_actors().filter("*cone*")
        def dist(c): return c.get_location().distance(ego_vehicle_wp.transform.location)
        def in_other_lane(c):
            # Controlla se il cono è sulla stessa corsia del veicolo
            cone_wp = self._map.get_waypoint(c.get_location(), project_to_road=True, lane_type=carla.LaneType.Driving)
            return cone_wp and cone_wp.road_id == ego_vehicle_wp.road_id and cone_wp.lane_id != ego_vehicle_wp.lane_id
        
        cone_list = [c for c in cone_list if dist(c) < distance and in_other_lane(c)]
        if len(cone_list)==0:
            return False
        return True

    def run_step(self, debug=False):
        """
        Execute one step of navigation.

            :param debug: boolean for debugging
            :return control: carla.VehicleControl
        """
        self._update_information()

        control = None
        if self._behavior.tailgate_counter > 0:
            self._behavior.tailgate_counter -= 1

        ego_vehicle_loc = self._vehicle.get_location()
        ego_vehicle_wp = self._map.get_waypoint(ego_vehicle_loc)

        if not self._is_overtaking and not self._overtaking_bicycle:
            if self._check_cone(ego_vehicle_wp, distance=20):
                lane_width = ego_vehicle_wp.lane_width
                self._local_planner._vehicle_controller._lat_controller._offset = + abs(lane_width/4)+ .1
            else:
                self._local_planner._vehicle_controller._lat_controller._offset = 0
                
                

        # Se siamo già in fase di sorpasso, continuiamo con la logica di sorpasso
        if self._is_overtaking:
            control = self._apply_overtake_logic(ego_vehicle_wp, debug=debug)
            if control is not None:
                return control
            self._local_planner.set_speed(0.0)
            control = self._local_planner.run_step(debug=debug)
            return control

        # 0: Static obstacle check (traffic warning/cantiere)
        # Controlliamo gli ostacoli statici solo se non siamo già in fase di sorpasso
        static_obs, static_dist, obs = self._check_static_obstacle(ego_vehicle_wp, distance=50)
        if static_obs:              
            # Applica una logica graduale basata sulla distanza:
            if static_dist < 18.0 and not self._is_overtaking:
                print("Static obstacle detected at {:.2f}m.".format(static_dist))
                # A meno di 20 metri: fermati completamente
                self._local_planner.set_speed(0.0)
                control = self._local_planner.run_step(debug=debug)
                control.throttle = 0.0
                control.brake = 1.0
                
                # Prova ad avviare il sorpasso
                overtake_control = self._apply_overtake_logic(ego_vehicle_wp, debug=debug, obstacle = obs)
                if overtake_control is not None:
                    return overtake_control
                
                # Se il sorpasso non è possibile, rimani fermo
                return control
                
            elif static_dist < 35.0:
                # Tra 20 e 50 metri: rallenta a 15 km/h
                self._local_planner.set_speed(15.0)
                return self._local_planner.run_step(debug=debug)

        # 1: Red lights and stops behavior
        control, traffic_light = self._traffic_light_manager.check_traffic_light(debug=False)
        if control is not None:
            return control
            
        stop_affected, stop_distance = self._stop_manager.check_stop_sign(max_distance=self._stop_manager._max_distance, debug=False)
        control = self._stop_manager.handle_stop(stop_affected, stop_distance, ego_vehicle_wp)
        if control is not None:
            return control

        # 2.1: Pedestrian avoidance behaviors
        walker_state, walker, w_distance = self.pedestrian_avoid_manager(ego_vehicle_wp)
        if walker_state:
            print(f"Pedestrian detected at {w_distance:.2f}m.")
            distance = w_distance - max(walker.bounding_box.extent.y, walker.bounding_box.extent.x) - max(self._vehicle.bounding_box.extent.y, self._vehicle.bounding_box.extent.x)
            if distance < self._behavior.braking_distance:
                print(f"Performing emergency stop due to pedestrian at {distance:.2f}m.")
                return self.emergency_stop()

        # 2.2: Car following behaviors
        vehicle, vehicle_stop_state, distance, vehicle_velocity = self._check_ahead_car_velocity(ego_vehicle_wp, distance=max(3*get_speed(self._vehicle)/3.6, 15))

        # la bicicletta è stata superata
        if (vehicle is None or vehicle.type_id not in BICYCLE_LIST) and self._overtaking_bicycle:
            self._overtaking_bicycle = False
            self._local_planner._vehicle_controller._lat_controller._offset = 0
            self._log_event('SORPASSO BICI', f'TERMINATO')

        if vehicle is not None:
            is_bicycle = vehicle.type_id in BICYCLE_LIST

            if is_bicycle:
                self._log_event('BICI', 'RILEVATA')
                vehicle_forward_vector = vehicle.get_transform().get_forward_vector()
                ego_forward_vector = self._vehicle.get_transform().get_forward_vector()
                dot_product = ego_forward_vector.x * vehicle_forward_vector.x + ego_forward_vector.y * vehicle_forward_vector.y + ego_forward_vector.z * vehicle_forward_vector.z

                # Verificare la direzione della bici se il prodotto scalare è >0.4 e non sto già superando una bici allora supera la bici
                if dot_product > 0.4 and not self._overtaking_bicycle:
                    self._log_event('BICI', f'RILEVATA IN STESSA DIREZIONE (dot={dot_product:.2f}). Tentativo sorpasso.')
                    control_from_bicycle_overtake = self.bicycle_overtake(vehicle, ego_vehicle_wp)
                    if control_from_bicycle_overtake: # bicycle_overtake ha deciso di seguire (restituisce un controllo)
                        return control_from_bicycle_overtake
                
                # se la bici non è nella direzione precedente non è parallela
                # allora si verifica che la distanza dalla bici se inferiore alla distanza di frenata di sicurezza, se no eseguire una frenata di emergenza
                elif not self._overtaking_bicycle and distance < self._behavior.braking_distance:
                    self._log_event('BICI', f'VICINA ({distance:.2f}m) E NON IN SORPASSO ATTIVO. FRENATA DI EMERGENZA. Dot product: {dot_product:.2f}')
                    return self.emergency_stop()
                

            # Se il veicolo non è una bici
            else: # vehicle is not a bicycle
                # 3.1 Se il veicolo è fermo allora controllare la distanza a cui ci troviamo se inferiore a 2 volte la distanza di frenata allora comincia ad applicare la logica di overtake
                if vehicle_stop_state and (distance < 2.0 * self._behavior.braking_distance):
                    is_joint_ahead, joint_distance, _ = self._join_manager.check_join(vehicle, distance=100)
                    if is_joint_ahead:
                        self._log_event("JOINT MANAGER", f"Joint detected at {joint_distance}, no overtake")
                    else:
                        #self._log_event('VEICOLO NON BICI', f'FERMO a {distance:.2f}m. Tentativo sorpasso.')
                        overtake_control = self._apply_overtake_logic(ego_vehicle_wp, debug=debug, obstacle=vehicle)
                        if overtake_control is not None:
                            return overtake_control
                        #self._log_event('VEICOLO NON BICI', f'FERMO, sorpasso non possibile/avviato. FRENATA DI EMERGENZA.')
                    return self.emergency_stop()

                # Se il veicolo non è fermo e la distanza è inferiore alla distanza di sicurezza di frenata e non stiamo superando una bicicletta eseguiamo una frenata di emergenza
                elif distance < self._behavior.braking_distance: # Veicolo non bicicletta, ed è vicino
                    if not self._overtaking_bicycle: # E NON stiamo attualmente sorpassando una bicicletta
                        self._log_event('VEICOLO NON BICI', f'VICINO ({distance:.2f}m) e non sto superando una bici. FRENATA DI EMERGENZA.')
                        return self.emergency_stop()
                    else:
                        # Vicino a un veicolo non bicicletta, ma sto sorpassando una bicicletta. Priorità al sorpasso bici.
                        self._log_event('VEICOLO NON BICI', f'VICINO ({distance:.2f}m), MA STO SUPERANDO UNA BICI. Continuo sorpasso bici.')
                        pass

            # Logica di car following / aggiustamento velocità
            # Questo blocco viene eseguito se:
            # - è presente un veicolo
            # - nessuna azione specifica (frenata d'emergenza, sorpasso che restituisce un controllo) è stata eseguita sopra
            # - E self._overtaking_bicycle è False (non stiamo applicando un offset per sorpasso bici)
            if not self._overtaking_bicycle:
                self._log_event('CAR_FOLLOWING', f'Veicolo ({vehicle.type_id}) rilevato a {distance:.2f}m. Non in sorpasso bici. Adattamento velocità.')
                
                distance_for_speed_calc = distance - self._behavior.braking_distance
                new_velocity = self._local_planner._target_speed * (1 - math.exp(-0.1 * max(0, distance_for_speed_calc)))

                target_speed_final = max(
                    min(self._speed_limit, new_velocity, vehicle_velocity * 1.5), 
                    self._min_speed 
                )
                self._local_planner.set_speed(target_speed_final)
                control = self._local_planner.run_step(debug=debug)
                return control

        # 3: Intersection behavior
        control = self._join_manager.run_cross_step(debug=debug)
        if control:
            return control

        # 4: Normal behavior
        else:
            target_speed = min([
                self._behavior.max_speed,
                self._speed_limit - self._behavior.speed_lim_dist])
            self._local_planner.set_speed(target_speed)
            control = self._local_planner.run_step(debug=debug)
            return control

    def emergency_stop(self):
        """
        Overwrites the throttle a brake values of a control to perform an emergency stop.
        The steering is kept the same to avoid going out of the lane when stopping during turns

            :param speed (carl.VehicleControl): control to be modified
        """
        control = carla.VehicleControl()
        control.throttle = 0.0
        control.brake = self._max_brake
        control.hand_brake = False
        return control


  
    def _compute_offset(self, vehicle):
        """
        Calcola l'offset laterale tra il veicolo ego e un altro veicolo.
        L'offset laterale rappresenta la distanza minima tra i bordi laterali dei due veicoli.

        Args:
            vehicle: Il veicolo con cui calcolare l'offset laterale.
        Returns:
            float: L'offset laterale calcolato.
                   - Valore positivo: i veicoli sono separati (la distanza in metri)
                   - Valore zero o negativo: sovrapposizione o contatto tra i veicoli
        """
        # Ottieni posizioni e dimensioni
        ego_loc = self._vehicle.get_location()
        vehicle_loc = vehicle.get_location()
        ego_half_width = self._vehicle.bounding_box.extent.y / 2
        vehicle_half_width = vehicle.bounding_box.extent.y / 2

        # Ottieni il vettore di direzione del veicolo ego
        ego_wp = self._map.get_waypoint(ego_loc)
        ego_forward = ego_wp.transform.get_forward_vector()

        self._log_event('vehicle_metrics', f'VERSOR x: {ego_forward.x}\ty: {ego_forward.y}')
        self._log_event('vehicle_metrics', f'POSITION x: {ego_loc.x}\ty: {ego_loc.y}')

        # La direzione principale del veicolo determina quale asse considerare come "laterale"
        if abs(ego_forward.x) > abs(ego_forward.y):
            # Movimento principale lungo l'asse X, quindi l'offset laterale è lungo Y
            lateral_distance = abs(ego_loc.y - vehicle_loc.y)
            combined_half_width = ego_half_width + vehicle_half_width
            return lateral_distance - combined_half_width
        else:
            # Movimento principale lungo l'asse Y, quindi l'offset laterale è lungo X
            lateral_distance = abs(ego_loc.x - vehicle_loc.x)
            combined_half_width = ego_half_width + vehicle_half_width
            return lateral_distance - combined_half_width

    def check_lane(self, vehicle_list=None, max_distance=20, lane_offset=0, filter='*vehicle*'):
        """
        Verifica la presenza di veicoli nella corsia opposta a quella del veicolo ego,
        entro una distanza massima e un settore angolare specificato.

        Args:
            vehicle_list (Optional[list[carla.Actor]]): Lista opzionale di attori veicolo
                da controllare. Se `None`, vengono recuperati tutti gli attori che
                corrispondono al parametro `filter` dal mondo di simulazione.
            max_distance (float): Distanza massima (in metri) entro cui considerare
                un veicolo nella corsia opposta come rilevante. Default: `20`.
            lane_offset (int): Determina il settore angolare per il controllo:
                - `-1`: controlla i veicoli di fronte al veicolo ego nella corsia opposta
                  (angoli tra 0° e 90° rispetto alla direzione frontale).
                  Utile per rilevare traffico in arrivo.
                - `0` o `1`: controlla i veicoli dietro al veicolo ego nella corsia opposta
                  (angoli tra 270° e 360° [-90° e 0°]).
            filter (str): Stringa di filtro per selezionare veicoli di una specifica categoria.
                Default: '*vehicle*'

        Returns:
            Tuple[bool, Optional[carla.Actor]]:
                - `bool`: `True` se è stato trovato un veicolo rilevante nella corsia opposta
                  entro la distanza e l'angolo specificati, `False` altrimenti.
                - `Optional[carla.Actor]`: L'oggetto veicolo trovato, o `None` se nessun
                  veicolo rilevante è stato individuato.
        """
        # Recupera informazioni sul veicolo ego
        ego_transform = self._vehicle.get_transform()
        ego_location = ego_transform.location
        ego_wpt = self._map.get_waypoint(ego_location)

        # Se non è stata fornita una lista di veicoli, recupera tutti i veicoli dal mondo
        if not vehicle_list:
            vehicle_list = self._world.get_actors().filter(filter)

        # Filtra solo i veicoli che si trovano nella corsia opposta
        # (il lane_id nella corsia opposta ha segno contrario)
        opposite_lane_vehicles = [
            v for v in vehicle_list
            if v.id != self._vehicle.id and  # Escludi il veicolo ego
               self._map.get_waypoint(v.get_location()).lane_id == -ego_wpt.lane_id
        ]

        # Ordina i veicoli per distanza (dal più vicino al più lontano)
        opposite_lane_vehicles.sort(key=lambda v: v.get_location().distance(ego_location))

        # Calcola posizione frontale del veicolo ego (per calcoli di distanza)
        ego_front_location = ego_location + carla.Location(
            x=self._vehicle.bounding_box.extent.x * ego_transform.get_forward_vector().x,
            y=self._vehicle.bounding_box.extent.x * ego_transform.get_forward_vector().y,
            z=self._vehicle.bounding_box.extent.x * ego_transform.get_forward_vector().z
        )
        ego_front_transform = carla.Transform(ego_front_location, ego_transform.rotation)

        # Imposta il settore angolare in base al parametro lane_offset
        if lane_offset == -1:
            # Controlla veicoli di fronte (0°-90°)
            angle_range = [0.0, 90.0]
        else:
            # Controlla veicoli dietro (270°-360°)
            angle_range = [270.0, 360.0]

        # Controlla ogni veicolo nella corsia opposta
        for target_vehicle in opposite_lane_vehicles:
            target_transform = target_vehicle.get_transform()
            target_extent = target_vehicle.bounding_box.extent.x
            target_forward_vector = target_transform.get_forward_vector()

            # Calcola la posizione rilevante del veicolo target in base al contesto
            if lane_offset == -1:
                # Per veicoli in arrivo, considera la parte frontale del veicolo target
                # (la parte che incontreremmo prima in caso di collisione)
                target_relevant_location = target_transform.location + carla.Location(
                    x=target_extent * target_forward_vector.x,
                    y=target_extent * target_forward_vector.y,
                    z=target_extent * target_forward_vector.z
                )
            else:
                # Per veicoli che ci seguono, considera la posizione centrale del veicolo target
                # (più rilevante per valutare la distanza laterale)
                target_relevant_location = target_transform.location

            target_relevant_transform = carla.Transform(target_relevant_location, target_transform.rotation)

            # Verifica se il veicolo target è entro la distanza e l'angolo specificati
            if is_within_distance(target_relevant_transform, ego_front_transform, max_distance, angle_range):
                return True, target_vehicle

        # Nessun veicolo rilevante trovato
        return False, None
