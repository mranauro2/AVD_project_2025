from enum import Enum, auto
from local_planner import LocalPlanner
import carla
from misc import get_speed
import os
from datetime import datetime

class JoinManager:
    """
    It manages the logic of crossing intersections by regulating the speed
    and waiting for the intersection to be free before starting.
    """

    class State(Enum):
        IDLE = auto()
        WAIT = auto()
        CROSSING = auto()
    
    LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs')
    LOG_FILE = os.path.join(LOG_DIR, 'Join_log.txt')
    
    def __init__(self, vehicle, world, map_inst, local_planner):
        """Initialize with references to the vehicle, world, map, and local planner"""
        self._vehicle = vehicle
        self._world = world
        self._map = map_inst
        self._local_planner:LocalPlanner = local_planner
        
        # Configuration parameters
        self._distance_check = 25.0  # meters to start checking for junctions
        self._min_distance = 30.0    # meters minimum safe distance
        
        # State variables
        self._state = self.State.IDLE
        self._current_join = None
        self._into_intersection = False
        self._ego_path = None
        
        with open(self.LOG_FILE, "w") as f:
            f.write("")
    
    def _log_event(self, event, message):
        """Log an event with timestamp to the log file"""
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
        log_line = f"[{now}] [{event}] {message}\n"
        log_line = f"[{event}] {message} ({self._vehicle.get_location()})\n"
        with open(self.LOG_FILE, "a") as f:
            f.write(log_line)
    
    def is_in_junction(self, vehicle: carla.Actor, distance: float):
        """
        Checks if there is a junction (crossroad) within a certain distance in front of the specified vehicle.
            :param vechile (carla.Actor): specified vehicle
            :param distance (float):
            :return bool: If a junction is found
        """
        found, _, _ = self.check_join(vehicle, distance)
        return found

    def check_join(self, vehicle: carla.Actor, distance: float):
        """
        Checks if there is a junction (crossroad) within a certain distance in front of the specified vehicle.
            :param vechile (carla.Actor): specified vehicle
            :param distance (float):
            :return tuple[bool, float, carla.Waypoint]: (True, distance, waypoint) if a junction is found, otherwise (False, inf, None).
        """
        vehicle_loc = vehicle.get_location()
        vehicle_wp = self._map.get_waypoint(vehicle_loc)
        for i in range(1, int(distance)+1):
            next_waypoints = vehicle_wp.next(i)
            for wp in next_waypoints:
                if wp.is_junction:
                    self._current_join = wp
                    distance = vehicle_loc.distance( wp.transform.location )
                    return True, distance, wp
        return False, float('inf'), None
    
    def run_cross_step(self, debug: bool = False):
        """
        Main method that manages the intersection crossing logic.
        It changes state according to the current situation (approaching, waiting, crossing) and adjusts the vehicle speed accordingly.
        """
        
        # Rallenta all'avvicinarsi dell'intersezione
        if self._state == self.State.IDLE:
            status, distance_to_join, _ = self.check_join(self._vehicle, self._distance_check)
            if status:
                if distance_to_join <= 25.0:
                    self._local_planner.set_speed(15.0)
                if distance_to_join <= 15.0:
                    self._local_planner.set_speed(10.0)
                if distance_to_join <= 10.0:
                    self._local_planner.set_speed(0.0)
                    self._state = self.State.WAIT
                    self._ego_path = self._get_ego_path()
                if distance_to_join <= 25.0:
                    self._log_event("State.IDLE", f"Diminuisco la velocità a {'0' if distance_to_join<=10 else ('10' if distance_to_join<=15 else '15')}km/h")
                return self._local_planner.run_step(debug=debug)

        # Attende che tutti i veicoli nelle strade dell'intersezione siano fermi
        elif self._state == self.State.WAIT:
            # Verifico se i veicoli che stanno approcciando l'incrocio ci mettono del tempo oppure sono fermi
            # In questo caso posso iniziare l'attraversamento dell'incrocio
            self._log_event("State.WAIT", "Controllo se arriva qualcuno")
            still_wait = False
            vehicle_road_list = self._get_vehicles()
            for vehicle,distance in vehicle_road_list:
                vel = get_speed(vehicle)/3.6
                if vel < 0.5:
                    continue
                remaining_time = distance / vel
                if remaining_time > 2:
                    still_wait = True
                    self._log_event("State.WAIT", f"<{vehicle.type_id}> ci mette {remaining_time}sec ad arrivare all'incrocio")
                    break
            
            if not still_wait:
                self._log_event("State.WAIT", "Non arriva alcun veicolo dalle intersezioni")
            
            if not self._is_junction_free():
                still_wait = True
            else:
                self._log_event("State.WAIT", "Non c'è alcun veicolo nella intersezione")
            
            if still_wait:
                self._local_planner.set_speed(0.0)
                return self._local_planner.run_step(debug=debug)
            else:
                self._state = self.State.CROSSING
                self._local_planner.set_speed(10.0)
                return self._local_planner.run_step(debug=debug)

        # Inizia l'attraversamento dell'incrocio
        elif self._state == self.State.CROSSING:
            
            color = carla.Color(100, 0, 255)
            for i,wp in enumerate(self._ego_path):
                # Disegna un punto per ogni waypoint
                self._world.debug.draw_point(
                    wp.transform.location + carla.Location(z=0.5),
                    size=0.1,
                    color=color,
                    life_time=2.0
                )

                # Disegna una linea tra i waypoint consecutivi
                if i < len(self._ego_path) - 1:
                    next_wp = self._ego_path[i + 1]
                    self._world.debug.draw_line(
                        wp.transform.location + carla.Location(z=0.5),
                        next_wp.transform.location + carla.Location(z=0.5),
                        thickness=0.1,
                        color=color,
                        life_time=2.0
                    )
            
            self._world.debug.draw_point(
                self._ego_path[-1].transform.location + carla.Location(z=0.5),
                size=0.1,
                color=carla.Color(100, 0, 255),
                life_time=2.0
            )
            
            current_waypoint = self._map.get_waypoint(self._vehicle.get_location())
            if (self._into_intersection) and (not current_waypoint.is_junction):
                self._log_event("State.CROSSING", "Incrocio terminato")
                self._state = self.State.IDLE
                self._current_join = None
                self._into_intersection = False
                self._ego_path = None
                return None
            
            if (not self._into_intersection) and (current_waypoint.is_junction):
                self._into_intersection = True
            
            new_velocity = 15.0
            
            # Cerco di non schiantarmi con i veicoli già all'interno dell'incrocio
            vehicle_join_list = self._get_junction_vehicles()
            ego_loc = self._vehicle.get_location()
            for vehicle in vehicle_join_list:
                vehicle_loc = vehicle.get_location()
                distance = ego_loc.distance(vehicle_loc)
                self._log_event("State.CROSSING", f"[{self._direction(vehicle)}] La distanza dal veicolo <{vehicle.type_id}> è {distance}m")
                if self._is_opposite_direction(vehicle):
                    self._log_event("State.CROSSING", f"Non considero <{vehicle.type_id}>, è nella direzione opposta")
                    continue
                if (distance < 6.5):
                    if (0 < get_speed(vehicle) < 0.1):
                        new_velocity = min(new_velocity, 5.0)
                    else:
                        new_velocity = min(new_velocity, 0.0)
                        break
                elif distance < 10:
                    new_velocity = min(new_velocity, 10.0)
                    break
            
            # Cerco di non schiantarmi con i veicoli/pedoni nella corsia di destinazione
            destination_wp = self._ego_path[-1]
            distance_end_from_vehicle = self._distance_from(destination_wp, max_distance=20)
            if (distance_end_from_vehicle is not None):
                ego_distance_from_end = ego_loc.distance(destination_wp.transform.location)
                total_distance = ego_distance_from_end + distance_end_from_vehicle
                self._log_event("State.CROSSING", f"Distanza dall'incricio {ego_distance_from_end}m // Distanza dall'attore {distance_end_from_vehicle}m // Totale {total_distance}m")
                if total_distance < 7:
                    new_velocity = min(new_velocity, 0.0)
                elif total_distance < 10:
                    new_velocity = min(new_velocity, 5.0)
            
            if new_velocity==15.0:
                self._log_event("State.CROSSING", "Nessun ostacolo trovato, velocità corretta")
                
            self._local_planner.set_speed(new_velocity)
            return self._local_planner.run_step(debug=debug)
        
        return None
    
    def _is_opposite_direction(self, other_vehicle: carla.Actor) -> bool:
        """
        Checks if the ego vehicle and another vehicle are moving in opposite directions. Uses the dot product of their forward vectors: if close to -1, they're going in opposite directions.
            :param other_vehicle (carla.Actor): The other vehicle to check
            :return bool: True if vehicles are going in opposite directions, False otherwise
        """
        # Get forward vectors from transforms
        ego_forward = self._vehicle.get_transform().get_forward_vector()
        other_forward = other_vehicle.get_transform().get_forward_vector()
        
        # Calculate dot product between vectors
        # Vectors pointing in opposite directions will have dot product close to -1
        dot_product = (ego_forward.x * other_forward.x + ego_forward.y * other_forward.y + ego_forward.z * other_forward.z)
        
        # Consider vehicles going in opposite directions (allows for some deviation from exactly opposite)
        return dot_product < -0.7

    def _direction(self, other_vehicle: carla.Actor) -> bool:
        """
        Checks if the ego vehicle and another vehicle are moving in opposite directions. Uses the dot product of their forward vectors: if close to -1, they're going in opposite directions.
            :param other_vehicle (carla.Actor): The other vehicle to check
            :return bool: True if vehicles are going in opposite directions, False otherwise
        """
        # Get forward vectors from transforms
        ego_forward = self._vehicle.get_transform().get_forward_vector()
        other_forward = other_vehicle.get_transform().get_forward_vector()
        
        # Calculate dot product between vectors
        # Vectors pointing in opposite directions will have dot product close to -1
        dot_product = (ego_forward.x * other_forward.x + ego_forward.y * other_forward.y + ego_forward.z * other_forward.z)
        
        # Consider vehicles going in opposite directions (allows for some deviation from exactly opposite)
        return dot_product
    
    def _is_junction_free(self):
        """
        Checks whether the currently considered intersection is free of other vehicles.
            :return state (bool): True if there are no other vehicles in the intersection, False otherwise
        """
        junction_vehicles = self._get_junction_vehicles()
        return len(junction_vehicles)==0
    
    def _get_junction_vehicles(self):
        """
            :return list[carla.Actor]: list of vehicles into the current junction
        """
        filtered_vehicles = []
        vehicle_list = self._world.get_actors().filter("*vehicle*")
        junction = self._current_join.get_junction()
        
        for vehicle in vehicle_list:
            if vehicle.id == self._vehicle.id:
                continue
            vehicle_wp = self._map.get_waypoint( vehicle.get_location( ))
            if vehicle_wp.is_junction and (vehicle_wp.get_junction().id == junction.id):
                filtered_vehicles.append(vehicle)
        
        return filtered_vehicles
    
    def _get_vehicles(self):
        """
            :return list[tuple[carla.Actor, float]]: list of tuples (vehicle, distance) for all vehicles approaching the same intersection as the ego vehicle, filtering out those on the same road and lane.
        """
        junction = self._current_join.get_junction()
        
        # Lista di tutti i veicoli che vanno verso la stessa intersezione
        vehicles = self._world.get_actors().filter("*vehicle*")
        vehicle_list = []
        for v in vehicles:
            status, distance, v_join_wp = self.check_join(v, distance=self._min_distance)
            if not status:
                continue
            if v_join_wp.get_junction().id == junction.id:
                vehicle_list.append((v_join_wp, v, distance))
        
        # Filtro per rimuovere più veicoli sulla stessa strada e su quella di ego
        seen_combinations = set()
        filtered_list = []
        for waypoint,vehicle,distance in sorted(vehicle_list, key=lambda x: x[2]):
            road_id = waypoint.road_id
            lane_id = waypoint.lane_id
            
            combination = (road_id, lane_id)
            
            if combination not in seen_combinations:
                seen_combinations.add(combination)
                if vehicle.id != self._vehicle.id:
                    filtered_list.append((vehicle, distance-5))
        
        return filtered_list

    def _get_ego_path(self):
        """Returns the path of the ego vehicle until the end of the intersection"""
        path = []
        plan = self._local_planner.get_plan()
        curr_wp = self._map.get_waypoint(self._vehicle.get_location())
        
        self._log_event("State.IDLE", f"Creazione di ego_path. Mi trovo all'interno dell'incrocio? {curr_wp.is_junction}")
        
        # Costruzione del path quando mi trovo già all'interno dell'incrocio
        tmp_path = []
        if curr_wp.is_junction:
            consecutive_non_junction = 0
            for wp, _ in plan:
                if wp.is_junction:
                    if len(tmp_path)==0:
                        path.extend(tmp_path)
                    path.append(wp)
                    consecutive_non_junction = 0
                    tmp_path = []
                else:
                    consecutive_non_junction += 1
                    tmp_path.append(wp)
                    if consecutive_non_junction >= 10:
                        path.append(tmp_path[0])
                        self._log_event("State.IDLE", f"Dopo {len(path)} waypoints sono fuori dall'intersezione (3 consecutivi non junction)")
                        break
        
        # Costruzione del path quando mi trovo fuori dall'incrocio
        else:
            inside_junction = False
            consecutive_non_junction = 0
            for wp, _ in plan:
                # Entranto nell'intersezione
                if (not inside_junction) and (wp.is_junction) and (wp.get_junction().id == self._current_join.get_junction().id):
                    inside_junction = True
                    self._log_event("State.IDLE", f"Dopo {len(path)} waypoints sono entrato nell'intersezione")
                
                # Aggiunta waypoint se sono dentro l'incrocio
                if inside_junction:
                    if wp.is_junction:
                        if len(tmp_path)==0:
                            path.extend(tmp_path)
                        path.append(wp)
                        consecutive_non_junction = 0
                        tmp_path = []
                    else:
                        consecutive_non_junction += 1
                        tmp_path.append(wp)
                        if consecutive_non_junction >= 10:
                            path.append(tmp_path[0])
                            self._log_event("State.IDLE", f"Dopo {len(path)} waypoints sono uscito dall'intersezione (3 consecutivi non junction)")
                            break
        
        return path
    
    def _distance_from(self, waypoint:carla.Waypoint, max_distance:float=10.0):
        """
            :param waypoint (carla.Waypoint): Waypoint from calculate the distance. Uses its road_id and lane_id
            :param max_distance (float): Distance max to check
            :return distance (float): Distance from the first obstacle/pedestrian, or None
        """
        vehicles = self._world.get_actors().filter("*vehicle*")
        pedestrians = self._world.get_actors().filter("walker.pedestrian*")
        dist = float('inf')
        location = waypoint.transform.location
        
        for vehicle in vehicles:
            if vehicle.id == self._vehicle.id:
                continue    
            vehicle_loc = vehicle.get_location()
            vehicle_waypoint = self._map.get_waypoint(vehicle_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if (vehicle_waypoint.road_id == waypoint.road_id) and (vehicle_waypoint.lane_id == waypoint.lane_id):
                vehicle_distance = location.distance(vehicle_loc)
                if vehicle_distance < dist:
                    dist = vehicle_distance
        
        for pedestrian in pedestrians:
            pedestrian_loc = pedestrian.get_location()
            pedestrian_waypoint = self._map.get_waypoint(pedestrian_loc, project_to_road=True, lane_type=carla.LaneType.Driving)
            if (pedestrian_waypoint.road_id == waypoint.road_id) and (pedestrian_waypoint.lane_id == waypoint.lane_id):
                pedestrian_distance = location.distance(pedestrian_loc)
                if pedestrian_distance < dist:
                    dist = pedestrian_distance
        
        if dist < max_distance:
            return dist
        else:
            return None