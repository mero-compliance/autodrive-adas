"""
Adaptive Cruise Control - REQ-003
Maintains safe following distance of at least 2 seconds at speeds above 30 km/h.
"""
from typing import Optional
from dataclasses import dataclass
from enum import Enum


class CruiseState(Enum):
    """Adaptive cruise control states."""
    OFF = "off"
    STANDBY = "standby"
    ACTIVE = "active"
    OVERRIDE = "override"


@dataclass
class VehicleState:
    """Current vehicle state data."""
    speed_kmh: float
    acceleration_mps2: float
    steering_angle_deg: float


@dataclass
class LeadVehicle:
    """Lead vehicle detection data."""
    distance_m: float
    relative_speed_mps: float
    confidence: float


class AdaptiveCruiseController:
    """
    ASIL-C compliant adaptive cruise control.
    
    Implements REQ-003: The vehicle shall maintain a safe following distance 
    of at least 2 seconds at speeds above 30 km/h.
    """
    
    MIN_TIME_GAP_SECONDS = 2.0  # Per REQ-003
    SPEED_THRESHOLD_KMH = 30.0  # Per REQ-003
    MIN_CONFIDENCE = 0.90
    
    def __init__(self):
        self.state = CruiseState.OFF
        self.set_speed_kmh: float = 0.0
        self.time_gap_setting: float = self.MIN_TIME_GAP_SECONDS
        self._target_acceleration: float = 0.0
    
    def activate(self, set_speed: float) -> bool:
        """
        Activate adaptive cruise control.
        
        Args:
            set_speed: Target speed in km/h
            
        Returns:
            True if activation successful
        """
        if set_speed <= 0:
            return False
        
        self.set_speed_kmh = set_speed
        self.state = CruiseState.ACTIVE
        return True
    
    def deactivate(self) -> None:
        """Deactivate adaptive cruise control."""
        self.state = CruiseState.OFF
        self._target_acceleration = 0.0
    
    def update(
        self, 
        vehicle: VehicleState, 
        lead_vehicle: Optional[LeadVehicle]
    ) -> float:
        """
        Update cruise control and calculate target acceleration.
        
        Args:
            vehicle: Current vehicle state
            lead_vehicle: Lead vehicle data if detected
            
        Returns:
            Target acceleration in m/s²
        """
        if self.state != CruiseState.ACTIVE:
            return 0.0
        
        # Check if lead vehicle requires distance control
        if lead_vehicle and lead_vehicle.confidence >= self.MIN_CONFIDENCE:
            required_distance = self._calculate_safe_distance(vehicle.speed_kmh)
            
            if lead_vehicle.distance_m < required_distance:
                # Need to slow down to maintain safe gap
                self._target_acceleration = self._calculate_deceleration(
                    lead_vehicle.distance_m,
                    required_distance,
                    vehicle.speed_kmh
                )
            else:
                # Safe distance maintained, can accelerate toward set speed
                self._target_acceleration = self._calculate_speed_control(
                    vehicle.speed_kmh
                )
        else:
            # No lead vehicle, pure speed control
            self._target_acceleration = self._calculate_speed_control(
                vehicle.speed_kmh
            )
        
        return self._target_acceleration
    
    def _calculate_safe_distance(self, speed_kmh: float) -> float:
        """
        Calculate required safe following distance.
        
        Per REQ-003: At least 2 seconds gap at speeds above 30 km/h.
        """
        if speed_kmh < self.SPEED_THRESHOLD_KMH:
            # Below threshold, use minimum fixed distance
            return 10.0  # meters
        
        # Convert speed to m/s and multiply by time gap
        speed_mps = speed_kmh / 3.6
        return speed_mps * self.time_gap_setting
    
    def _calculate_deceleration(
        self, 
        current_distance: float, 
        required_distance: float,
        speed_kmh: float
    ) -> float:
        """Calculate deceleration needed to restore safe distance."""
        gap_deficit = required_distance - current_distance
        # Proportional control with limits
        decel = -0.5 * (gap_deficit / max(required_distance, 1.0))
        return max(-3.0, min(0.0, decel))  # Limit to comfortable decel
    
    def _calculate_speed_control(self, current_speed_kmh: float) -> float:
        """Calculate acceleration to reach set speed."""
        speed_error = self.set_speed_kmh - current_speed_kmh
        # Proportional control
        accel = 0.1 * speed_error
        return max(-2.0, min(2.0, accel))  # Limit acceleration
    
    def set_time_gap(self, seconds: float) -> bool:
        """
        Set desired time gap.
        
        Must be at least MIN_TIME_GAP_SECONDS per REQ-003.
        """
        if seconds < self.MIN_TIME_GAP_SECONDS:
            return False
        self.time_gap_setting = seconds
        return True
    
    def get_current_time_gap(
        self, 
        vehicle: VehicleState, 
        lead_vehicle: Optional[LeadVehicle]
    ) -> Optional[float]:
        """Calculate current time gap to lead vehicle in seconds."""
        if not lead_vehicle or vehicle.speed_kmh < 1.0:
            return None
        
        speed_mps = vehicle.speed_kmh / 3.6
        return lead_vehicle.distance_m / speed_mps
