"""
Lane Departure Warning - REQ-006
Alerts driver within 500ms of unintentional lane crossing.

NOTE: This module is missing test coverage (intentional for demo).
"""
import time
from typing import Optional, Tuple
from dataclasses import dataclass
from enum import Enum


class LanePosition(Enum):
    """Vehicle position relative to lane."""
    CENTERED = "centered"
    LEFT_OF_CENTER = "left"
    RIGHT_OF_CENTER = "right"
    CROSSING_LEFT = "crossing_left"
    CROSSING_RIGHT = "crossing_right"
    OUT_OF_LANE = "out_of_lane"


class AlertType(Enum):
    """Types of driver alerts."""
    NONE = "none"
    VISUAL = "visual"
    AUDIBLE = "audible"
    HAPTIC = "haptic"
    COMBINED = "combined"


@dataclass
class LaneData:
    """Lane detection data from cameras."""
    left_line_offset_m: float  # Distance to left lane line
    right_line_offset_m: float  # Distance to right lane line
    lane_width_m: float
    confidence: float
    heading_angle_deg: float  # Vehicle heading relative to lane


@dataclass
class DriverInput:
    """Driver input state."""
    turn_signal_active: bool
    steering_input: bool  # True if driver is actively steering
    hands_on_wheel: bool


class LaneDepartureWarning:
    """
    ASIL-B compliant lane departure warning system.
    
    Implements REQ-006: The lane departure warning shall alert the driver 
    within 500ms of unintentional lane crossing.
    """
    
    MAX_ALERT_TIME_MS = 500  # Per REQ-006
    DEPARTURE_THRESHOLD_M = 0.3  # Distance from line to trigger warning
    MIN_CONFIDENCE = 0.85
    MIN_SPEED_KMH = 60.0  # Only active above this speed
    
    def __init__(self):
        self.is_enabled = True
        self.current_alert = AlertType.NONE
        self._last_alert_time: Optional[int] = None
        self._departure_detected_time: Optional[int] = None
    
    def update(
        self, 
        lane_data: LaneData, 
        driver_input: DriverInput,
        speed_kmh: float
    ) -> AlertType:
        """
        Process lane data and determine if alert is needed.
        
        Args:
            lane_data: Current lane detection data
            driver_input: Driver input state
            speed_kmh: Current vehicle speed
            
        Returns:
            Type of alert to issue
        """
        if not self.is_enabled or speed_kmh < self.MIN_SPEED_KMH:
            self.current_alert = AlertType.NONE
            return AlertType.NONE
        
        # Check lane detection confidence
        if lane_data.confidence < self.MIN_CONFIDENCE:
            self.current_alert = AlertType.NONE
            return AlertType.NONE
        
        # Determine lane position
        position = self._determine_position(lane_data)
        
        # Check if departure is occurring
        is_departing = position in (
            LanePosition.CROSSING_LEFT, 
            LanePosition.CROSSING_RIGHT
        )
        
        if is_departing:
            # Check if departure is intentional
            if self._is_intentional_departure(driver_input, position):
                self.current_alert = AlertType.NONE
                self._departure_detected_time = None
                return AlertType.NONE
            
            # Unintentional departure - issue alert
            return self._issue_alert()
        else:
            self.current_alert = AlertType.NONE
            self._departure_detected_time = None
            return AlertType.NONE
    
    def _determine_position(self, lane_data: LaneData) -> LanePosition:
        """Determine vehicle position relative to lane."""
        center_offset = (lane_data.right_line_offset_m - lane_data.left_line_offset_m) / 2
        
        # Check if crossing lane lines
        if lane_data.left_line_offset_m < self.DEPARTURE_THRESHOLD_M:
            if lane_data.heading_angle_deg < -2.0:
                return LanePosition.CROSSING_LEFT
            return LanePosition.LEFT_OF_CENTER
        
        if lane_data.right_line_offset_m < self.DEPARTURE_THRESHOLD_M:
            if lane_data.heading_angle_deg > 2.0:
                return LanePosition.CROSSING_RIGHT
            return LanePosition.RIGHT_OF_CENTER
        
        if abs(center_offset) < 0.2:
            return LanePosition.CENTERED
        elif center_offset < 0:
            return LanePosition.LEFT_OF_CENTER
        else:
            return LanePosition.RIGHT_OF_CENTER
    
    def _is_intentional_departure(
        self, 
        driver_input: DriverInput, 
        position: LanePosition
    ) -> bool:
        """Check if lane departure appears intentional."""
        # Turn signal indicates intentional lane change
        if driver_input.turn_signal_active:
            return True
        
        # Active steering suggests intentional maneuver
        if driver_input.steering_input:
            return True
        
        return False
    
    def _issue_alert(self) -> AlertType:
        """
        Issue lane departure alert within timing requirement.
        
        Per REQ-006: Must alert within 500ms.
        """
        current_time = int(time.time() * 1000)
        
        if self._departure_detected_time is None:
            self._departure_detected_time = current_time
        
        # Calculate time since departure detected
        elapsed_ms = current_time - self._departure_detected_time
        
        # Issue combined alert for urgency
        self.current_alert = AlertType.COMBINED
        self._last_alert_time = current_time
        
        # Validate timing requirement
        if elapsed_ms > self.MAX_ALERT_TIME_MS:
            self._log_timing_violation(elapsed_ms)
        
        return self.current_alert
    
    def _log_timing_violation(self, actual_time_ms: int) -> None:
        """Log timing requirement violation."""
        # Logging implementation would go here
        pass
    
    def enable(self) -> None:
        """Enable lane departure warning."""
        self.is_enabled = True
    
    def disable(self) -> None:
        """Disable lane departure warning."""
        self.is_enabled = False
        self.current_alert = AlertType.NONE
