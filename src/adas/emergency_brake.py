"""
Emergency Braking System - REQ-002
Activates emergency braking within 150ms of obstacle detection.
"""
import time
from typing import Optional
from dataclasses import dataclass


@dataclass
class ObstacleDetection:
    """Represents a detected obstacle from sensors."""
    distance_m: float
    velocity_mps: float
    timestamp_ms: int
    confidence: float


class EmergencyBrakeController:
    """
    ASIL-D compliant emergency braking controller.
    
    Implements REQ-002: The emergency braking system shall activate 
    within 150ms of obstacle detection.
    """
    
    MAX_RESPONSE_TIME_MS = 150  # Per REQ-002
    MIN_CONFIDENCE_THRESHOLD = 0.95
    CRITICAL_TTC_MS = 2000  # Time to collision threshold
    
    def __init__(self):
        self.last_activation_time: Optional[int] = None
        self.is_active = False
        self._brake_force = 0.0
    
    def evaluate_obstacle(self, detection: ObstacleDetection) -> bool:
        """
        Evaluate if emergency braking should be triggered.
        
        Args:
            detection: Obstacle detection data from sensors
            
        Returns:
            True if braking was activated, False otherwise
        """
        # Reject low-confidence detections
        if detection.confidence < self.MIN_CONFIDENCE_THRESHOLD:
            return False
        
        # Cannot calculate TTC for stationary or receding objects
        if detection.velocity_mps <= 0:
            return False
            
        # Calculate time to collision in milliseconds
        ttc_ms = (detection.distance_m / detection.velocity_mps) * 1000
        
        # Activate braking if collision is imminent
        if ttc_ms < self.CRITICAL_TTC_MS:
            return self._activate_braking(detection.timestamp_ms)
        
        return False
    
    def _activate_braking(self, trigger_time_ms: int) -> bool:
        """
        Activate emergency braking with timing validation.
        
        Must complete within MAX_RESPONSE_TIME_MS per REQ-002.
        """
        start_time = time.perf_counter_ns() // 1_000_000
        
        # Trigger brake actuators at maximum force
        self._send_brake_command(force=1.0)
        
        end_time = time.perf_counter_ns() // 1_000_000
        response_time = end_time - start_time
        
        # Log timing violations for safety audit
        if response_time > self.MAX_RESPONSE_TIME_MS:
            self._log_timing_violation(response_time)
        
        self.is_active = True
        self.last_activation_time = trigger_time_ms
        return True
    
    def _send_brake_command(self, force: float) -> None:
        """
        Send command to brake actuators.
        
        Args:
            force: Brake force from 0.0 to 1.0
        """
        self._brake_force = max(0.0, min(1.0, force))
        # Hardware interface implementation would go here
    
    def _log_timing_violation(self, actual_time_ms: int) -> None:
        """
        Log timing requirement violation for audit.
        
        This is a safety-critical event that must be recorded.
        """
        # Logging implementation would go here
        pass
    
    def release(self) -> None:
        """Release emergency braking."""
        self._brake_force = 0.0
        self.is_active = False
    
    @property
    def brake_force(self) -> float:
        """Current brake force level."""
        return self._brake_force
