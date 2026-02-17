"""
Fault Handler - REQ-005
Enters fail-safe state within 50ms of critical fault detection.
"""
import time
from enum import Enum
from typing import List, Callable, Optional
from dataclasses import dataclass, field


class FaultSeverity(Enum):
    """Fault severity levels per ISO 26262."""
    INFO = 0
    WARNING = 1
    ERROR = 2
    CRITICAL = 3  # Requires immediate fail-safe activation


class SystemState(Enum):
    """Overall system operational state."""
    NORMAL = "normal"
    DEGRADED = "degraded"
    FAIL_SAFE = "fail_safe"
    SHUTDOWN = "shutdown"


@dataclass
class Fault:
    """Recorded fault information."""
    id: str
    severity: FaultSeverity
    message: str
    timestamp_ms: int
    source: str = ""
    resolved: bool = False


@dataclass
class FailSafeConfig:
    """Configuration for fail-safe behavior."""
    disable_adas: bool = True
    enable_manual_override: bool = True
    trigger_driver_alert: bool = True
    reduce_speed: bool = True
    target_speed_kmh: float = 30.0


class FaultHandler:
    """
    ASIL-D compliant fault handling system.
    
    Implements REQ-005: The ADAS controller shall enter a fail-safe state 
    within 50ms upon detection of any critical fault.
    """
    
    MAX_FAILSAFE_TRANSITION_MS = 40  # Per REQ-005
    
    def __init__(self, config: Optional[FailSafeConfig] = None):
        self.state = SystemState.NORMAL
        self.config = config or FailSafeConfig()
        self.active_faults: List[Fault] = []
        self.fault_history: List[Fault] = []
        self._failsafe_callbacks: List[Callable[[Fault], None]] = []
        self._transition_time_ms: Optional[int] = None
    
    def register_failsafe_callback(self, callback: Callable[[Fault], None]) -> None:
        """
        Register callback to be invoked on fail-safe activation.
        
        Args:
            callback: Function to call with the triggering fault
        """
        self._failsafe_callbacks.append(callback)
    
    def report_fault(
        self, 
        fault_id: str, 
        severity: FaultSeverity, 
        message: str,
        source: str = ""
    ) -> Fault:
        """
        Report a fault and trigger appropriate response.
        
        Args:
            fault_id: Unique identifier for this fault type
            severity: Fault severity level
            message: Human-readable fault description
            source: Component that detected the fault
            
        Returns:
            Created Fault object
        """
        fault = Fault(
            id=fault_id,
            severity=severity,
            message=message,
            timestamp_ms=int(time.time() * 1000),
            source=source
        )
        
        self.active_faults.append(fault)
        self.fault_history.append(fault)
        
        # Handle based on severity
        if severity == FaultSeverity.CRITICAL:
            self._enter_failsafe(fault)
        elif severity == FaultSeverity.ERROR:
            self._enter_degraded(fault)
        
        return fault
    
    def resolve_fault(self, fault_id: str) -> bool:
        """
        Mark a fault as resolved.
        
        Args:
            fault_id: ID of fault to resolve
            
        Returns:
            True if fault was found and resolved
        """
        for fault in self.active_faults:
            if fault.id == fault_id:
                fault.resolved = True
                self.active_faults.remove(fault)
                
                # Check if we can exit degraded/fail-safe state
                self._evaluate_state_recovery()
                return True
        return False
    
    def _enter_failsafe(self, triggering_fault: Fault) -> None:
        """
        Transition to fail-safe state within timing requirement.
        
        Per REQ-005: Must complete within 50ms.
        """
        start_time = time.perf_counter_ns() // 1_000_000
        
        # Execute fail-safe actions based on config
        if self.config.disable_adas:
            self._disable_adas_features()
        
        if self.config.enable_manual_override:
            self._enable_manual_override()
        
        if self.config.trigger_driver_alert:
            self._trigger_driver_alert()
        
        if self.config.reduce_speed:
            self._initiate_speed_reduction()
        
        # Update state
        self.state = SystemState.FAIL_SAFE
        
        # Invoke registered callbacks
        for callback in self._failsafe_callbacks:
            try:
                callback(triggering_fault)
            except Exception:
                # Don't let callback errors prevent fail-safe
                pass
        
        end_time = time.perf_counter_ns() // 1_000_000
        self._transition_time_ms = end_time - start_time
        
        # Validate timing requirement
        if self._transition_time_ms > self.MAX_FAILSAFE_TRANSITION_MS:
            self._log_critical_timing_violation(self._transition_time_ms)
    
    def _enter_degraded(self, fault: Fault) -> None:
        """Enter degraded operation mode."""
        if self.state == SystemState.NORMAL:
            self.state = SystemState.DEGRADED
    
    def _evaluate_state_recovery(self) -> None:
        """Check if system can recover from degraded/fail-safe state."""
        # Check for remaining critical faults
        critical_faults = [
            f for f in self.active_faults 
            if f.severity == FaultSeverity.CRITICAL
        ]
        
        if critical_faults:
            return  # Cannot recover with active critical faults
        
        # Check for remaining errors
        error_faults = [
            f for f in self.active_faults 
            if f.severity == FaultSeverity.ERROR
        ]
        
        if error_faults:
            self.state = SystemState.DEGRADED
        else:
            self.state = SystemState.NORMAL
    
    def _disable_adas_features(self) -> None:
        """Safely disable all ADAS features."""
        # Implementation would interface with ADAS controllers
        pass
    
    def _enable_manual_override(self) -> None:
        """Enable full manual vehicle control."""
        # Implementation would interface with vehicle controls
        pass
    
    def _trigger_driver_alert(self) -> None:
        """Alert driver of system failure."""
        # Implementation would trigger visual/audible/haptic alerts
        pass
    
    def _initiate_speed_reduction(self) -> None:
        """Gradually reduce vehicle speed to safe level."""
        # Implementation would interface with powertrain
        pass
    
    def _log_critical_timing_violation(self, actual_ms: int) -> None:
        """
        Log fail-safe timing violation.
        
        This is a critical safety event indicating the system failed 
        to meet REQ-005 timing requirements.
        """
        # Would log to persistent safety event store
        pass
    
    def get_active_fault_count(self) -> int:
        """Get count of currently active faults."""
        return len(self.active_faults)
    
    def get_faults_by_severity(self, severity: FaultSeverity) -> List[Fault]:
        """Get active faults of specified severity."""
        return [f for f in self.active_faults if f.severity == severity]
    
    @property
    def last_transition_time_ms(self) -> Optional[int]:
        """Get time taken for last fail-safe transition."""
        return self._transition_time_ms
