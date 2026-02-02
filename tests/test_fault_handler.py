"""
Tests for Fault Handler - REQ-005
Validates 50ms fail-safe transition requirement.
"""
import pytest
import time
from src.safety.fault_handler import (
    FaultHandler, 
    FaultSeverity, 
    SystemState,
    FailSafeConfig
)


class TestFaultHandler:
    """Test suite for REQ-005 compliance."""
    
    @pytest.fixture
    def handler(self):
        """Create fresh fault handler instance."""
        return FaultHandler()
    
    @pytest.fixture
    def custom_config_handler(self):
        """Create handler with custom config."""
        config = FailSafeConfig(
            disable_adas=True,
            enable_manual_override=True,
            trigger_driver_alert=True,
            reduce_speed=False  # Disabled for testing
        )
        return FaultHandler(config=config)
    
    def test_initial_state_is_normal(self, handler):
        """Handler should start in normal state."""
        assert handler.state == SystemState.NORMAL
        assert handler.get_active_fault_count() == 0
    
    def test_failsafe_transition_timing(self, handler):
        """
        REQ-005: Fail-safe state within 50ms.
        
        This test validates the core timing requirement.
        """
        start = time.perf_counter_ns()
        
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Sensor failure detected"
        )
        
        end = time.perf_counter_ns()
        transition_time_ms = (end - start) / 1_000_000
        
        assert handler.state == SystemState.FAIL_SAFE
        assert transition_time_ms < 50, \
            f"Transition time {transition_time_ms:.2f}ms exceeds 50ms limit"
    
    def test_critical_fault_triggers_failsafe(self, handler):
        """Critical fault should trigger fail-safe state."""
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical sensor failure"
        )
        
        assert handler.state == SystemState.FAIL_SAFE
    
    def test_error_fault_triggers_degraded(self, handler):
        """Error fault should trigger degraded state."""
        handler.report_fault(
            fault_id="ERROR_001",
            severity=FaultSeverity.ERROR,
            message="Non-critical sensor issue"
        )
        
        assert handler.state == SystemState.DEGRADED
    
    def test_warning_keeps_normal_state(self, handler):
        """Warning fault should not change state."""
        handler.report_fault(
            fault_id="WARN_001",
            severity=FaultSeverity.WARNING,
            message="Minor issue detected"
        )
        
        assert handler.state == SystemState.NORMAL
    
    def test_info_keeps_normal_state(self, handler):
        """Info fault should not change state."""
        handler.report_fault(
            fault_id="INFO_001",
            severity=FaultSeverity.INFO,
            message="System information"
        )
        
        assert handler.state == SystemState.NORMAL
    
    def test_fault_is_recorded(self, handler):
        """Reported faults should be recorded."""
        fault = handler.report_fault(
            fault_id="TEST_001",
            severity=FaultSeverity.WARNING,
            message="Test fault",
            source="test_module"
        )
        
        assert handler.get_active_fault_count() == 1
        assert fault.id == "TEST_001"
        assert fault.source == "test_module"
        assert fault.resolved is False
    
    def test_fault_resolution(self, handler):
        """Resolved faults should be removed from active list."""
        handler.report_fault(
            fault_id="TEST_001",
            severity=FaultSeverity.WARNING,
            message="Test fault"
        )
        assert handler.get_active_fault_count() == 1
        
        result = handler.resolve_fault("TEST_001")
        
        assert result is True
        assert handler.get_active_fault_count() == 0
    
    def test_resolve_nonexistent_fault(self, handler):
        """Resolving non-existent fault returns False."""
        result = handler.resolve_fault("NONEXISTENT")
        
        assert result is False
    
    def test_state_recovery_after_error_resolution(self, handler):
        """State should return to normal after all errors resolved."""
        handler.report_fault(
            fault_id="ERROR_001",
            severity=FaultSeverity.ERROR,
            message="Error"
        )
        assert handler.state == SystemState.DEGRADED
        
        handler.resolve_fault("ERROR_001")
        
        assert handler.state == SystemState.NORMAL
    
    def test_no_recovery_with_critical_fault_active(self, handler):
        """Cannot recover while critical fault is active."""
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical"
        )
        handler.report_fault(
            fault_id="ERROR_001",
            severity=FaultSeverity.ERROR,
            message="Error"
        )
        
        # Resolve error but not critical
        handler.resolve_fault("ERROR_001")
        
        assert handler.state == SystemState.FAIL_SAFE
    
    def test_failsafe_callback_invoked(self, handler):
        """Registered callbacks should be invoked on fail-safe."""
        callback_data = {"called": False, "fault": None}
        
        def test_callback(fault):
            callback_data["called"] = True
            callback_data["fault"] = fault
        
        handler.register_failsafe_callback(test_callback)
        
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical failure"
        )
        
        assert callback_data["called"] is True
        assert callback_data["fault"].id == "CRITICAL_001"
    
    def test_multiple_callbacks(self, handler):
        """Multiple callbacks should all be invoked."""
        call_count = {"count": 0}
        
        def callback1(fault):
            call_count["count"] += 1
        
        def callback2(fault):
            call_count["count"] += 1
        
        handler.register_failsafe_callback(callback1)
        handler.register_failsafe_callback(callback2)
        
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical"
        )
        
        assert call_count["count"] == 2
    
    def test_callback_error_does_not_prevent_failsafe(self, handler):
        """Callback errors should not prevent fail-safe transition."""
        def bad_callback(fault):
            raise RuntimeError("Callback error")
        
        handler.register_failsafe_callback(bad_callback)
        
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical"
        )
        
        # Should still enter fail-safe despite callback error
        assert handler.state == SystemState.FAIL_SAFE
    
    def test_get_faults_by_severity(self, handler):
        """Can filter faults by severity."""
        handler.report_fault("WARN_001", FaultSeverity.WARNING, "Warn 1")
        handler.report_fault("WARN_002", FaultSeverity.WARNING, "Warn 2")
        handler.report_fault("ERR_001", FaultSeverity.ERROR, "Error 1")
        
        warnings = handler.get_faults_by_severity(FaultSeverity.WARNING)
        errors = handler.get_faults_by_severity(FaultSeverity.ERROR)
        
        assert len(warnings) == 2
        assert len(errors) == 1
    
    def test_fault_history_preserved(self, handler):
        """Fault history should be preserved even after resolution."""
        handler.report_fault("TEST_001", FaultSeverity.WARNING, "Test")
        handler.resolve_fault("TEST_001")
        
        assert len(handler.fault_history) == 1
        assert handler.get_active_fault_count() == 0
    
    def test_transition_time_recorded(self, handler):
        """Fail-safe transition time should be recorded."""
        handler.report_fault(
            fault_id="CRITICAL_001",
            severity=FaultSeverity.CRITICAL,
            message="Critical"
        )
        
        assert handler.last_transition_time_ms is not None
        assert handler.last_transition_time_ms >= 0
    
    @pytest.mark.parametrize("severity,expected_state", [
        (FaultSeverity.INFO, SystemState.NORMAL),
        (FaultSeverity.WARNING, SystemState.NORMAL),
        (FaultSeverity.ERROR, SystemState.DEGRADED),
        (FaultSeverity.CRITICAL, SystemState.FAIL_SAFE),
    ])
    def test_severity_state_mapping(self, handler, severity, expected_state):
        """Each severity level maps to correct state."""
        handler.report_fault(
            fault_id="TEST_001",
            severity=severity,
            message="Test fault"
        )
        
        assert handler.state == expected_state
