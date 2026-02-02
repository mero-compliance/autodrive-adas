"""
Tests for Emergency Braking System - REQ-002
Validates 150ms response time requirement.
"""
import pytest
import time
from src.adas.emergency_brake import EmergencyBrakeController, ObstacleDetection


class TestEmergencyBrakeController:
    """Test suite for REQ-002 compliance."""
    
    @pytest.fixture
    def controller(self):
        """Create fresh controller instance."""
        return EmergencyBrakeController()
    
    @pytest.fixture
    def critical_obstacle(self):
        """Create obstacle requiring emergency braking."""
        return ObstacleDetection(
            distance_m=10.0,
            velocity_mps=15.0,  # ~54 km/h closing speed
            timestamp_ms=1000,
            confidence=0.99
        )
    
    @pytest.fixture
    def safe_obstacle(self):
        """Create obstacle at safe distance."""
        return ObstacleDetection(
            distance_m=100.0,
            velocity_mps=10.0,
            timestamp_ms=1000,
            confidence=0.99
        )
    
    def test_activation_timing(self, controller, critical_obstacle):
        """
        REQ-002: Emergency braking shall activate within 150ms.
        
        This test validates the core timing requirement.
        """
        start = time.perf_counter_ns()
        
        result = controller.evaluate_obstacle(critical_obstacle)
        
        end = time.perf_counter_ns()
        response_time_ms = (end - start) / 1_000_000
        
        assert result is True, "Emergency braking should activate"
        assert response_time_ms < 150, \
            f"Response time {response_time_ms:.2f}ms exceeds 150ms limit"
    
    def test_activation_sets_brake_force(self, controller, critical_obstacle):
        """Verify brake force is applied when activated."""
        assert controller.brake_force == 0.0
        
        controller.evaluate_obstacle(critical_obstacle)
        
        assert controller.brake_force == 1.0, "Should apply maximum brake force"
    
    def test_activation_sets_active_flag(self, controller, critical_obstacle):
        """Verify is_active flag is set on activation."""
        assert controller.is_active is False
        
        controller.evaluate_obstacle(critical_obstacle)
        
        assert controller.is_active is True
    
    def test_no_activation_low_confidence(self, controller):
        """Should not activate on low-confidence detections."""
        low_conf_obstacle = ObstacleDetection(
            distance_m=10.0,
            velocity_mps=15.0,
            timestamp_ms=1000,
            confidence=0.5  # Below 0.95 threshold
        )
        
        result = controller.evaluate_obstacle(low_conf_obstacle)
        
        assert result is False, "Should not activate on low confidence"
        assert controller.is_active is False
        assert controller.brake_force == 0.0
    
    def test_no_activation_safe_distance(self, controller, safe_obstacle):
        """Should not activate when collision is not imminent."""
        result = controller.evaluate_obstacle(safe_obstacle)
        
        assert result is False, "Should not activate at safe distance"
        assert controller.is_active is False
    
    def test_no_activation_stationary_object(self, controller):
        """Should not activate for stationary objects (velocity = 0)."""
        stationary = ObstacleDetection(
            distance_m=10.0,
            velocity_mps=0.0,
            timestamp_ms=1000,
            confidence=0.99
        )
        
        result = controller.evaluate_obstacle(stationary)
        
        assert result is False
    
    def test_no_activation_receding_object(self, controller):
        """Should not activate for objects moving away."""
        receding = ObstacleDetection(
            distance_m=10.0,
            velocity_mps=-5.0,  # Moving away
            timestamp_ms=1000,
            confidence=0.99
        )
        
        result = controller.evaluate_obstacle(receding)
        
        assert result is False
    
    @pytest.mark.parametrize("distance,velocity,should_brake", [
        (5.0, 20.0, True),   # 250ms TTC - critical
        (50.0, 10.0, False), # 5000ms TTC - safe
        (10.0, 15.0, True),  # 666ms TTC - critical
        (30.0, 5.0, False),  # 6000ms TTC - safe
        (3.0, 30.0, True),   # 100ms TTC - critical
        (20.0, 8.0, False),  # 2500ms TTC - safe
    ])
    def test_ttc_thresholds(self, controller, distance, velocity, should_brake):
        """Validate time-to-collision decision thresholds."""
        obstacle = ObstacleDetection(
            distance_m=distance,
            velocity_mps=velocity,
            timestamp_ms=1000,
            confidence=0.99
        )
        
        result = controller.evaluate_obstacle(obstacle)
        
        assert result == should_brake, \
            f"TTC={(distance/velocity)*1000:.0f}ms: expected brake={should_brake}"
    
    def test_release_braking(self, controller, critical_obstacle):
        """Verify braking can be released."""
        controller.evaluate_obstacle(critical_obstacle)
        assert controller.is_active is True
        
        controller.release()
        
        assert controller.is_active is False
        assert controller.brake_force == 0.0
    
    def test_multiple_activations(self, controller):
        """Verify controller handles multiple sequential activations."""
        obstacle1 = ObstacleDetection(
            distance_m=10.0, velocity_mps=15.0, 
            timestamp_ms=1000, confidence=0.99
        )
        obstacle2 = ObstacleDetection(
            distance_m=8.0, velocity_mps=20.0, 
            timestamp_ms=2000, confidence=0.99
        )
        
        result1 = controller.evaluate_obstacle(obstacle1)
        result2 = controller.evaluate_obstacle(obstacle2)
        
        assert result1 is True
        assert result2 is True
        assert controller.last_activation_time == 2000
    
    def test_confidence_boundary(self, controller):
        """Test behavior at exact confidence threshold."""
        # Exactly at threshold - should activate
        at_threshold = ObstacleDetection(
            distance_m=10.0, velocity_mps=15.0,
            timestamp_ms=1000, confidence=0.95
        )
        
        # Just below threshold - should not activate
        below_threshold = ObstacleDetection(
            distance_m=10.0, velocity_mps=15.0,
            timestamp_ms=1000, confidence=0.9499
        )
        
        controller_at = EmergencyBrakeController()
        controller_below = EmergencyBrakeController()
        
        assert controller_at.evaluate_obstacle(at_threshold) is True
        assert controller_below.evaluate_obstacle(below_threshold) is False
