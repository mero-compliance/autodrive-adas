"""
Tests for Adaptive Cruise Control - REQ-003
Validates 2-second following distance requirement.
"""
import pytest
from src.adas.adaptive_cruise import (
    AdaptiveCruiseController, 
    CruiseState,
    VehicleState, 
    LeadVehicle
)


class TestAdaptiveCruiseController:
    """Test suite for REQ-003 compliance."""
    
    @pytest.fixture
    def controller(self):
        """Create fresh controller instance."""
        return AdaptiveCruiseController()
    
    @pytest.fixture
    def vehicle_60kmh(self):
        """Vehicle traveling at 60 km/h."""
        return VehicleState(
            speed_kmh=60.0,
            acceleration_mps2=0.0,
            steering_angle_deg=0.0
        )
    
    @pytest.fixture
    def vehicle_100kmh(self):
        """Vehicle traveling at 100 km/h."""
        return VehicleState(
            speed_kmh=100.0,
            acceleration_mps2=0.0,
            steering_angle_deg=0.0
        )
    
    def test_activation(self, controller):
        """Verify cruise control can be activated."""
        result = controller.activate(set_speed=100.0)
        
        assert result is True
        assert controller.state == CruiseState.ACTIVE
        assert controller.set_speed_kmh == 100.0
    
    def test_activation_rejects_zero_speed(self, controller):
        """Should reject activation with zero speed."""
        result = controller.activate(set_speed=0.0)
        
        assert result is False
        assert controller.state == CruiseState.OFF
    
    def test_deactivation(self, controller):
        """Verify cruise control can be deactivated."""
        controller.activate(set_speed=100.0)
        
        controller.deactivate()
        
        assert controller.state == CruiseState.OFF
    
    def test_minimum_time_gap_requirement(self, controller):
        """
        REQ-003: Minimum 2-second following distance.
        
        Validates the core safety requirement.
        """
        assert controller.MIN_TIME_GAP_SECONDS == 2.0
        assert controller.time_gap_setting >= 2.0
    
    def test_safe_distance_at_60kmh(self, controller, vehicle_60kmh):
        """
        REQ-003: At 60 km/h (16.67 m/s), safe distance = 33.3m.
        """
        controller.activate(set_speed=60.0)
        
        # 60 km/h = 16.67 m/s, * 2 seconds = 33.33m
        expected_distance = (60.0 / 3.6) * 2.0
        
        safe_lead = LeadVehicle(
            distance_m=expected_distance + 10.0,  # Extra margin
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        accel = controller.update(vehicle_60kmh, safe_lead)
        
        # Should not need to decelerate
        assert accel >= 0, "Should not decelerate when at safe distance"
    
    def test_unsafe_distance_triggers_deceleration(self, controller, vehicle_60kmh):
        """Should decelerate when following distance is too short."""
        controller.activate(set_speed=60.0)
        
        # Only 20m following distance at 60 km/h (< 33.3m required)
        close_lead = LeadVehicle(
            distance_m=20.0,
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        accel = controller.update(vehicle_60kmh, close_lead)
        
        assert accel < 0, "Should decelerate when too close"
    
    def test_safe_distance_at_100kmh(self, controller, vehicle_100kmh):
        """
        REQ-003: At 100 km/h (27.78 m/s), safe distance = 55.6m.
        """
        controller.activate(set_speed=100.0)
        
        # 100 km/h = 27.78 m/s, * 2 seconds = 55.56m
        expected_distance = (100.0 / 3.6) * 2.0
        
        safe_lead = LeadVehicle(
            distance_m=expected_distance + 10.0,
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        accel = controller.update(vehicle_100kmh, safe_lead)
        
        assert accel >= 0, "Should not decelerate when at safe distance"
    
    def test_speed_threshold_30kmh(self, controller):
        """
        REQ-003: Distance requirement applies above 30 km/h.
        """
        assert controller.SPEED_THRESHOLD_KMH == 30.0
    
    def test_below_speed_threshold_uses_fixed_distance(self, controller):
        """Below 30 km/h, use fixed minimum distance."""
        controller.activate(set_speed=25.0)
        
        slow_vehicle = VehicleState(
            speed_kmh=25.0,
            acceleration_mps2=0.0,
            steering_angle_deg=0.0
        )
        
        # At 10m distance, should be acceptable below threshold
        lead = LeadVehicle(
            distance_m=10.0,
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        accel = controller.update(slow_vehicle, lead)
        
        # Should not require aggressive deceleration at this distance
        assert accel >= -1.0
    
    def test_set_time_gap_rejects_below_minimum(self, controller):
        """Cannot set time gap below 2 seconds per REQ-003."""
        result = controller.set_time_gap(1.5)
        
        assert result is False
        assert controller.time_gap_setting == 2.0
    
    def test_set_time_gap_accepts_above_minimum(self, controller):
        """Can set time gap above minimum."""
        result = controller.set_time_gap(3.0)
        
        assert result is True
        assert controller.time_gap_setting == 3.0
    
    def test_no_lead_vehicle_speed_control(self, controller, vehicle_60kmh):
        """Without lead vehicle, use pure speed control."""
        controller.activate(set_speed=80.0)
        
        accel = controller.update(vehicle_60kmh, None)
        
        # Should accelerate toward set speed
        assert accel > 0, "Should accelerate toward higher set speed"
    
    def test_low_confidence_detection_ignored(self, controller, vehicle_60kmh):
        """Low confidence lead vehicle detection should be ignored."""
        controller.activate(set_speed=60.0)
        
        # Very close but low confidence
        questionable_lead = LeadVehicle(
            distance_m=5.0,  # Very close
            relative_speed_mps=0.0,
            confidence=0.5  # Below 0.90 threshold
        )
        
        accel = controller.update(vehicle_60kmh, questionable_lead)
        
        # Should not react to low confidence detection
        assert accel >= 0
    
    def test_current_time_gap_calculation(self, controller, vehicle_60kmh):
        """Verify time gap calculation."""
        lead = LeadVehicle(
            distance_m=33.33,  # 2 seconds at 60 km/h
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        time_gap = controller.get_current_time_gap(vehicle_60kmh, lead)
        
        assert time_gap is not None
        assert abs(time_gap - 2.0) < 0.1  # Should be ~2 seconds
    
    def test_current_time_gap_no_lead(self, controller, vehicle_60kmh):
        """Time gap is None when no lead vehicle."""
        time_gap = controller.get_current_time_gap(vehicle_60kmh, None)
        
        assert time_gap is None
    
    @pytest.mark.parametrize("speed_kmh,distance_m,should_decel", [
        (60.0, 20.0, True),   # 1.2s gap - too close
        (60.0, 40.0, False),  # 2.4s gap - safe
        (100.0, 40.0, True),  # 1.4s gap - too close
        (100.0, 60.0, False), # 2.2s gap - safe
        (120.0, 50.0, True),  # 1.5s gap - too close
        (120.0, 70.0, False), # 2.1s gap - safe
    ])
    def test_various_speeds_and_distances(
        self, controller, speed_kmh, distance_m, should_decel
    ):
        """Test REQ-003 at various speeds and distances."""
        controller.activate(set_speed=speed_kmh)
        
        vehicle = VehicleState(
            speed_kmh=speed_kmh,
            acceleration_mps2=0.0,
            steering_angle_deg=0.0
        )
        
        lead = LeadVehicle(
            distance_m=distance_m,
            relative_speed_mps=0.0,
            confidence=0.95
        )
        
        accel = controller.update(vehicle, lead)
        
        if should_decel:
            assert accel < 0, f"Should decel at {speed_kmh}km/h, {distance_m}m"
        else:
            assert accel >= 0, f"Should not decel at {speed_kmh}km/h, {distance_m}m"
