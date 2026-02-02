# AutoDrive ADAS

Demo repository for ADAS (Advanced Driver Assistance Systems) software demonstrating ISO 26262 functional safety compliance.

## Requirements

This codebase implements the following safety requirements:

| ID | Description | ASIL |
|----|-------------|------|
| REQ-001 | Pedestrian detection within 50m with 99.5% accuracy | ASIL-D |
| REQ-002 | Emergency braking activation within 150ms | ASIL-D |
| REQ-003 | Safe following distance of 2+ seconds above 30 km/h | ASIL-C |
| REQ-004 | Sensor data logging for 30+ days | ASIL-B |
| REQ-005 | Fail-safe state transition within 50ms | ASIL-D |
| REQ-006 | Lane departure warning within 500ms | ASIL-B |
| REQ-007 | OTA updates with cryptographic verification | ASIL-C |
| REQ-008 | All safety-critical components meet ASIL-D | ASIL-D |

## Project Structure

```
autodrive-adas/
├── src/
│   ├── adas/
│   │   ├── emergency_brake.py    # REQ-002
│   │   ├── adaptive_cruise.py    # REQ-003
│   │   └── lane_departure.py     # REQ-006
│   └── safety/
│       └── fault_handler.py      # REQ-005
└── tests/
    ├── test_emergency_brake.py   # REQ-002 tests
    ├── test_adaptive_cruise.py   # REQ-003 tests
    └── test_fault_handler.py     # REQ-005 tests
```

## Running Tests

```bash
pytest tests/ -v
```

## Compliance

This software is developed according to ISO 26262:2018 requirements for functional safety in road vehicles.
