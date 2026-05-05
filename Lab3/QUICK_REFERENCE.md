# 🎯 MIGRATED TO ZMQAPI - QUICK REFERENCE

## Status: ✅ COMPLETED

All files migrated from Legacy API (port 19999) → ZeroMQ API (port 23000)

## Files Updated

| File | Change |
|------|--------|
| requirements.txt | +pyzmq, cbor2, coppeliasim-zmqremoteapi-client |
| config.py | Port: 23000, object names: +"/prefix" |
| coppelia/connection.py | RemoteAPIClient implementation |
| coppelia/sensors.py | ZeroMQ API methods |
| coppelia/robot_control.py | ZeroMQ API methods |
| main.py | self.sim = self.conn.sim pattern |
| test_camera.py | NEW - camera test script |
| test.py | Updated dependency check |

## Run Commands

```bash
# 1. Install
pip install -r requirements.txt

# 2. Test setup
python test.py

# 3. Open CoppeliaSim + scene (manual step)

# 4. Test camera
python test_camera.py

# 5. Run main
python main.py
```

## Key Changes

### Port
```python
# Old: COPPELIA_PORT = 19999
COPPELIA_PORT = 23000  # NEW
```

### Object Names
```python
# Old: ROBOT_NAME = "PioneerP3DX"
ROBOT_NAME = "/PioneerP3DX"  # NEW - with / prefix
VISION_SENSOR_NAME = "/Vision_Sensor"  # NEW
```

### Connection
```python
# Old
self.client_id = self.conn.client_id
SensorReader(self.client_id, ...)

# New
self.sim = self.conn.sim
SensorReader(self.conn.sim, ...)
```

### API Calls
```python
# Old
sim.simxGetObjectHandle(client_id, '/Robot', ...)
sim.simxGetVisionSensorImage(client_id, handle, ...)

# New
sim.getObject('/Robot')
sim.getVisionSensorImg(handle)
```

## Documentation

- **RUN_STEPS.md** - Step-by-step execution guide
- **ZMQAPI_SETUP.md** - Setup & troubleshooting
- **MIGRATION_SUMMARY.md** - Detailed migration info

## Test Results

After setup:
- ✅ test.py - All imports OK
- ✅ test_camera.py - Image captured
- ✅ main.py - Ready to run

## Troubleshooting

| Issue | Solution |
|-------|----------|
| Cannot connect | CoppeliaSim running + scene open? Port 23000 free? |
| Object not found | Check config.py names match scene names (with /) |
| Import error | `pip install -r requirements.txt` |
| Image error | Vision sensor properly attached to robot? |

See ZMQAPI_SETUP.md for detailed troubleshooting.
