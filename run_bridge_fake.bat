@echo off
REM Robot bridge in FAKE mode - moves nothing. Safe first test.
REM Use 32-bit Python here (py -3-32) so the same setup works later
REM when the real USBC.dll is loaded.
set ROBOT_MODE=fake
set ROBOT_MOTION_ENABLED=false
set BRIDGE_API_KEY=change-me-too
py -3-32 bridge\robot_bridge.py
pause
