@echo off
cd /d "C:\Users\jhthe\Documents\Arduino\TMP\diagnostics\M09_xbox_control"

set PYTHONPATH=%CD%\.pio\python_deps

REM Signed output-axis revolutions per encoder revolution.
REM Yaw 1:1; pitch 1:15. On the rebuilt cradle, pitch raw counts increase UP.
REM Positive pitch scale makes physical UP positive for feedback AND motor direction.
set YAW_ENCODER_RATIO=1
set PITCH_ENCODER_RATIO=0.06666667

"%USERPROFILE%\.platformio\penv\Scripts\python.exe" xbox_control.py ^
	--port COM9 ^
	--speed-scale 1.0 ^
	--latitude 43.9425 ^
	--longitude -86.0394 ^
	--elevation 0 ^
	--yaw-encoder-ratio %YAW_ENCODER_RATIO% ^
	--pitch-encoder-ratio %PITCH_ENCODER_RATIO% ^
	--north-reference true

pause
