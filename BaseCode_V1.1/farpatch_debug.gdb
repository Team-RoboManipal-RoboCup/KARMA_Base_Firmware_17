# ==============================================================================
# Farpatch Black Magic Probe GDB Script for KARMA BaseCode V1.1 (STM32F411)
# Wi-Fi GDB + Non-Blocking Segger RTT Telemetry
# ==============================================================================

set pagination off
set confirm off
set remotetimeout 20

# ==============================================================================
# 1. Target Configuration & IP Setup
# ==============================================================================
# Default Farpatch AP IP: 10.10.0.1 (override before sourcing: set $PROBE_IP = "...")
if !$_isvoid($PROBE_IP)
  # $PROBE_IP was customized by the user
else
  set $PROBE_IP = "10.10.0.1"
end

set $PROBE_GDB_PORT = "2022"
set $PROBE_RTT_PORT = "23"

# ==============================================================================
# 2. Interactive Telemetry Inspection & Control Macros
# ==============================================================================

define bmp-status
  printf "=========================================================\n"
  printf "        KARMA BaseCode V1.1 LIVE TELEMETRY (BMP)         \n"
  printf "=========================================================\n"
  printf "Uptime:          %u ms (%u sec)\n", g_bmp_telemetry.uptime_ms, g_bmp_telemetry.uptime_sec
  printf "Loop Counter:    %u\n", g_bmp_telemetry.loop_counter
  printf "CPU Cycles:      %u (DWT->CYCCNT)\n", g_bmp_telemetry.cpu_cycles
  printf "RTT Packets:     %u (period=%u ms, en=%u)\n", g_bmp_telemetry.rtt_tx_packets, rtt_telemetry_period_ms, rtt_telemetry_enable
  printf "USB CDC Packets: %u\n", g_bmp_telemetry.cdc_tx_packets
  printf "Status Banner:   %s\n", g_bmp_telemetry.status_banner
  printf "---------------------------------------------------------\n"
  printf "IMU Init / Valid:%d (yaw=%d, acc=%d, gyro=%d)\n", g_robot_state.imu.initialized, g_robot_state.imu.yaw_valid, g_robot_state.imu.accel_valid, g_robot_state.imu.gyro_valid
  printf "IMU Yaw:         %.2f deg\n", g_robot_state.imu.yaw_deg
  printf "IMU Accel (m/s2):X=%.3f Y=%.3f Z=%.3f\n", g_robot_state.imu.accel_mps2.x, g_robot_state.imu.accel_mps2.y, g_robot_state.imu.accel_mps2.z
  printf "IMU Gyro (rad/s):X=%.3f Y=%.3f Z=%.3f\n", g_robot_state.imu.gyro_radps.x, g_robot_state.imu.gyro_radps.y, g_robot_state.imu.gyro_radps.z
  printf "Encoders Count:  E1=%d | E2=%d | E3=%d\n", g_robot_state.encoders.count[0], g_robot_state.encoders.count[1], g_robot_state.encoders.count[2]
  printf "Encoders Delta:  dE1=%d | dE2=%d | dE3=%d\n", g_robot_state.encoders.delta[0], g_robot_state.encoders.delta[1], g_robot_state.encoders.delta[2]
  printf "Motor PWMs:      M1=%d | M2=%d | M3=%d | M4=%d (active=%d)\n", g_robot_state.motors.pwm[0], g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2], g_robot_state.motors.pwm[3], g_robot_state.motors.active
  printf "SmartPort Power: I=%.2f A (v=%d, online=%d) | V=%.2f V (v=%d)\n", g_robot_state.power.current_amps, g_robot_state.power.current_valid, g_robot_state.power.current_online, g_robot_state.power.voltage_volts, g_robot_state.power.voltage_valid
  printf "=========================================================\n"
end

define bmp_status
  bmp-status
end

document bmp-status
Read and display all live IMU, encoder, motor, SmartPort, and RTT telemetry from STM32 RAM.
end

define bmp-rtt-rate
  if $argc == 1
    set var rtt_telemetry_period_ms = $arg0
    printf "[BMP] RTT telemetry period set to: %u ms\n", $arg0
  else
    printf "Usage: bmp-rtt-rate <milliseconds> (e.g. 50 for 20 Hz, 20 for 50 Hz)\n"
  end
end

define bmp-rtt-on
  set var rtt_telemetry_enable = 1
  printf "[BMP] RTT telemetry enabled.\n"
end

define bmp-rtt-off
  set var rtt_telemetry_enable = 0
  printf "[BMP] RTT telemetry muted.\n"
end

define bmp-motor
  if $argc == 2
    call robot_set_motor($arg0, $arg1)
    printf "[BMP] Motor %d commanded to %d (clamped to +/-500)\n", $arg0, $arg1
  else
    printf "Usage: bmp-motor <motor_id 0..3> <pwm -500..500>\n"
  end
end

define bmp-stop
  call robot_stop()
  printf "[BMP] All motors stopped.\n"
end

# Connect, flash ELF only, and resume (no RTT collision)
define fp-flash
  if $argc == 1
    eval "target extended-remote %s:2022", $arg0
  else
    eval "target extended-remote %s:2022", $PROBE_IP
  end
  monitor frequency 400000
  monitor swdp_scan
  attach 1
  set mem inaccessible-by-default off
  load
  detach
  printf "\n[Farpatch] Flashed! Tap RST on Black Pill to boot cleanly.\n"
end

# Connect, flash ELF, and enable RTT
define fp-connect
  if $argc == 1
    eval "target extended-remote %s:2022", $arg0
  else
    eval "target extended-remote %s:2022", $PROBE_IP
  end
  monitor frequency 400000
  monitor swdp_scan
  attach 1
  set mem inaccessible-by-default off
  load
  monitor rtt enable
  monitor rtt poll 100 20 20
  continue
  printf "\n[Farpatch] Flashed and RTT stream enabled!\n"
end

# Attach to an already-running target without reflashing and enable RTT
define fp-attach
  if $argc == 1
    eval "target extended-remote %s:2022", $arg0
  else
    eval "target extended-remote %s:2022", $PROBE_IP
  end
  monitor frequency 400000
  monitor swdp_scan
  attach 1
  set mem inaccessible-by-default off
  monitor rtt enable
  monitor rtt poll 100 20 20
  continue
end

# ==============================================================================
# 3. Automatic Wi-Fi Connection & Flash Sequence
# ==============================================================================

echo \n--- Connecting to Farpatch Probe over Wi-Fi ---\n
eval "target extended-remote %s:%s", $PROBE_IP, $PROBE_GDB_PORT

monitor frequency 400000
monitor swdp_scan
attach 1
set mem inaccessible-by-default off

load

monitor rtt enable
monitor rtt poll 100 20 20

echo \n==============================================================================\n
echo   Farpatch BMP Wi-Fi Connected & RTT Enabled (KARMA BaseCode V1.1)!           \n
echo   * RTT WebSocket:      ws://10.10.0.1/ws/rtt (or TCP Port 23)                \n
echo   * Web Dashboard:      python telemetry_bridge.py                            \n
echo   * Inspect anytime:    bmp-status                                            \n
echo ==============================================================================\n\n

continue
