uint64 timestamp
uint64 timestamp_sample

# PX4/DroneCAN signed rotor-speed commands, rad/s. Negative produces upward
# thrust in this vehicle. A sync value is the signed deviation from common speed.
float32 omega1_target
float32 omega2_target
float32 omega_common_target
float32 omega1_sync_target
float32 omega2_sync_target
float32 omega1_slow_inverse
float32 omega2_slow_inverse
float32 omega1_slow_command
float32 omega2_slow_command
float32 omega1_sync_command
float32 omega2_sync_command
float32 omega1_prelimit
float32 omega2_prelimit
float32 omega1_command
float32 omega2_command

# Fresh DroneCAN measurements; NAN means missing or stale.
float32 omega1_meas
float32 omega2_meas
float32 motor1_norm
float32 motor2_norm
float32 correction1
float32 correction2

# Identified-model compensation. Gains are dimensionless, phase is rad.
float32 beta_slow
float32 beta_amplitude
float32 beta_phase
float32 compensation_blend
float32 sync_gain_ideal1
float32 sync_gain_ideal2
float32 sync_gain_command1
float32 sync_gain_command2
float32 phase_lead_ideal1
float32 phase_lead_ideal2
float32 phase_lead_command1
float32 phase_lead_command2
float32 phase_rate
float32 phase_chi

# DroneCAN ESC and battery telemetry.
float32 esc_voltage1
float32 esc_voltage2
float32 esc_current1
float32 esc_current2
float32 esc_temperature1
float32 esc_temperature2
float32 battery_voltage
float32 battery_current
float32 battery_remaining

# flags: bit0 compensation enabled, bit1 synchronous component active,
# bit2/3 RPM1/RPM2 valid, bit4/5 motor1/motor2 hard limited,
# bit6/7 motor1/motor2 correction or output rate limited.
uint8 flags
uint8 esc_online_flags
