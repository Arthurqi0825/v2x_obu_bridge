# One satellite observation epoch, modeled after gnss_comm/GnssObsMsg.
uint32 satellite_id
float64 tow_sec
float64[] frequencies_hz
float64[] cn0_db_hz
uint8[] loss_lock_indicator
uint8[] code
float64[] pseudorange_m
float64[] pseudorange_std_m
float64[] carrier_phase_cycles
float64[] carrier_phase_std_cycles
float64[] doppler_hz
float64[] doppler_std_hz
uint8[] tracking_status
