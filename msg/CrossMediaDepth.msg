uint64 timestamp            # time since system start (microseconds)
uint64 timestamp_sample     # sensor ADC read timestamp (microseconds)

uint32 device_id            # unique device ID for the MS5837 sensor
uint8 sensor_type           # 0 = MS5837-02BA, 1 = MS5837-30BA

float32 pressure_mbar       # absolute pressure in mbar (hPa)
float32 p0_mbar             # surface atmospheric pressure baseline in mbar (auto-zeroed on startup)
float32 temperature_c       # temperature in degrees Celsius
float32 depth_raw_m         # relative water depth in meters (positive underwater)
float32 depth_filt_m        # low-pass filtered water depth in meters

uint32 error_count          # I2C communication error count
bool valid                  # true when reading is physically valid
