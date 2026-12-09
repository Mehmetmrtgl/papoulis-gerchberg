#ArNav INS/GNSS Messages
#Author: ARDIC Teknoloji A.Ş.
#Website: https://ardiclabs.com/ 
#Mail:info@ardiclabs.com
#Version: 1.0.1

float32 acc_x_m_s2 # [m/s^2]
float32 acc_y_m_s2 # [m/s^2]
float32 acc_z_m_s2 # [m/s^2]
float32 gyro_x_rad_s # [rad/s]
float32 gyro_y_rad_s # [rad/s]
float32 gyro_z_rad_s # [rad/s]
float32 magn_x #Normalized to 1
float32 magn_y #Normalized to 1
float32 magn_z #Normalized to 1
float64 lat_rad # [rad]
float64 lon_rad # [rad]
float64 h_m # [m]
float32 roll_rad #[rad]
float32 pitch_rad #[rad]
float32 yaw_rad #[rad]
float32 press_mbar #[milibars]
float32 temp_c #[C]
float32 baro_h_m #[m]
float32 time_s # [s]
float64 time_stamp_ns # unixtime [ns]
Status status
float32 vel_north_m_s #[m/s]
float32 vel_east_m_s #[m/s]
float32 vel_down_m_s #[m/s]

Lowrate lowrate_1

