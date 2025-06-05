#pragma once

#define EXPORT __declspec (dllexport)

#ifdef __cplusplus

extern "C" {

	EXPORT const int SERIAL_READ_DLL_GNSS = 0;
	EXPORT const int SERIAL_READ_DLL_IMU = 1;
	EXPORT const int SERIAL_READ_DLL_RAW_STRING = 2;
	EXPORT const int PORT_DOES_NOT_EXIST = -1;
	EXPORT const int CANNOT_OPEN_PORT = -2;
	EXPORT const int CANNOT_GET_PORT_STATE = -3;
	EXPORT const int CANNOT_SET_PORT_STATE = -4;
	EXPORT const int PORT_TIMEOUT = -5;

	struct vnymr {
		float yaw, pitch, roll, mag_x, mag_y, mag_z, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z;
		char* checksum;
	};
	
	struct GGAData {
		float utc_time;
		double latitude;
		double longitude;
		unsigned int status;
		unsigned int num_satellite;
		float hdop;
		float antenna_height;
		float geoid;
		float age;
		unsigned int base_id;
		char checksum[16];
		char header[16];
	};

	struct raw {
		char* data;
	};

	//	Windows: port="COM4", Linux: port="/dev/ttyUSB0", for example.
	EXPORT int serialInit(const char* port, int baud_rate, int sensorType);

	EXPORT vnymr serialGetVnymrData();
	EXPORT GGAData serialGetGgaData();
	EXPORT raw serialGetRawData();
	EXPORT double correctAngle(double ddmm);
	EXPORT double correctTime(double dTime);

	// Exit loop
	EXPORT int serialClose();

}

#endif







