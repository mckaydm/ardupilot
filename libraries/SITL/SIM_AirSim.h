/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
    Simulator connector for Airsim: https://github.com/Microsoft/AirSim
*/

#pragma once

#include "SIM_config.h"

#if AP_SIM_AIRSIM_ENABLED

#include <AP_HAL/utility/Socket_native.h>
#include "SIM_Aircraft.h"

#include <cstddef>
#include <cstdint>

namespace SITL {

/*
    Airsim Simulator
*/

class AirSim : public Aircraft {
public:
    AirSim(const char *frame_str);
    ~AirSim();

    /* update model by one time step */
    void update(const struct sitl_input &input) override;

    /* static object creator */
    static Aircraft *create(const char *frame_str) {
        return NEW_NOTHROW AirSim(frame_str);
    }

    /*  Create and set in/out socket for Airsim simulator */
    void set_interface_ports(const char* address, const int port_in, const int port_out) override;

private:
    enum class OutputType {
        Copter = 1,
        Rover = 2
    } output_type;

    enum class TransportType {
        Udp = 0,
        SharedMemory = 1
    } transport_type = TransportType::Udp;

    struct rover_packet {
        float throttle;
        float steering;
    };

    static const int kArduCopterRotorControlCount = 11;
    static constexpr uint32_t kSharedMemoryMagic = 0x4150534D;
    static constexpr uint32_t kSharedMemoryVersion = 1;
    static constexpr uint32_t kDefaultSensorBufferSize = 1024 * 1024;

    struct servo_packet {
        uint16_t pwm[kArduCopterRotorControlCount];
    };

    struct shared_memory_layout {
        uint32_t sensor_sequence;
        uint32_t rotor_sequence;
        uint32_t sensor_size;
        uint32_t reserved0;
        uint64_t sensor_timestamp_us;
        uint64_t rotor_timestamp_us;
        uint32_t magic;
        uint32_t version;
        uint32_t sensor_capacity;
        uint32_t reserved;
        servo_packet rotor_message;
    };

    const char *airsim_ip = "127.0.0.1";
    uint16_t airsim_sensor_port = 9003;
    uint16_t airsim_control_port = 9002;

    SocketAPM_native sock;

    double average_frame_time = 0.0;
    uint64_t frame_counter = 0;
    uint64_t last_frame_count = 0;
    uint64_t last_timestamp = 0;

    int shm_fd = -1;
    void *shm_ptr = nullptr;
    size_t shm_size = 0;
    shared_memory_layout *shm_header = nullptr;
    char *shm_sensor_buffer = nullptr;
    const char *shm_name = nullptr;
    bool shm_name_owned = false;
    uint32_t shm_last_sensor_sequence = 0;
    uint32_t shm_sensor_buffer_capacity = 0;

    void configure_transport(const char *frame_str);
    bool init_shm();
    void close_shm();
    void close_owned_resources();
    void update_state_from_parsed_sensors();

    void output_copter(const sitl_input& input);
    void output_rover(const sitl_input& input);
    void output_servos_shm(const sitl_input& input);
    void output_servos(const sitl_input& input);

    void recv_fdm(const sitl_input& input);
    void recv_fdm_udp(const sitl_input& input);
    void recv_fdm_shm(const sitl_input& input);
    void report_FPS(void);

    bool parse_sensors(const char *json);

    uint8_t sensor_buffer[kDefaultSensorBufferSize + 1] {};
    uint32_t sensor_buffer_len = 0;

    enum data_type {
        DATA_UINT64,
        DATA_FLOAT,
        DATA_DOUBLE,
        DATA_VECTOR3F,
        DATA_VECTOR3F_ARRAY,
        DATA_FLOAT_ARRAY,
    };

    struct {
        uint64_t timestamp;
        struct {
            Vector3f angular_velocity;
            Vector3f linear_acceleration;
        } imu;
        struct {
            double lat, lon, alt;
        } gps;
        struct {
            float roll, pitch, yaw;
        } pose;
        struct {
            Vector3f world_linear_velocity;
        } velocity;
        struct {
            struct vector3f_array points;
        } lidar;
        struct {
            struct float_array rc_channels;
        } rc;
        struct {
            struct float_array rng_distances;
        } rng;
    } state {};

    struct keytable {
        const char *section;
        const char *key;
        void *ptr;
        enum data_type type;
    } keytable[13] = {
        { "", "timestamp", &state.timestamp, DATA_UINT64 },
        { "imu", "angular_velocity",    &state.imu.angular_velocity, DATA_VECTOR3F },
        { "imu", "linear_acceleration", &state.imu.linear_acceleration, DATA_VECTOR3F },
        { "gps", "lat", &state.gps.lat, DATA_DOUBLE },
        { "gps", "lon", &state.gps.lon, DATA_DOUBLE },
        { "gps", "alt", &state.gps.alt, DATA_DOUBLE },
        { "pose", "roll",  &state.pose.roll, DATA_FLOAT },
        { "pose", "pitch", &state.pose.pitch, DATA_FLOAT },
        { "pose", "yaw",   &state.pose.yaw, DATA_FLOAT },
        { "velocity", "world_linear_velocity", &state.velocity.world_linear_velocity, DATA_VECTOR3F },
        { "lidar", "point_cloud", &state.lidar.points, DATA_VECTOR3F_ARRAY },
        { "rc", "channels", &state.rc.rc_channels, DATA_FLOAT_ARRAY },
        { "rng", "distances", &state.rng.rng_distances, DATA_FLOAT_ARRAY },
    };
};

}

#endif  // AP_SIM_AIRSIM_ENABLED
