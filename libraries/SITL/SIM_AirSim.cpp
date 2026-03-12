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
    Simulator Connector for AirSim
*/

#include "SIM_config.h"

#if AP_SIM_AIRSIM_ENABLED

#include "SIM_AirSim.h"

#include <stdio.h>
#include <arpa/inet.h>
#include <errno.h>
#include <cstdlib>
#include <cstring>
#include <strings.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_HAL/utility/replace.h>

#define UDP_TIMEOUT_MS 100

extern const AP_HAL::HAL& hal;

using namespace SITL;

namespace {
constexpr uint32_t kShmPollDelayUs = 1000;

static uint32_t load_u32(const volatile uint32_t *ptr)
{
    return __atomic_load_n(ptr, __ATOMIC_ACQUIRE);
}


static void store_u32(volatile uint32_t *ptr, uint32_t value)
{
    __atomic_store_n(ptr, value, __ATOMIC_RELEASE);
}

static void store_u64(volatile uint64_t *ptr, uint64_t value)
{
    __atomic_store_n(ptr, value, __ATOMIC_RELEASE);
}
}

AirSim::AirSim(const char *frame_str) :
    Aircraft(frame_str),
    sock(true)
{
    if (strstr(frame_str, "-copter")) {
        output_type = OutputType::Copter;
    } else if (strstr(frame_str, "-rover")) {
        output_type = OutputType::Rover;
    } else {
        output_type = OutputType::Copter;
    }

    printf("Starting SITL Airsim type %u\n", (unsigned)output_type);
    configure_transport(frame_str);
}

AirSim::~AirSim()
{
    close_owned_resources();
}

void AirSim::close_owned_resources()
{
    close_shm();
    if (shm_name_owned && shm_name != nullptr) {
        free(const_cast<char *>(shm_name));
    }
    shm_name = nullptr;
    shm_name_owned = false;
}

void AirSim::configure_transport(const char *frame_str)
{
    const char *transport_env = getenv("AP_AIRSIM_TRANSPORT");
    if (transport_env != nullptr &&
        (!strcasecmp(transport_env, "shm") || !strcasecmp(transport_env, "shared_memory") || !strcasecmp(transport_env, "sharedmemory"))) {
        transport_type = TransportType::SharedMemory;
    }

    if (frame_str != nullptr) {
        const char *shm_prefix = strstr(frame_str, "shm:");
        if (shm_prefix != nullptr) {
            transport_type = TransportType::SharedMemory;
            shm_name = strdup(shm_prefix + 4);
            shm_name_owned = shm_name != nullptr;
        }
    }

    const char *shm_name_env = getenv("AP_AIRSIM_SHM_NAME");
    if (shm_name_env != nullptr && shm_name_env[0] != 0) {
        if (shm_name_owned && shm_name != nullptr) {
            free(const_cast<char *>(shm_name));
        }
        shm_name = shm_name_env;
        shm_name_owned = false;
    }

    if (transport_type == TransportType::SharedMemory && shm_name == nullptr) {
        shm_name = "/airsim_ardupilot_Drone1";
    }
}

/*
    Create & set in/out socket
*/
void AirSim::set_interface_ports(const char* address, const int port_in, const int port_out)
{
    airsim_ip = address;
    airsim_control_port = port_out;
    airsim_sensor_port = port_in;

    if (transport_type == TransportType::SharedMemory) {
        printf("AirSim shared memory interface set to %s\n", shm_name);
        return;
    }

    static const char *port_in_addr = "0.0.0.0";

    if (!sock.bind(port_in_addr, port_in)) {
        printf("Unable to bind Airsim sensor_in socket at port %u - Error: %s\n",
                 port_in, strerror(errno));
        return;
    }
    printf("Bind SITL sensor input at %s:%u\n", port_in_addr, port_in);
    sock.set_blocking(false);
    sock.reuseaddress();

    printf("AirSim control interface set to %s:%u\n", airsim_ip, airsim_control_port);
}

/*
    Decode and send servos
*/
void AirSim::output_copter(const sitl_input& input)
{
    servo_packet pkt {};

    for (uint8_t i = 0; i < kArduCopterRotorControlCount; i++) {
        pkt.pwm[i] = input.servos[i];
    }

    ssize_t send_ret = sock.sendto(&pkt, sizeof(pkt), airsim_ip, airsim_control_port);
    if (send_ret != sizeof(pkt)) {
        if (send_ret <= 0) {
            printf("Unable to send servo output to %s:%u - Error: %s, Return value: %ld\n",
                   airsim_ip, airsim_control_port, strerror(errno), (long)send_ret);
        } else {
            printf("Sent %ld bytes instead of %lu bytes\n", (long)send_ret, (unsigned long)sizeof(pkt));
        }
    }
}

void AirSim::output_rover(const sitl_input& input)
{
    rover_packet pkt {};

    pkt.steering = 2 * ((input.servos[0] - 1000) / 1000.0f - 0.5f);
    pkt.throttle = 2 * ((input.servos[2] - 1000) / 1000.0f - 0.5f);

    ssize_t send_ret = sock.sendto(&pkt, sizeof(pkt), airsim_ip, airsim_control_port);
    if (send_ret != sizeof(pkt)) {
        if (send_ret <= 0) {
            printf("Unable to send control output to %s:%u - Error: %s, Return value: %ld\n",
                   airsim_ip, airsim_control_port, strerror(errno), (long)send_ret);
        } else {
            printf("Sent %ld bytes instead of %lu bytes\n", (long)send_ret, (unsigned long)sizeof(pkt));
        }
    }
}

void AirSim::output_servos_shm(const sitl_input& input)
{
    if (!init_shm()) {
        return;
    }

    servo_packet pkt {};
    switch (output_type) {
    case OutputType::Copter:
        for (uint8_t i = 0; i < kArduCopterRotorControlCount; i++) {
            pkt.pwm[i] = input.servos[i];
        }
        break;

    case OutputType::Rover: {
        rover_packet rover {};
        rover.steering = 2 * ((input.servos[0] - 1000) / 1000.0f - 0.5f);
        rover.throttle = 2 * ((input.servos[2] - 1000) / 1000.0f - 0.5f);
        memcpy(&pkt, &rover, MIN(sizeof(rover), sizeof(pkt)));
        break;
    }
    }

    const uint32_t seq = load_u32(&shm_header->rotor_sequence);
    store_u32(&shm_header->rotor_sequence, seq + 1);
    memcpy(&shm_header->rotor_message, &pkt, sizeof(pkt));
    store_u64(&shm_header->rotor_timestamp_us, AP_HAL::micros64());
    store_u32(&shm_header->rotor_sequence, seq + 2);
}

/*
    Wrapper function to send servo output
*/
void AirSim::output_servos(const sitl_input& input)
{
    if (transport_type == TransportType::SharedMemory) {
        output_servos_shm(input);
        return;
    }

    switch (output_type) {
    case OutputType::Copter:
        output_copter(input);
        break;

    case OutputType::Rover:
        output_rover(input);
        break;
    }
}

/*
  very simple JSON parser for sensor data
  called with pointer to one row of sensor data, nul terminated

  This parser does not do any syntax checking, and is not at all
  general purpose
*/
bool AirSim::parse_sensors(const char *json)
{
    for (uint16_t i = 0; i < ARRAY_SIZE(keytable); i++) {
        struct keytable &key = keytable[i];

        const char *p = strstr(json, key.section);
        if (!p) {
            continue;
        }
        p += strlen(key.section) + 1;

        p = strstr(p, key.key);
        if (!p) {
            printf("Failed to find key %s/%s\n", key.section, key.key);
            return false;
        }

        p += strlen(key.key) + 3;
        switch (key.type) {
        case DATA_UINT64:
            *((uint64_t *)key.ptr) = strtoul(p, nullptr, 10);
            break;

        case DATA_FLOAT:
            *((float *)key.ptr) = atof(p);
            break;

        case DATA_DOUBLE:
            *((double *)key.ptr) = atof(p);
            break;

        case DATA_VECTOR3F: {
            Vector3f *v = (Vector3f *)key.ptr;
            if (sscanf(p, "[%f, %f, %f]", &v->x, &v->y, &v->z) != 3) {
                printf("Failed to parse Vector3f for %s/%s\n", key.section, key.key);
                return false;
            }
            break;
        }

        case DATA_VECTOR3F_ARRAY: {
            if (*p++ != '[') {
                return false;
            }
            uint16_t n = 0;
            vector3f_array *v = (vector3f_array *)key.ptr;
            while (true) {
                if (n >= v->length) {
                    Vector3f *d = (Vector3f *)realloc(v->data, sizeof(Vector3f) * (n + 1));
                    if (d == nullptr) {
                        return false;
                    }
                    v->data = d;
                    v->length = n + 1;
                }
                if (sscanf(p, "%f,%f,%f,", &v->data[n].x, &v->data[n].y, &v->data[n].z) != 3) {
                    printf("Failed to parse Vector3f for %s/%s[%u]\n", key.section, key.key, n);
                    return false;
                }
                n++;
                p = strchr(p, ',');
                if (!p) {
                    return false;
                }
                p++;
                p = strchr(p, ',');
                if (!p) {
                    return false;
                }
                p++;
                p = strchr(p, ',');
                if (!p) {
                    return false;
                }
                p++;
                if (p[0] == ']') {
                    break;
                }
            }
            v->length = n;
            break;
        }

        case DATA_FLOAT_ARRAY: {
            if (*p++ != '[') {
                return false;
            }
            uint16_t n = 0;
            float_array *v = (float_array *)key.ptr;
            while (true) {
                if (n >= v->length) {
                    float *d = (float *)realloc(v->data, sizeof(float) * (n + 1));
                    if (d == nullptr) {
                        return false;
                    }
                    v->data = d;
                    v->length = n + 1;
                }
                v->data[n] = atof(p);
                n++;
                p = strchr(p, ',');
                if (!p) {
                    break;
                }
                p++;
            }
            v->length = n;
            break;
        }
        }
    }
    return true;
}

bool AirSim::init_shm()
{
    if (shm_header != nullptr) {
        return true;
    }

    if (shm_name == nullptr || shm_name[0] == 0) {
        return false;
    }

    shm_fd = shm_open(shm_name, O_RDWR, 0666);
    if (shm_fd < 0) {
        printf("AirSim shared memory open failed for %s: %s\n", shm_name, strerror(errno));
        return false;
    }

    struct stat sb {};
    if (fstat(shm_fd, &sb) != 0) {
        printf("AirSim shared memory fstat failed for %s: %s\n", shm_name, strerror(errno));
        close_shm();
        return false;
    }

    shm_size = sb.st_size;
    shm_ptr = mmap(nullptr, shm_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shm_ptr == MAP_FAILED) {
        shm_ptr = nullptr;
        printf("AirSim shared memory mmap failed for %s: %s\n", shm_name, strerror(errno));
        close_shm();
        return false;
    }

    shm_header = static_cast<shared_memory_layout *>(shm_ptr);
    if (shm_header->magic != kSharedMemoryMagic || shm_header->version != kSharedMemoryVersion) {
        printf("AirSim shared memory header mismatch for %s (magic=0x%x version=%u)\n",
               shm_name, unsigned(shm_header->magic), unsigned(shm_header->version));
        close_shm();
        return false;
    }

    shm_sensor_buffer_capacity = shm_header->sensor_capacity;
    shm_sensor_buffer = reinterpret_cast<char *>(shm_header + 1);
    printf("Connected to AirSim shared memory %s (%u byte sensor buffer)\n", shm_name, unsigned(shm_sensor_buffer_capacity));
    return true;
}

void AirSim::close_shm()
{
    if (shm_ptr != nullptr && shm_size > 0) {
        munmap(shm_ptr, shm_size);
    }
    if (shm_fd >= 0) {
        close(shm_fd);
    }
    shm_fd = -1;
    shm_ptr = nullptr;
    shm_size = 0;
    shm_header = nullptr;
    shm_sensor_buffer = nullptr;
    shm_sensor_buffer_capacity = 0;
    shm_last_sensor_sequence = 0;
}

void AirSim::update_state_from_parsed_sensors()
{
    accel_body = state.imu.linear_acceleration;
    gyro = state.imu.angular_velocity;
    velocity_ef = state.velocity.world_linear_velocity;

    location = {
        int32_t(state.gps.lat * 1.0e7),
        int32_t(state.gps.lon * 1.0e7),
        int32_t(state.gps.alt * 100.0f),
        Location::AltFrame::ABSOLUTE
    };

    position = origin.get_distance_NED_double(location);
    dcm.from_euler(state.pose.roll, state.pose.pitch, state.pose.yaw);

    if (last_timestamp) {
        const int deltat = state.timestamp - last_timestamp;
        time_now_us += deltat;

        if (deltat > 0 && deltat < 100000) {
            if (average_frame_time < 1) {
                average_frame_time = deltat;
            }
            average_frame_time = average_frame_time * 0.98 + deltat * 0.02;
        }
    }

    scanner.points = state.lidar.points;

    rcin_chan_count = MIN(state.rc.rc_channels.length, 12);
    for (uint8_t i = 0; i < rcin_chan_count; i++) {
        rcin[i] = state.rc.rc_channels.data[i];
    }

    uint8_t rng_sensor_count = MIN(state.rng.rng_distances.length, ARRAY_SIZE(rangefinder_m));
    for (uint8_t i = 0; i < rng_sensor_count; i++) {
        rangefinder_m[i] = state.rng.rng_distances.data[i];
    }

    last_timestamp = state.timestamp;
}

/*
    Receive new sensor data from simulator
    This is a blocking function
*/
void AirSim::recv_fdm_udp(const sitl_input& input)
{
    ssize_t ret = sock.recv(&sensor_buffer[sensor_buffer_len], sizeof(sensor_buffer) - 1 - sensor_buffer_len, UDP_TIMEOUT_MS);
    uint32_t wait_ms = UDP_TIMEOUT_MS;
    while (ret <= 0) {
        ret = sock.recv(&sensor_buffer[sensor_buffer_len], sizeof(sensor_buffer) - 1 - sensor_buffer_len, UDP_TIMEOUT_MS);
        wait_ms += UDP_TIMEOUT_MS;

        if (wait_ms > 1000) {
            wait_ms = 0;
            printf("No sensor message received in last 1s, error - %s, resending servos\n", strerror(errno));
            output_servos(input);
        }
    }

    while (uint8_t *p = (uint8_t *)memchr(&sensor_buffer[sensor_buffer_len], '\n', ret)) {
        *p = 0;
    }
    sensor_buffer_len += ret;

    const uint8_t *p2 = (const uint8_t *)memrchr(sensor_buffer, 0, sensor_buffer_len);
    if (p2 == nullptr || p2 == sensor_buffer) {
        return;
    }
    const uint8_t *p1 = (const uint8_t *)memrchr(sensor_buffer, 0, p2 - sensor_buffer);
    if (p1 == nullptr) {
        return;
    }

    if (!parse_sensors((const char *)(p1 + 1))) {
        return;
    }

    memmove(sensor_buffer, p2, sensor_buffer_len - (p2 - sensor_buffer));
    sensor_buffer_len = sensor_buffer_len - (p2 - sensor_buffer);

    update_state_from_parsed_sensors();
}

void AirSim::recv_fdm_shm(const sitl_input& input)
{
    uint32_t wait_ms = 0;
    while (true) {
        if (!init_shm()) {
            ::usleep(kShmPollDelayUs);
            wait_ms += 1;
        } else {
            const uint32_t seq1 = load_u32(&shm_header->sensor_sequence);
            if ((seq1 & 1U) == 0U && seq1 != 0U && seq1 != shm_last_sensor_sequence) {
                const uint32_t size = load_u32(&shm_header->sensor_size);
                if (size > 0 && size < sizeof(sensor_buffer) && size <= shm_sensor_buffer_capacity) {
                    memcpy(sensor_buffer, shm_sensor_buffer, size);
                    sensor_buffer[size] = 0;
                    const uint32_t seq2 = load_u32(&shm_header->sensor_sequence);
                    if (seq1 == seq2 && (seq2 & 1U) == 0U) {
                        shm_last_sensor_sequence = seq2;
                        if (parse_sensors(reinterpret_cast<const char *>(sensor_buffer))) {
                            update_state_from_parsed_sensors();
                            return;
                        }
                    }
                }
            }
            ::usleep(kShmPollDelayUs);
            wait_ms += 1;
        }

        if (wait_ms > 1000) {
            wait_ms = 0;
            printf("No shared memory sensor frame received in last 1s, resending servos\n");
            output_servos(input);
        }
    }
}

void AirSim::recv_fdm(const sitl_input& input)
{
    if (transport_type == TransportType::SharedMemory) {
        recv_fdm_shm(input);
    } else {
        recv_fdm_udp(input);
    }

#if 0
// @LoggerMessage: ASM1
// @Description: AirSim simulation data
// @Field: TimeUS: Time since system startup
// @Field: TUS: Simulation's timestamp
// @Field: R: Simulation's roll
// @Field: P: Simulation's pitch
// @Field: Y: Simulation's yaw
// @Field: GX: Simulated gyroscope, X-axis
// @Field: GY: Simulated gyroscope, Y-axis
// @Field: GZ: Simulated gyroscope, Z-axis
    AP::logger().WriteStreaming("ASM1", "TimeUS,TUS,R,P,Y,GX,GY,GZ",
                       "QQffffff",
                       AP_HAL::micros64(),
                       state.timestamp,
                       degrees(state.pose.roll),
                       degrees(state.pose.pitch),
                       degrees(state.pose.yaw),
                       degrees(gyro.x),
                       degrees(gyro.y),
                       degrees(gyro.z));

    Vector3f velocity_bf = dcm.transposed() * velocity_ef;

// @LoggerMessage: ASM2
// @Description: More AirSim simulation data
// @Field: TimeUS: Time since system startup
// @Field: AX: simulation's acceleration, X-axis
// @Field: AY: simulation's acceleration, Y-axis
// @Field: AZ: simulation's acceleration, Z-axis
// @Field: VX: simulation's velocity, X-axis
// @Field: VY: simulation's velocity, Y-axis
// @Field: VZ: simulation's velocity, Z-axis
// @Field: PX: simulation's position, X-axis
// @Field: PY: simulation's position, Y-axis
// @Field: PZ: simulation's position, Z-axis
// @Field: Alt: simulation's gps altitude
// @Field: SD: simulation's earth-frame speed-down
    AP::logger().WriteStreaming("ASM2", "TimeUS,AX,AY,AZ,VX,VY,VZ,PX,PY,PZ,Alt,SD",
                       "Qfffffffffff",
                       AP_HAL::micros64(),
                       accel_body.x,
                       accel_body.y,
                       accel_body.z,
                       velocity_bf.x,
                       velocity_bf.y,
                       velocity_bf.z,
                       position.x,
                       position.y,
                       position.z,
                       state.gps.alt,
                       velocity_ef.z);
#endif
}

/*
  update the AirSim simulation by one time step
*/
void AirSim::update(const sitl_input& input)
{
    output_servos(input);
    recv_fdm(input);
    update_mag_field_bf();
    report_FPS();
}

/*
  report frame rates
 */
void AirSim::report_FPS(void)
{
    if (frame_counter++ % 1000 == 0) {
        if (last_frame_count != 0) {
            printf("FPS avg=%.2f\n", 1.0e6 / average_frame_time);
        }
        last_frame_count = state.timestamp;
    }
}

#endif  // AP_SIM_AIRSIM_ENABLED
