/* Host software-in-the-loop simulator.
 *
 * Runs the flight software from firmware/src against the vehicle physics
 * and sensor models in firmware/sim, and streams the flight computer's
 * telemetry frames over UDP to the ground station.
 *
 *   ./build/sim [--udp HOST:PORT] [--realtime] [--loss P] [--seed N]
 *               [--csv FILE] [--check] [--quiet]
 */
#include <arpa/inet.h>
#include <netdb.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "flight.h"
#include "telemetry.h"
#include "vehicle.h"

#define TICK_MS   10   /* 100 Hz control loop */
#define TLM_EVERY 5    /* 20 Hz downlink */

int main(int argc, char **argv)
{
    double imu_fail_t = -1.0;     /* s after ignition; IMU reports failure from then on */
    double eject_spike_m = 0.0;   /* baro reads this many m low right after each ejection, decaying over 0.3 s */
    double last_eject_t = -1e9;
    const char *udp = NULL, *csv_path = NULL;
    int realtime = 0, quiet = 0, check = 0;
    double loss = 0.0;
    uint64_t seed = 0;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--udp") && i + 1 < argc) udp = argv[++i];
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv_path = argv[++i];
        else if (!strcmp(argv[i], "--loss") && i + 1 < argc) loss = atof(argv[++i]);
        else if (!strcmp(argv[i], "--seed") && i + 1 < argc) seed = strtoull(argv[++i], NULL, 10);
        else if (!strcmp(argv[i], "--realtime")) realtime = 1;
        else if (!strcmp(argv[i], "--quiet")) quiet = 1;
        else if (!strcmp(argv[i], "--imu-fail") && i + 1 < argc) imu_fail_t = atof(argv[++i]);
        else if (!strcmp(argv[i], "--eject-spike") && i + 1 < argc) eject_spike_m = atof(argv[++i]);
        else if (!strcmp(argv[i], "--check")) check = 1;
        else { fprintf(stderr, "unknown arg: %s\n", argv[i]); return 2; }
    }

    int sock = -1;
    struct sockaddr_in dst = {0};
    if (udp) {
        char host[256];
        const char *colon = strrchr(udp, ':');
        if (!colon) { fprintf(stderr, "--udp expects HOST:PORT\n"); return 2; }
        snprintf(host, sizeof host, "%.*s", (int)(colon - udp), udp);
        dst.sin_family = AF_INET;
        dst.sin_port = htons((uint16_t)atoi(colon + 1));
        struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_DGRAM }, *res;
        if (getaddrinfo(host, NULL, &hints, &res) != 0) {
            fprintf(stderr, "cannot resolve %s\n", host);
            return 2;
        }
        dst.sin_addr = ((struct sockaddr_in *)res->ai_addr)->sin_addr;
        freeaddrinfo(res);
        sock = socket(AF_INET, SOCK_DGRAM, 0);
    }

    FILE *csv = csv_path ? fopen(csv_path, "w") : NULL;
    if (csv) fprintf(csv, "t,true_h,true_v,est_h,est_v,accel,baro,state\n");

    vehicle_t r;
    vehicle_init(&r, seed);
    flight_t fc;
    flight_init(&fc, (float)VEH_PAD_ALT_MSL);

    double true_apogee = 0.0, true_apogee_t = 0.0;
    unsigned sent = 0, dropped = 0;
    flight_state_t last = FS_PAD;

    for (long tick = 0; tick < 200000 && fc.state != FS_LANDED; tick++) {
        vehicle_step(&r, TICK_MS / 1000.0);
        if (r.h > true_apogee) { true_apogee = r.h; true_apogee_t = r.t; }

        sensors_t s;
        vehicle_sense(&r, &s);
        if (imu_fail_t >= 0 && r.t - VEH_IGNITION_T >= imu_fail_t) { s.imu_ok = 0; s.accel_z = 0.0f; }
        if (eject_spike_m > 0 && r.t - last_eject_t < 0.3)
            s.baro_alt -= (float)(eject_spike_m * (1.0 - (r.t - last_eject_t) / 0.3));
        if (flight_step(&fc, &s, TICK_MS)) {
            vehicle_deploy(&r, fc.state);
            last_eject_t = r.t;
        }

        if (fc.state != last && !quiet)
            printf("T%+7.2fs  %-6s -> %-6s  est_h=%7.1f m  true_h=%7.1f m\n",
                   r.t - VEH_IGNITION_T, flight_state_name(last), flight_state_name(fc.state), fc.kf.h, r.h);
        last = fc.state;

        if (csv)
            fprintf(csv, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n", r.t, r.h, r.v,
                    fc.kf.h, fc.kf.v, s.accel_z, s.baro_alt - VEH_PAD_ALT_MSL, fc.state);

        if (tick % TLM_EVERY == 0 || fc.state == FS_LANDED) {
            tlm_frame_t f;
            uint8_t buf[TLM_PACKET_LEN];
            flight_frame(&fc, &s, &f);
            tlm_encode(&f, buf, sizeof buf);
            fc.seq++;
            if (vehicle_rand(&r) < loss) dropped++;
            else if (sock >= 0) {
                sendto(sock, buf, sizeof buf, 0, (struct sockaddr *)&dst, sizeof dst);
                sent++;
            }
        }
        if (realtime) usleep(TICK_MS * 1000);
    }

    double det_err = fabs(fc.apogee_alt - true_apogee);
    double det_lag = fc.apogee_ms ? (fc.apogee_ms / 1000.0) - true_apogee_t : 0;
    printf("true apogee %.1f m @ T+%.2fs | detected peak %.1f m, deploy lag %.2fs | landed=%s\n",
           true_apogee, true_apogee_t - VEH_IGNITION_T, fc.apogee_alt, det_lag,
           fc.state == FS_LANDED ? "yes" : "no");
    if (sock >= 0) printf("telemetry: %u sent, %u dropped (injected)\n", sent, dropped);

    if (csv) fclose(csv);
    if (sock >= 0) close(sock);
    if (fc.state != FS_LANDED) return 1;
    /* --check: regression gate used in CI */
    if (check && (!fc.apogee_ms || det_err > 3.0 || fabs(det_lag) > 0.5)) {
        fprintf(stderr, "CHECK FAILED: apogee err %.2f m, lag %.2f s\n", det_err, det_lag);
        return 1;
    }
    return 0;
}
