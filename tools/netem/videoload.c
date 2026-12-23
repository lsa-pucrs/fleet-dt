/*
 * videoload.c: constant-rate UDP traffic that stands for the camera feeds.
 *
 *   fdt_videoload send HOST PORT KBIT STREAMS   streams of KBIT kbit/s each
 *   fdt_videoload sink PORT                     receives and counts
 *
 * The paper carries the stereo video outside MQTT, over the same link
 * (Section III). This tool loads the emulated link with that traffic; it
 * does not encode video. Datagrams carry 1200 bytes, paced every 2 ms.
 * The sink prints "end=video datagrams=N bytes=N" when it gets SIGTERM.
 */
#define _POSIX_C_SOURCE 200809L
#include <arpa/inet.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define DGRAM_BYTES 1200
#define PACE_NS     2000000L

static volatile sig_atomic_t stop_flag = 0;

static void on_term(int sig)
{
    (void)sig;
    stop_flag = 1;
}

static uint64_t mono_ns(void)
{
    struct timespec ts;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static int run_send(const char *host, int port, unsigned kbit, unsigned streams)
{
    struct sockaddr_in to;
    uint8_t            buf[DGRAM_BYTES];
    const int          fd = socket(AF_INET, SOCK_DGRAM, 0);

    memset(&to, 0, sizeof to);
    memset(buf, 0x5a, sizeof buf);
    to.sin_family = AF_INET;
    to.sin_port   = htons((uint16_t)port);
    if (fd < 0 || inet_pton(AF_INET, host, &to.sin_addr) != 1) {
        fprintf(stderr, "videoload: bad address %s\n", host);
        return 1;
    }
    /* Bytes owed per pacing interval, for all the streams together. */
    const double per_tick = (double)kbit * 1000.0 / 8.0 * (double)streams *
                            ((double)PACE_NS / 1e9);
    double       owed = 0.0;
    uint64_t     next = mono_ns();

    while (!stop_flag) {
        owed += per_tick;
        while (owed >= (double)DGRAM_BYTES) {
            /* A full socket buffer drops the datagram, as a link would. */
            (void)sendto(fd, buf, sizeof buf, MSG_DONTWAIT,
                         (const struct sockaddr *)&to, sizeof to);
            owed -= (double)DGRAM_BYTES;
        }
        next += (uint64_t)PACE_NS;
        const uint64_t now = mono_ns();
        if (next > now) {
            const struct timespec nap = { 0, (long)(next - now) };
            (void)nanosleep(&nap, NULL);
        } else {
            next = now;
        }
    }
    (void)close(fd);
    return 0;
}

static int run_sink(int port)
{
    struct sockaddr_in me;
    uint8_t            buf[2048];
    unsigned long long datagrams = 0, bytes = 0;
    const int          fd = socket(AF_INET, SOCK_DGRAM, 0);
    const struct timeval tv = { 0, 200000 };

    memset(&me, 0, sizeof me);
    me.sin_family      = AF_INET;
    me.sin_port        = htons((uint16_t)port);
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    if (fd < 0 || bind(fd, (const struct sockaddr *)&me, sizeof me) != 0) {
        perror("videoload: bind");
        return 1;
    }
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    while (!stop_flag) {
        const ssize_t n = recv(fd, buf, sizeof buf, 0);
        if (n > 0) {
            datagrams++;
            bytes += (unsigned long long)n;
        }
    }
    printf("end=video datagrams=%llu bytes=%llu\n", datagrams, bytes);
    (void)fflush(stdout);
    (void)close(fd);
    return 0;
}

int main(int argc, char **argv)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_term;
    (void)sigaction(SIGTERM, &sa, NULL);
    (void)sigaction(SIGINT, &sa, NULL);

    if (argc == 6 && strcmp(argv[1], "send") == 0) {
        return run_send(argv[2], atoi(argv[3]), (unsigned)strtoul(argv[4], NULL, 10),
                        (unsigned)strtoul(argv[5], NULL, 10));
    }
    if (argc == 3 && strcmp(argv[1], "sink") == 0) {
        return run_sink(atoi(argv[2]));
    }
    fprintf(stderr, "usage: %s send HOST PORT KBIT STREAMS | sink PORT\n", argv[0]);
    return 2;
}
