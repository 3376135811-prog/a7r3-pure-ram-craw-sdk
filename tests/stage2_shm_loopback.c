/*
 * stage2_shm_loopback.c — Dual-Process Pure-RAM Stage 2 Shared-Memory Protocol Loopback Test
 *
 * Exercises two independent OS processes (`fork()` + `mmap(MAP_SHARED | MAP_ANONYMOUS)`)
 * acting as:
 *   - Parent: Linux consumer (`im.elf` side)
 *   - Child : LIRO remote peer
 *
 * Verifies ABI invariants (128B `A7R3CrawRingCtrl` 2x64B cache-line layout, field offsets,
 * little-endian byte order) in BOTH processes and runs all 5 Stage 2 protocol scenarios:
 *   1. Normal Handshake & Echo (`IDLE -> ARMED -> RUNNING -> IDLE`)
 *   2. Stale Response Rejection (wrong session_id / stale seq_num)
 *   3. Bad Length Rejection (`payload_len > sizeof(payload)` & empty PING payload -> IDLE)
 *   4. Peer Exit & Timeout-to-Disabled (`_exit(0)` -> ~150ms timeout -> IDLE + DISARM + waitpid)
 *   5. Duplicate Start Idempotency (`ERR_DUP_START` preserves session, subsequent PING/STOP OK)
 *
 * Compiles cleanly on macOS and ARM Linux / QEMU with zero disk I/O.
 * License: MIT License
 */

#if defined(__APPLE__)
#define _DARWIN_C_SOURCE 1
#else
#define _GNU_SOURCE 1
#endif
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "../include/a7r3_craw_protocol.h"

#if defined(__GNUC__) || defined(__clang__)
#define SHM_LOAD_ACQ(ptr)       __atomic_load_n((ptr), __ATOMIC_ACQUIRE)
#define SHM_STORE_REL(ptr, val) __atomic_store_n((ptr), (val), __ATOMIC_RELEASE)
#else
#define SHM_LOAD_ACQ(ptr)       (*(ptr))
#define SHM_STORE_REL(ptr, val) (*(ptr) = (val))
#endif

#define STAGE2_PROTO_VERSION    1U
#define STAGE2_PAYLOAD_CAP      4096U
#define STAGE2_TIMEOUT_MS       150U

typedef enum Stage2Cmd {
    STAGE2_CMD_NONE        = 0,
    STAGE2_CMD_START       = 1,
    STAGE2_CMD_PING        = 2,
    STAGE2_CMD_STOP        = 3,
    STAGE2_CMD_FAULT_STALE = 4, /* Fault-injection: peer emits stale response before fresh one */
    STAGE2_CMD_DROP_STALE  = 5, /* Fault-injection: peer emits ONLY stale response */
    STAGE2_CMD_DIE         = 6  /* Fault-injection: peer exits abruptly without replying */
} Stage2Cmd;

typedef enum Stage2Status {
    STAGE2_OK               = 0,
    STAGE2_ERR_BAD_VERSION  = 1,
    STAGE2_ERR_BAD_LEN      = 2,
    STAGE2_ERR_BAD_CHECKSUM = 3,
    STAGE2_ERR_DUP_START    = 4,
    STAGE2_ERR_BAD_STATE    = 5,
    STAGE2_ERR_TIMEOUT      = 6
} Stage2Status;

typedef struct A7R3Stage2Req {
    uint32_t proto_version;
    uint32_t session_id;
    uint32_t seq_num;
    uint32_t cmd;
    uint32_t payload_len;
    uint32_t payload_checksum;
    uint32_t req_doorbell; /* Published last with __ATOMIC_RELEASE */
} A7R3Stage2Req;

typedef struct A7R3Stage2Resp {
    uint32_t proto_version;
    uint32_t echo_session_id;
    uint32_t echo_seq_num;
    uint32_t status;
    uint32_t echo_checksum;
    uint32_t peer_state;
    uint32_t resp_doorbell; /* Published last with __ATOMIC_RELEASE */
} A7R3Stage2Resp;

typedef struct A7R3Stage2ShmRegion {
    _Alignas(64) A7R3CrawRingCtrl ctrl;
    _Alignas(64) A7R3Stage2Req    req;
    _Alignas(64) A7R3Stage2Resp   resp;
    _Alignas(64) uint8_t          payload[STAGE2_PAYLOAD_CAP];
    volatile uint32_t             peer_ready;
    volatile uint32_t             peer_abi_ok;
} A7R3Stage2ShmRegion;

_Static_assert(sizeof(A7R3CrawRingCtrl) == 128U, "ctrl must be 128B");
_Static_assert(offsetof(A7R3CrawRingCtrl, host_cmd) == 64U, "host_cmd must be at +0x40");
_Static_assert((offsetof(A7R3Stage2ShmRegion, req) % 64U) == 0U, "req must be 64B aligned");
_Static_assert((offsetof(A7R3Stage2ShmRegion, resp) % 64U) == 0U, "resp must be 64B aligned");
_Static_assert((offsetof(A7R3Stage2ShmRegion, payload) % 64U) == 0U, "payload must be 64B aligned");

static uint32_t fnv1a_32(const uint8_t *data, uint32_t len) {
    uint32_t h = 2166136261UL;
    for (uint32_t i = 0U; i < len; ++i) {
        h ^= (uint32_t)data[i];
        h *= 16777619UL;
    }
    return h;
}

static uint64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void sleep_1ms(void) {
    struct timespec ts = { 0, 1000000L };
    nanosleep(&ts, NULL);
}

static bool verify_abi_invariants(const char *role_name) {
    uint32_t endian_word = 0x01020304UL;
    uint8_t  first_byte  = 0U;
    memcpy(&first_byte, &endian_word, 1U);

    if (sizeof(A7R3CrawRingCtrl) != 128U ||
        offsetof(A7R3CrawRingCtrl, magic) != 0x00U ||
        offsetof(A7R3CrawRingCtrl, state) != 0x04U ||
        offsetof(A7R3CrawRingCtrl, write_seq) != 0x18U ||
        offsetof(A7R3CrawRingCtrl, host_cmd) != 0x40U ||
        offsetof(A7R3CrawRingCtrl, read_seq) != 0x48U ||
        first_byte != 0x04U) {
        fprintf(stderr, "FAIL [%s]: ABI invariant mismatch (size=%zu endian=0x%02x)\n",
                role_name, sizeof(A7R3CrawRingCtrl), first_byte);
        return false;
    }
    return true;
}

/* ============================================================================
 * Child Process: Simulated LIRO Remote Peer
 * ============================================================================ */

static void publish_resp(A7R3Stage2ShmRegion *shm,
                         uint32_t next_db,
                         uint32_t session_id,
                         uint32_t seq_num,
                         uint32_t status,
                         uint32_t echo_csum,
                         uint32_t peer_state) {
    shm->resp.proto_version   = STAGE2_PROTO_VERSION;
    shm->resp.echo_session_id = session_id;
    shm->resp.echo_seq_num    = seq_num;
    shm->resp.status          = status;
    shm->resp.echo_checksum   = echo_csum;
    shm->resp.peer_state      = peer_state;
    SHM_STORE_REL(&shm->resp.resp_doorbell, next_db);
}

static int run_liro_peer(A7R3Stage2ShmRegion *shm) {
    if (!verify_abi_invariants("LIRO-peer")) {
        SHM_STORE_REL(&shm->peer_abi_ok, 0U);
        SHM_STORE_REL(&shm->peer_ready, 1U);
        return 1;
    }
    SHM_STORE_REL(&shm->ctrl.magic, A7R3_RING_CTRL_MAGIC);
    SHM_STORE_REL(&shm->ctrl.state, (uint32_t)A7R3_REC_IDLE);
    SHM_STORE_REL(&shm->peer_abi_ok, 1U);
    SHM_STORE_REL(&shm->peer_ready, 1U);

    uint32_t seen_req_db     = 0U;
    uint32_t next_resp_db    = 1U;
    bool     session_active  = false;
    uint32_t active_session  = 0U;
    uint32_t peer_state      = (uint32_t)A7R3_REC_IDLE;

    for (;;) {
        uint32_t cur_db = SHM_LOAD_ACQ(&shm->req.req_doorbell);
        if (cur_db == seen_req_db) {
            sleep_1ms();
            continue;
        }
        seen_req_db = cur_db;

        uint32_t ver   = shm->req.proto_version;
        uint32_t sid   = shm->req.session_id;
        uint32_t seq   = shm->req.seq_num;
        uint32_t cmd   = shm->req.cmd;
        uint32_t plen  = shm->req.payload_len;
        uint32_t psum  = shm->req.payload_checksum;

        if (cmd == (uint32_t)STAGE2_CMD_DIE) {
            /* Abruptly terminate without replying or updating ctrl.state */
            _exit(0);
        }

        if (ver != STAGE2_PROTO_VERSION) {
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_ERR_BAD_VERSION, 0U, peer_state);
            continue;
        }

        if (plen > STAGE2_PAYLOAD_CAP ||
            ((cmd == (uint32_t)STAGE2_CMD_PING || cmd == (uint32_t)STAGE2_CMD_FAULT_STALE) &&
             plen == 0U)) {
            /* Do NOT read OOB beyond STAGE2_PAYLOAD_CAP */
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_ERR_BAD_LEN, 0U, peer_state);
            continue;
        }

        uint32_t calc_sum = fnv1a_32(shm->payload, plen);
        if (calc_sum != psum) {
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_ERR_BAD_CHECKSUM, calc_sum, peer_state);
            continue;
        }

        if (cmd == (uint32_t)STAGE2_CMD_START) {
            if (session_active) {
                /* Preserve active session & state; reject duplicate start cleanly */
                publish_resp(shm, next_resp_db++, sid, seq, STAGE2_ERR_DUP_START, calc_sum, peer_state);
                continue;
            }
            session_active = true;
            active_session = sid;
            peer_state     = (uint32_t)A7R3_REC_ARMED;
            SHM_STORE_REL(&shm->ctrl.state, peer_state);
            peer_state     = (uint32_t)A7R3_REC_RUNNING;
            SHM_STORE_REL(&shm->ctrl.state, peer_state);
            SHM_STORE_REL(&shm->ctrl.write_seq, 1U);
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_OK, calc_sum, peer_state);
            continue;
        }

        if (cmd == (uint32_t)STAGE2_CMD_PING) {
            if (!session_active || sid != active_session) {
                publish_resp(shm, next_resp_db++, sid, seq, STAGE2_ERR_BAD_STATE, calc_sum, peer_state);
                continue;
            }
            uint32_t ws = SHM_LOAD_ACQ(&shm->ctrl.write_seq) + 1U;
            SHM_STORE_REL(&shm->ctrl.write_seq, ws);
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_OK, calc_sum, peer_state);
            continue;
        }

        if (cmd == (uint32_t)STAGE2_CMD_FAULT_STALE) {
            /* Emit 2 stale replies (old session, then old seq), then valid fresh reply */
            publish_resp(shm, next_resp_db++, sid - 1U, seq, STAGE2_OK, calc_sum, peer_state);
            sleep_1ms();
            publish_resp(shm, next_resp_db++, sid, seq - 1U, STAGE2_OK, calc_sum, peer_state);
            sleep_1ms();
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_OK, calc_sum, peer_state);
            continue;
        }

        if (cmd == (uint32_t)STAGE2_CMD_DROP_STALE) {
            /* Emit ONLY an outdated session reply so consumer must reject it and time out */
            publish_resp(shm, next_resp_db++, sid - 1U, seq - 1U, STAGE2_OK, calc_sum, peer_state);
            continue;
        }

        if (cmd == (uint32_t)STAGE2_CMD_STOP) {
            session_active = false;
            active_session = 0U;
            peer_state     = (uint32_t)A7R3_REC_IDLE;
            SHM_STORE_REL(&shm->ctrl.state, peer_state);
            publish_resp(shm, next_resp_db++, sid, seq, STAGE2_OK, calc_sum, peer_state);
            continue;
        }
    }
}

/* ============================================================================
 * Parent Process: Simulated Linux Consumer (`im.elf`) Client Helpers
 * ============================================================================ */

typedef struct ConsumerSession {
    A7R3Stage2ShmRegion *shm;
    uint32_t             next_req_db;
    uint32_t             last_resp_db;
    uint32_t             stale_rejected;
    uint32_t             local_state;
} ConsumerSession;

static Stage2Status send_and_wait(ConsumerSession *cs,
                                  uint32_t session_id,
                                  uint32_t seq_num,
                                  uint32_t cmd,
                                  const uint8_t *data,
                                  uint32_t payload_len,
                                  uint32_t timeout_ms,
                                  A7R3Stage2Resp *out_resp) {
    A7R3Stage2ShmRegion *shm = cs->shm;
    if (data != NULL && payload_len > 0U && payload_len <= STAGE2_PAYLOAD_CAP) {
        memcpy(shm->payload, data, payload_len);
    }
    uint32_t csum = (payload_len <= STAGE2_PAYLOAD_CAP && data != NULL)
                        ? fnv1a_32(data, payload_len)
                        : 0xDEADBEEFUL;

    shm->req.proto_version    = STAGE2_PROTO_VERSION;
    shm->req.session_id       = session_id;
    shm->req.seq_num          = seq_num;
    shm->req.cmd              = cmd;
    shm->req.payload_len      = payload_len;
    shm->req.payload_checksum = csum;
    SHM_STORE_REL(&shm->req.req_doorbell, ++cs->next_req_db);

    const uint64_t deadline = monotonic_ms() + (uint64_t)timeout_ms;
    while (monotonic_ms() < deadline) {
        uint32_t rdb = SHM_LOAD_ACQ(&shm->resp.resp_doorbell);
        if (rdb != cs->last_resp_db) {
            A7R3Stage2Resp r = shm->resp;
            cs->last_resp_db = rdb;
            if (r.proto_version != STAGE2_PROTO_VERSION ||
                r.echo_session_id != session_id ||
                r.echo_seq_num != seq_num) {
                /* Reject stale / mismatched response and keep waiting until deadline */
                cs->stale_rejected++;
                continue;
            }
            if (out_resp) {
                *out_resp = r;
            }
            return (Stage2Status)r.status;
        }
        sleep_1ms();
    }

    /* Timeout Fail-Closed: force local + shared control state back to disabled */
    SHM_STORE_REL(&shm->ctrl.host_cmd, (uint32_t)A7R3_CMD_DISARM);
    SHM_STORE_REL(&shm->ctrl.state,    (uint32_t)A7R3_REC_IDLE);
    cs->local_state = (uint32_t)A7R3_REC_IDLE;
    return STAGE2_ERR_TIMEOUT;
}

static int wait_peer_ready(A7R3Stage2ShmRegion *shm, uint32_t timeout_ms) {
    const uint64_t deadline = monotonic_ms() + (uint64_t)timeout_ms;
    while (monotonic_ms() < deadline) {
        if (SHM_LOAD_ACQ(&shm->peer_ready) != 0U) {
            return (SHM_LOAD_ACQ(&shm->peer_abi_ok) == 1U) ? 0 : -1;
        }
        sleep_1ms();
    }
    return -1;
}

static int spawn_peer(A7R3Stage2ShmRegion *shm, pid_t *out_pid) {
    SHM_STORE_REL(&shm->peer_ready, 0U);
    SHM_STORE_REL(&shm->peer_abi_ok, 0U);
    pid_t pid = fork();
    if (pid < 0) {
        perror("fork");
        return -1;
    }
    if (pid == 0) {
        _exit(run_liro_peer(shm));
    }
    if (wait_peer_ready(shm, 1000U) != 0) {
        fprintf(stderr, "FAIL: LIRO peer did not become ready\n");
        return -1;
    }
    *out_pid = pid;
    return 0;
}

static void kill_and_reap(pid_t pid) {
    if (pid > 0) {
        (void)kill(pid, SIGKILL);
        int st = 0;
        (void)waitpid(pid, &st, 0);
    }
}

int main(void) {
    printf("=== Sony A7R3 Stage 2 Dual-Process Shared-Memory Loopback ===\n");
    if (!verify_abi_invariants("Linux-consumer")) {
        return 1;
    }

    const size_t map_len = (sizeof(A7R3Stage2ShmRegion) + 4095U) & ~4095U;
    void *raw = mmap(NULL, map_len, PROT_READ | PROT_WRITE,
                     MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (raw == MAP_FAILED) {
        perror("mmap MAP_SHARED");
        return 1;
    }
    memset(raw, 0, map_len);
    A7R3Stage2ShmRegion *shm = (A7R3Stage2ShmRegion *)raw;

    pid_t peer_pid = -1;
    if (spawn_peer(shm, &peer_pid) != 0) {
        munmap(raw, map_len);
        return 1;
    }

    ConsumerSession cs;
    memset(&cs, 0, sizeof(cs));
    cs.shm         = shm;
    cs.local_state = (uint32_t)A7R3_REC_IDLE;

    const uint8_t sample_msg[64] = "A7R3_STAGE2_SHM_LOOPBACK_PAYLOAD_V1";
    A7R3Stage2Resp resp;

    /* Scenario 1: Normal handshake, checksum echo, IDLE -> ARMED/RUNNING -> IDLE */
    Stage2Status st = send_and_wait(&cs, 100U, 1U, STAGE2_CMD_START,
                                    sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK || resp.echo_session_id != 100U || resp.echo_seq_num != 1U ||
        resp.echo_checksum != fnv1a_32(sample_msg, 32U) ||
        SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_RUNNING) {
        fprintf(stderr, "FAIL [Scenario 1]: start handshake failed (st=%d state=%u)\n",
                (int)st, SHM_LOAD_ACQ(&shm->ctrl.state));
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    st = send_and_wait(&cs, 100U, 2U, STAGE2_CMD_PING,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK || resp.echo_seq_num != 2U ||
        SHM_LOAD_ACQ(&shm->ctrl.write_seq) < 2U) {
        fprintf(stderr, "FAIL [Scenario 1]: ping echo failed\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    st = send_and_wait(&cs, 100U, 3U, STAGE2_CMD_STOP,
                       sample_msg, 16U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK || SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_IDLE) {
        fprintf(stderr, "FAIL [Scenario 1]: stop transition to IDLE failed\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    printf("  [PASS] Scenario 1: Normal handshake & checksum echo (RUNNING -> IDLE)\n");

    /* Scenario 2: Stale response rejection (old session/seq skipped; drop-only times out to IDLE) */
    uint32_t before_rejected = cs.stale_rejected;
    st = send_and_wait(&cs, 200U, 10U, STAGE2_CMD_START,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK) {
        fprintf(stderr, "FAIL [Scenario 2]: session start failed\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    st = send_and_wait(&cs, 200U, 11U, STAGE2_CMD_FAULT_STALE,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK || resp.echo_session_id != 200U || resp.echo_seq_num != 11U ||
        (cs.stale_rejected - before_rejected) != 2U) {
        fprintf(stderr, "FAIL [Scenario 2]: stale responses not filtered (rejected=%u st=%d)\n",
                cs.stale_rejected - before_rejected, (int)st);
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    before_rejected = cs.stale_rejected;
    st = send_and_wait(&cs, 200U, 12U, STAGE2_CMD_DROP_STALE,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_ERR_TIMEOUT || (cs.stale_rejected - before_rejected) < 1U ||
        SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_IDLE ||
        cs.local_state != (uint32_t)A7R3_REC_IDLE) {
        fprintf(stderr, "FAIL [Scenario 2]: drop-stale did not reject and time out to IDLE\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    /* Cleanly stop peer session state before Scenario 3 */
    st = send_and_wait(&cs, 200U, 13U, STAGE2_CMD_STOP,
                       sample_msg, 16U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK) {
        fprintf(stderr, "FAIL [Scenario 2]: cleanup stop failed\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    printf("  [PASS] Scenario 2: Stale session/seq responses rejected; timeout -> IDLE\n");

    /* Scenario 3: Bad length rejection (oversize > 4096 and zero-length PING) */
    st = send_and_wait(&cs, 300U, 20U, STAGE2_CMD_PING,
                       sample_msg, STAGE2_PAYLOAD_CAP + 64U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_ERR_BAD_LEN || resp.echo_session_id != 300U || resp.echo_seq_num != 20U ||
        SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_IDLE) {
        fprintf(stderr, "FAIL [Scenario 3]: oversize payload_len not rejected (st=%d)\n", (int)st);
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    st = send_and_wait(&cs, 300U, 21U, STAGE2_CMD_PING,
                       sample_msg, 0U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_ERR_BAD_LEN || SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_IDLE) {
        fprintf(stderr, "FAIL [Scenario 3]: empty PING payload not rejected (st=%d)\n", (int)st);
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    printf("  [PASS] Scenario 3: Bad payload lengths safely rejected with ERR_BAD_LEN\n");

    /* Scenario 5 (run before peer-kill, or respawn after): Duplicate start idempotency */
    st = send_and_wait(&cs, 400U, 30U, STAGE2_CMD_START,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK) {
        fprintf(stderr, "FAIL [Scenario 5]: initial start failed\n");
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    uint32_t seq_before_dup = SHM_LOAD_ACQ(&shm->ctrl.write_seq);
    st = send_and_wait(&cs, 401U, 31U, STAGE2_CMD_START,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_ERR_DUP_START ||
        SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_RUNNING ||
        SHM_LOAD_ACQ(&shm->ctrl.write_seq) != seq_before_dup) {
        fprintf(stderr, "FAIL [Scenario 5]: duplicate start corrupted active session (st=%d)\n",
                (int)st);
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    /* Original session 400 still pings and stops cleanly */
    st = send_and_wait(&cs, 400U, 32U, STAGE2_CMD_PING,
                       sample_msg, 32U, STAGE2_TIMEOUT_MS, &resp);
    if (st != STAGE2_OK) {
        fprintf(stderr, "FAIL [Scenario 5]: post-dup-start ping failed (st=%d)\n", (int)st);
        kill_and_reap(peer_pid);
        munmap(raw, map_len);
        return 1;
    }
    printf("  [PASS] Scenario 5: Duplicate START rejected (ERR_DUP_START), session intact\n");

    /* Scenario 4: Peer abrupt exit mid-session -> bounded timeout -> DISARM + IDLE + waitpid */
    const uint64_t t0 = monotonic_ms();
    st = send_and_wait(&cs, 400U, 33U, STAGE2_CMD_DIE,
                       sample_msg, 16U, STAGE2_TIMEOUT_MS, &resp);
    const uint64_t elapsed = monotonic_ms() - t0;
    int wait_st = 0;
    pid_t reaped = waitpid(peer_pid, &wait_st, 0);
    if (st != STAGE2_ERR_TIMEOUT || reaped != peer_pid || !WIFEXITED(wait_st) ||
        SHM_LOAD_ACQ(&shm->ctrl.state) != (uint32_t)A7R3_REC_IDLE ||
        SHM_LOAD_ACQ(&shm->ctrl.host_cmd) != (uint32_t)A7R3_CMD_DISARM ||
        cs.local_state != (uint32_t)A7R3_REC_IDLE ||
        elapsed < (STAGE2_TIMEOUT_MS - 30U) || elapsed > 2000U) {
        fprintf(stderr, "FAIL [Scenario 4]: peer exit recovery failed (st=%d state=%u elapsed=%llu)\n",
                (int)st, SHM_LOAD_ACQ(&shm->ctrl.state), (unsigned long long)elapsed);
        munmap(raw, map_len);
        return 1;
    }
    printf("  [PASS] Scenario 4: Peer exit -> bounded %llu ms timeout -> IDLE + DISARM + reaped\n",
           (unsigned long long)elapsed);

    munmap(raw, map_len);
    printf("=== Stage 2 Dual-Process Loopback: ALL 5 SCENARIOS PASSED ===\n");
    return 0;
}
