"""Connect the real Maix frame codec to the portable C controller via a host process."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parents[1] / 'maixcam2_rect_center'))
from vision.chassis import frame

# Keep host-only C out of the CCS source discovery path.
HARNESS = r"""
#include "track_remote.h"
#include "track_config.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    TrackControl car;
    TrackRemote remote = {0};
    TrackInput in = {.imu_ok=true, .line_ok=true, .black=0x18};
    track_init(&car, 0);
    unsigned step, count, black;
    float gyro;
    while (scanf("%u", &step) == 1) {
        if (step == 1) {
            assert(scanf("%u %u %f", &count, &black, &gyro) == 3);
            if (count == 0) {
                count = TRACK_WARMUP_MS / 10U + TRACK_CALIBRATION_SAMPLES + 10U;
            }
            for (unsigned i=0; i<count; ++i) {
                in.now_ms += 10;
                in.black = black;
                in.gyro_dps = gyro;
                remote_tick(&remote, &car, in.now_ms);
                track_update(&car, &in);
                assert(car.left_pwm <= (float)TRACK_MAX_PWM && car.left_pwm >= -(float)TRACK_MAX_PWM);
                assert(car.right_pwm <= (float)TRACK_MAX_PWM && car.right_pwm >= -(float)TRACK_MAX_PWM);
            }
            printf("%s %s %d %d %d %d\n", track_state_name(car.state), track_error_name(car.error),
                   car.target_laps, car.corners, (int)car.left_pwm, (int)car.right_pwm);
        } else if (step == 2) {
            remote_stop(&remote, &car, in.now_ms);
            puts("K1");
        } else {
            unsigned byte;
            uint8_t reply[REMOTE_FRAME];
            assert(scanf("%u", &count) == 1);
            for (unsigned i=0; i<count; ++i) {
                assert(scanf("%u", &byte) == 1);
                if (remote_receive(&remote, &car, &in, byte, reply)) {
                    for (unsigned j=0; j<REMOTE_FRAME; ++j) { printf("%02x", reply[j]); }
                }
            }
            puts("");
        }
        fflush(stdout);
    }
}
"""


def check(process):
    def invoke(*fields):
        print(*fields, file=process.stdin, flush=True)
        line = process.stdout.readline()
        assert line, 'simulation exited'
        return line.strip()

    def send(data):
        return bytes.fromhex(invoke(0, len(data), *data))

    def command(op, arg=0, response='A', value=1):
        result = send(frame(session, op, arg))
        assert result == frame(session, response, value), (session, op, result, response, value)

    def advance(ticks, black=24, gyro=0):
        return invoke(1, ticks, black, gyro)

    session = 1
    command('P', 1)
    command('G', 1, 'B', 0)
    command('S', 0, 'S', 0)
    assert advance(0).startswith('READY')
    command('G', 0, 'X', 0)
    session = 7
    advance(1, 0)
    command('P', 1)
    command('G', 3, 'B', 0)
    advance(1)
    command('G', 3, 'X', 0)
    for session in (2, 3):
        command('P', session)
        command('G', 1, 'B', 0)
        assert advance(1).startswith('READY')
    session = 4
    assert not send(frame(session, 'P', 4)[:-1])
    command('P', 4)
    bad = bytearray(frame(session, 'G'))
    bad[3] ^= 1
    assert not send(bad)
    assert advance(1).startswith('READY')
    command('G', 5, 'R', 32)
    assert advance(1).endswith('18 18')
    command('G', 2, 'R', 32)
    assert advance(1).endswith('36 36')
    assert advance(58).startswith('FOLLOW')
    assert advance(1).startswith('FAULT LINK 1 0 0 0')
    command('G', 0, 'X', 0)


def laps(process):
    def invoke(*fields):
        print(*fields, file=process.stdin, flush=True)
        line = process.stdout.readline()
        assert line
        return line.strip()

    assert invoke(1, 0, 24, 0).startswith('READY')
    for session, (task, n) in enumerate([(1, i) for i in range(1, 6)] + [(4, 1), (5, 2)], 10):
        def send(op, arg=0):
            data = frame(session, op, arg)
            return bytes.fromhex(invoke(0, 6, *data))

        assert send('P', task) == frame(session, 'A', 1)
        assert send('G', n if task == 1 else 5) == frame(session, 'R', n << 5)
        for corner in range(n * 4):
            for _ in range(2):
                assert send('H') == frame(session, 'R', (n << 5) | corner)
                assert invoke(1, 30, 24, 0).startswith('FOLLOW')
            assert invoke(1, 3, 240, 0).startswith('ADVANCE')
            assert invoke(1, 22, 24, 0).startswith('TURN')
            for _ in range(4):
                send('H')
                invoke(1, 25, 24, 90)
            state = invoke(1, 10, 24, 0)
            assert state.startswith('RETURN' if corner+1 == n*4 else 'FOLLOW'), state
        send('H')
        invoke(1, 35, 24, 0)
        send('H')
        assert invoke(1, 35, 24, 0) == 'DONE NONE %d %d 0 0' % (n, n*4)
        assert send('G') == frame(session, 'D', n)
        assert send('S') == frame(session, 'S')
        print('PASS Q%d N%d' % (task, n))
    session += 1
    send('P', 1)
    assert send('G') == frame(session, 'R', 32)
    invoke(2)
    assert send('G') == frame(session, 'X')
    assert invoke(1, 1, 24, 0) == 'READY NONE 1 0 0 0'


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'check.exe'
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I.',
                        'track_control.c', 'track_remote.c', '-x', 'c', '-', '-lm', '-o', exe],
                       cwd=ROOT, input=HARNESS, text=True, check=True)
        for test in (check, laps):
            with subprocess.Popen([exe], text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
                try:
                    test(proc)
                finally:
                    proc.stdin.close()
                assert proc.wait(timeout=5) == 0
        print('PASS CRC, resync, timing, remote stop and task constraints')
