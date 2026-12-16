"""Connect the real Maix frame codec to the portable C controller via a host process."""
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parents[1] / 'maixcam2_rect_center'))
from vision.chassis import Chassis, frame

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
                assert(car.left_pwm <= (float)TRACK_MAX_PWM && car.left_pwm >= 0);
                assert(car.right_pwm <= (float)TRACK_MAX_PWM && car.right_pwm >= 0);
                if (car.state != TRACK_FOLLOW) {
                    assert(car.left_pwm == 0 && car.right_pwm == 0);
                }
            }
            printf("%s %s %d %d %d %d\n", track_state_name(car.state), track_error_name(car.error),
                   car.target_laps, car.completed_laps, (int)car.left_pwm, (int)car.right_pwm);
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
                    uint8_t timing[REMOTE_TIMING];
                    if (remote_timing(&car, reply, timing)) {
                        for (unsigned j=0; j<REMOTE_TIMING; ++j) { printf("%02x", timing[j]); }
                    }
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
    command('G', 3, 'W', 3)
    assert advance(10, 0).endswith('0 0')
    command('S', 0, 'S', 0)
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
    command('G', 5, 'W', 1)
    assert advance(1, 0xFF).startswith('MARK')
    assert advance(1, 0xFF).startswith('FOLLOW')
    assert advance(1).endswith('18 18')
    command('G', 2, 'R', 32)
    assert advance(1).endswith('36 36')
    assert advance(58).startswith('FOLLOW')
    assert advance(1).startswith('FAULT LINK 1 0 0 0')
    command('G', 0, 'X', 0)


class Bridge:
    """Byte-for-byte transport between the real Python and C state machines."""
    def __init__(self, process):
        self.proc = process
        self.rx = bytearray()
        self.tick = 0
        assert self.invoke(1, 0, 24, 0).startswith('READY')

    def invoke(self, *fields):
        print(*fields, file=self.proc.stdin, flush=True)
        line = self.proc.stdout.readline()
        assert line, 'controller exited'
        return line.strip()

    def write(self, data):
        self.rx.extend(bytes.fromhex(self.invoke(0, len(data), *data)))
        return len(data)

    def available(self, timeout):
        return len(self.rx)

    def read(self, n, timeout):
        out = self.rx[:n]
        del self.rx[:n]
        return out

    def select(self, task, laps):
        class Config:
            CHASSIS_Q1_LAPS = laps
            CHASSIS_LOST_S = .5
            CHASSIS_WAIT_S = 5.
        self.car = Chassis(Config, self)
        self.car.session = self.tick % 65535
        self.car.select('Q%d' % task, self.tick / 100.)
        self.reason = None
        self.poll()
        self.poll()
        assert self.car.phase == 'MARK', self.car.phase

    def poll(self):
        now = self.tick / 100.
        result = dict(captured_at=now, valid=True, aim_valid=True, ref_mm=0)
        self.reason = self.car.poll(now, result, True)
        if self.reason:
            self.car.stop(self.reason)

    def step(self, ticks, bits=0x18, rate=0):
        while ticks:
            count = min(10, ticks)
            self.tick += count
            state = self.invoke(1, count, bits, rate)
            if not self.reason:
                self.poll()
            ticks -= count
        return state


def laps(process):
    b = Bridge(process)
    for task, n in [(1, i) for i in range(1, 6)] + [(4, 1), (5, 2)]:
        b.select(task, n)
        # Three black probes and an isolated fourth hit do not start the car.
        assert b.step(3, 0x38).startswith('MARK')
        assert b.step(1, 0x55).startswith('MARK')
        assert b.step(1, 0x18).startswith('MARK')
        assert b.step(2, 0x3C).startswith('FOLLOW')
        start = b.tick
        for lap in range(n):
            assert b.step(50, 0xff).startswith('FOLLOW NONE %d %d' % (n, lap))
            b.step(5)  # Brief flicker on the same stripe.
            assert b.step(5, 0xF0).startswith('FOLLOW NONE %d %d' % (n, lap))
            b.step(30)
            # No gyro cues in Q1. Q4 and Q5 take opposite semicircles.
            if task != 1:
                for bend in range(2):
                    direction = 1 if task == 4 else -1
                    b.step(300, 0x60 if direction == 1 else 0x06, 60*direction)
                    assert b.step(50).startswith('FOLLOW NONE %d %d' % (n, lap))
                    assert len(b.car.timing.exits) == lap*2 + bend+1
                    assert b.car.completed == lap
            b.step(1, 0xFF)
            b.step(3)
            assert b.step(1, 0x55).startswith('FOLLOW')
            state = b.step(1, 0x55)
            if lap + 1 < n:
                assert state.startswith('FOLLOW NONE %d %d' % (n, lap+1)), state
        assert state == 'DONE NONE %d %d 0 0' % (n, n), state
        finish = (b.tick - start)*10
        b.step(30, 0xFF)
        assert b.reason.startswith('DONE'), b.reason
        assert b.car.timing.finish_ms == finish
        assert len(b.car.timing.exits) == (0 if task == 1 else 2*n)
        print('PASS Q%d N%d black stripe start + %d returns' % (task, n, n))


def protection(process):
    b = Bridge(process)
    b.select(1, 1)
    assert b.step(10).startswith('MARK')
    b.invoke(2)
    assert b.step(2, 0xFF).startswith('READY')
    b.select(1, 1)
    assert b.step(2, 0xFF).startswith('FOLLOW')
    assert b.step(540, 0xFF).startswith('FOLLOW')
    assert b.step(5, 0).startswith('FOLLOW')
    assert b.step(4, 0xFF).startswith('FOLLOW')
    b.step(100)
    assert b.step(200, 0).startswith('FAULT LOST')


def no_mark(process):
    b = Bridge(process)
    b.select(4, 1)
    assert b.step(499).startswith('MARK')
    assert b.step(1).startswith('FAULT MARK')
    b.step(30)
    assert b.reason == 'NO MARK'


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'check.exe'
        subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I.',
                        'track_control.c', 'track_remote.c', '-x', 'c', '-', '-lm', '-o', exe],
                       cwd=ROOT, input=HARNESS, text=True, check=True)
        for test in (check, laps, protection, no_mark):
            with subprocess.Popen([exe], text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
                try:
                    test(proc)
                finally:
                    proc.stdin.close()
                assert proc.wait(timeout=5) == 0
        print('PASS CRC, resync, timing, remote stop and task constraints')
