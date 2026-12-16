"""Build from source using the installed TI tools. Never reuse the imported Debug tree."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
ti = Path('D:/M0G3507')
sdk = ti / 'SDK/mspm0_sdk_2_02_00_05'
ccs = ti / 'CCS/ccs'
compiler = ccs / 'tools/compiler/ti-cgt-armllvm_5.1.1.LTS'
syscfg = ccs / 'utils/sysconfig_1.28.0/sysconfig_cli.bat'
source = sdk / 'source'
out = root / 'build'


def main():
    with tempfile.TemporaryDirectory() as temp:
        work = Path(temp)
        for pattern in ('*.c', '*.h', 'empty.syscfg'):
            for path in root.glob(pattern):
                shutil.copy(path, work)
        subprocess.run([syscfg, '-s', sdk / '.metadata/product.json', '--script',
                        'empty.syscfg', '-o', '.', '--compiler', 'ticlang'], cwd=work, check=True)
        startup = source / 'ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c'
        flags = [compiler / 'bin/tiarmclang.exe', '@device.opt', '-mcpu=cortex-m0plus',
                 '-mfloat-abi=soft', '-mthumb', '-O2', '-g', '-Wall', '-I.',
                 '-I' + str(source), '-I' + str(source / 'third_party/CMSIS/Core/Include')]
        subprocess.run([*flags, '-c', *sorted(p.name for p in work.glob('*.c')), startup],
                       cwd=work, check=True)
        subprocess.run([*flags, '-o', 'empty.out', *sorted(p.name for p in work.glob('*.o')),
                        '-Wl,-mempty.map', '-Wl,-i' + str(source), '-Wl,-i' + str(compiler / 'lib'),
                        '-Wl,--rom_model', '-Wl,-ldevice_linker.cmd', '-Wl,-ldevice.cmd.genlibs',
                        '-Wl,-llibc.a'], cwd=work, check=True)
        subprocess.run([compiler / 'bin/tiarmobjcopy.exe', '-O', 'ihex', 'empty.out', 'empty.hex'],
                       cwd=work, check=True)
        out.mkdir(exist_ok=True)
        for name in ('empty.out', 'empty.map', 'empty.hex'):
            shutil.copy(work / name, out)
        print(out / 'empty.out')


if __name__ == '__main__':
    main()
