"""Run install.sh's prepare/unbind rollback in a private namespace.

Only shell ordering is tested. The fake sysfs operations do not show that a
GPU can be unbound or that a runtime worker restarts.
"""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_uninstall_unbind_order import sandbox_works

ROOT = Path(__file__).resolve().parents[2]
HOOKS = r'''
make() { :; }
mokutil() { return 1; }
mountpoint() { return 1; }
systemctl() { return 1; }
modinfo() { echo fixture; }
lsmod() { cat /work/modules; }
journalctl() {
  if [ -n "${REBOOT_REQUIRED_BDF:-}" ]; then
    printf 'nvidia_rs %s: nvidia_rs: GP107 retirement failed, reboot required before reuse or unload\n' \
      "$REBOOT_REQUIRED_BDF"
  fi
}
dmesg() { return 0; }
sudo() {
  case "$1" in
    systemctl) return 0 ;;
    tee)
      local data
      IFS= read -r data || true
      case "$2" in
        */prepare_remove)
          local bdf=${2#/sys/bus/pci/drivers/nvidia_rs/}
          bdf=${bdf%/prepare_remove}
          printf 'prepare:%s\n' "$bdf" >> /work/events
          if [ "${FAIL_PREPARE:-}" = 1 ] || [ "${FAIL_PREPARE:-}" = "$bdf" ]; then
            return 1
          fi
          ;;
        */unbind)
          printf 'unbind:%s\n' "$data" >> /work/events
          if [ "${FAIL_UNBIND_ONCE:-}" = "$data" ]; then
            local seen
            seen=$(grep -c "^unbind:$data$" /work/events)
            if [ "$seen" -eq 1 ]; then
              return 1
            fi
          fi
          if [ "${STICKY_BIND:-}" != 1 ]; then
            rm -rf "/sys/bus/pci/drivers/nvidia_rs/$data"
          fi
          ;;
        */bind)
          printf 'bind:%s\n' "$data" >> /work/events
          mkdir -p "/sys/bus/pci/drivers/nvidia_rs/$data"
          ;;
        *) printf 'unexpected:%s\n' "$*" >> /work/events; return 98 ;;
      esac
      ;;
    rmmod)
      printf 'rmmod:%s\n' "$2" >> /work/events
      if [ "${KEEP_LOADED:-}" = "$2" ]; then
        return 0
      fi
      grep -v "^$2 " /work/modules > /work/modules.next || true
      mv /work/modules.next /work/modules
      ;;
    install) printf 'install:%s\n' "$*" >> /work/events; return 1 ;;
    *) printf 'unexpected:%s\n' "$*" >> /work/events; return 98 ;;
  esac
}
'''


@unittest.skipUnless(sandbox_works(), 'requires bubblewrap and unprivileged user namespaces')
class InstallPrepareRollback(unittest.TestCase):
    def exercise(self, devices=('0000:01:00.0',), keep_loaded='', fail_prepare='',
                 fail_unbind_once='', reboot_bdf='', sticky_bind='0'):
        with tempfile.TemporaryDirectory() as td:
            work = Path(td)
            driver = work / 'sys/bus/pci/drivers/nvidia_rs'
            for bdf in devices:
                (driver / bdf).mkdir(parents=True)
                (driver / bdf / 'prepare_remove').touch()
            (work / 'modules').write_text('nvidia_rs 4096 1\n')
            (work / 'events').touch()
            (work / 'hooks.sh').write_text(HOOKS)
            shutil.copyfile(ROOT / 'install.sh', work / 'install.sh')
            command = [shutil.which('bwrap'), '--unshare-all', '--die-with-parent',
                       '--cap-drop', 'ALL', '--ro-bind', '/usr', '/usr',
                       '--symlink', 'usr/bin', '/bin', '--symlink', 'usr/sbin', '/sbin',
                       '--symlink', 'usr/lib', '/lib', '--symlink', 'usr/lib64', '/lib64',
                       '--dev', '/dev',
                       '--bind', str(work), '/work', '--bind', str(work / 'sys'), '/sys',
                       '--chdir', '/work', '--clearenv',
                       '--setenv', 'PATH', '/usr/bin:/bin',
                       '--setenv', 'BASH_ENV', '/work/hooks.sh',
                       '--setenv', 'KEEP_LOADED', keep_loaded,
                       '--setenv', 'FAIL_PREPARE', fail_prepare,
                       '--setenv', 'FAIL_UNBIND_ONCE', fail_unbind_once,
                       '--setenv', 'REBOOT_REQUIRED_BDF', reboot_bdf,
                       '--setenv', 'STICKY_BIND', sticky_bind,
                       '--setenv', 'BUILD_BRIDGES', '0',
                       '--setenv', 'SKIP_VOLTA_FOREVER', '1',
                       '--setenv', 'EXTRACT_FIRMWARE', '0',
                       '/bin/bash', '/work/install.sh']
            proc = subprocess.run(command, capture_output=True, text=True, timeout=15)
            events = (work / 'events').read_text().splitlines()
            self.assertFalse([e for e in events if e.startswith('unexpected:')],
                             proc.stderr + '\n' + '\n'.join(events))
            return proc, events


    def test_prepare_failure_says_reboot_when_the_driver_reported_it(self):
        proc, events = self.exercise(fail_prepare='1', reboot_bdf='0000:01:00.0')
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn(
            'Could not confirm removal preparation for '
            '/sys/bus/pci/drivers/nvidia_rs/0000:01:00.0. '
            'The driver reports that a reboot is required before binding this GPU '
            'again or unloading the module.',
            proc.stderr,
        )
        self.assertNotIn('retry installation', proc.stderr)
        self.assertNotIn('bind:0000:01:00.0', events)

    def test_prepare_failure_says_retry_when_no_reboot_was_reported(self):
        proc, events = self.exercise(fail_prepare='1', reboot_bdf='0000:09:00.0')
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn(
            'Could not confirm removal preparation for '
            '/sys/bus/pci/drivers/nvidia_rs/0000:01:00.0. '
            'It may be draining; retry installation.',
            proc.stderr,
        )
        self.assertNotIn('reboot is required', proc.stderr)
        self.assertEqual(events, ['prepare:0000:01:00.0'])


if __name__ == '__main__':
    unittest.main()
