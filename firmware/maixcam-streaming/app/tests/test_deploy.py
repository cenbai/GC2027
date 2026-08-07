import sys
import unittest
from unittest import mock

import deploy


class DeploymentTests(unittest.TestCase):
    def test_remote_preflight_tolerates_serial_kernel_noise(self):
        outputs = [
            "[ 5717.4] tcp_ack_handle_new\r\n__CODEX_WS_READY__\r\n",
        ]
        with mock.patch.object(deploy, "_exec", side_effect=outputs):
            self.assertTrue(deploy.remote_preflight(mock.Mock()))

    def test_remote_preflight_rejects_missing_websockets(self):
        with mock.patch.object(deploy, "_exec", return_value=""):
            self.assertFalse(deploy.remote_preflight(mock.Mock()))

    def test_pid_scan_excludes_its_own_shell(self):
        command = deploy._app_pid_command()
        self.assertIn('self=$$', command)
        self.assertIn('[ "$pid" = "$self" ] && continue', command)

    def test_production_manifest_is_complete(self):
        files = deploy.collect_files(deploy.ROOT)
        self.assertEqual(files, sorted(files))
        self.assertIn("icon.png", files)
        self.assertIn("app/cam_ws_stream.py", files)
        self.assertNotIn("app/green_wall.py", files)

    def test_no_arguments_performs_incremental_push(self):
        ssh = mock.Mock()
        sftp = ssh.open_sftp.return_value
        calls = []

        with mock.patch.object(sys, "argv", ["deploy.py"]), \
                mock.patch.object(deploy, "collect_files", return_value=["main.py"]), \
                mock.patch.object(deploy, "connect", return_value=ssh), \
                mock.patch.object(deploy, "remote_preflight",
                                  side_effect=lambda _: calls.append("preflight") or True), \
                mock.patch.object(deploy, "stop_app",
                                  side_effect=lambda _: calls.append("stop") or True), \
                mock.patch.object(deploy, "_exec", return_value=""), \
                mock.patch.object(deploy, "push_files") as push_files:
            deploy.main()

        self.assertEqual(calls, ["preflight", "stop"])
        push_files.assert_called_once_with(sftp, ["main.py"])
        sftp.close.assert_called_once_with()

    def test_failed_graceful_stop_aborts_before_push(self):
        ssh = mock.Mock()
        with mock.patch.object(sys, "argv", ["deploy.py"]), \
                mock.patch.object(deploy, "collect_files", return_value=["main.py"]), \
                mock.patch.object(deploy, "connect", return_value=ssh), \
                mock.patch.object(deploy, "remote_preflight", return_value=True), \
                mock.patch.object(deploy, "stop_app", return_value=False), \
                mock.patch.object(deploy, "push_files") as push_files:
            with self.assertRaises(SystemExit) as raised:
                deploy.main()

        self.assertEqual(raised.exception.code, 1)
        push_files.assert_not_called()


if __name__ == "__main__":
    unittest.main()
